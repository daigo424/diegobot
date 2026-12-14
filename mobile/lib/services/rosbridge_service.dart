import 'dart:async';
import 'dart:convert';

import 'package:flutter/foundation.dart';
import 'package:flutter_multicast_lock/flutter_multicast_lock.dart';
import 'package:multicast_dns/multicast_dns.dart';
import 'package:web_socket_channel/web_socket_channel.dart';

const _robotHostname = 'diegobot.local';
const _reconnectDelay = Duration(seconds: 2);

class _Subscription {
  _Subscription(this.topic, this.type, this.throttleMs, this.onMessage, this.owner);

  final String topic;
  final Object? owner;
  final String type;
  final int throttleMs;
  final void Function(Map<String, dynamic> msg) onMessage;
}

/// rosbridgeへの接続。既定ではロボット(diegobot.local)につなぎ、resolveHostを渡すとそのホストにつなぐ。
class RosbridgeService {
  RosbridgeService({this.resolveHost});

  final Future<String?> Function()? resolveHost;
  final ValueNotifier<bool> isConnected = ValueNotifier(false);
  final _subscriptions = <String, _Subscription>{};
  final _pendingCalls = <String, Completer<Map<String, dynamic>>>{};
  int _callId = 0;

  final _multicastLock = FlutterMulticastLock();
  WebSocketChannel? _channel;
  Timer? _reconnectTimer;
  bool _stopped = true;

  Future<void> connect() async {
    _stopped = false;
    await _connectOnce();
  }

  // 自動リトライは2秒間隔だが、ユーザーが「今すぐ試したい」場合のために手動トリガーを用意する。
  // 保留中の自動リトライタイマーをキャンセルしてから即座に試行し、二重接続を防ぐ。
  Future<void> retryNow() async {
    if (_stopped) return;
    _reconnectTimer?.cancel();
    final old = _channel;
    _channel = null;
    isConnected.value = false;
    await old?.sink.close();
    await _connectOnce();
  }

  Future<void> _connectOnce() async {
    if (_stopped) return;
    final ip = await (resolveHost ?? _resolveRobotIp)();
    if (ip == null) {
      _scheduleReconnect();
      return;
    }

    final channel = WebSocketChannel.connect(Uri.parse('ws://$ip:9090'));
    _channel = channel;
    try {
      await channel.ready;
    } catch (_) {
      _scheduleReconnect();
      return;
    }
    isConnected.value = true;
    for (final sub in _subscriptions.values) {
      _sendSubscribe(sub);
    }
    channel.stream.listen(
      _onMessage,
      // つなぎ直しで閉じた古い接続の終わりは無視する。
      onDone: () {
        if (identical(_channel, channel)) _handleDisconnect();
      },
      onError: (_) {
        if (identical(_channel, channel)) _handleDisconnect();
      },
    );
  }

  // diegobot.localは固定ホスト名だが、AndroidはOSの通常のDNS解決経路が.localを
  // 素通りするため(iOS/macOSと違いBonjourがOSに統合されていない)、mDNSクエリを
  // 自前で投げて解決する必要がある。CHANGE_WIFI_MULTICAST_STATEでロックしないと
  // 端末によってはマルチキャスト応答パケットがWi-Fiスタックの省電力フィルタで
  // 破棄され、何も返ってこない。
  Future<String?> _resolveRobotIp() async {
    await _multicastLock.acquireMulticastLock();
    final client = MDnsClient();
    await client.start();
    try {
      final query = ResourceRecordQuery.addressIPv4(_robotHostname);
      await for (final record in client.lookup<IPAddressResourceRecord>(query)) {
        return record.address.address;
      }
      return null;
    } finally {
      client.stop();
      await _multicastLock.releaseMulticastLock();
    }
  }

  void _handleDisconnect() {
    isConnected.value = false;
    _scheduleReconnect();
  }

  void _scheduleReconnect() {
    if (_stopped) return;
    _reconnectTimer?.cancel();
    _reconnectTimer = Timer(_reconnectDelay, _connectOnce);
  }

  void _onMessage(dynamic data) {
    if (data is! String) return;
    final message = jsonDecode(data);
    if (message is! Map<String, dynamic>) return;
    if (message['op'] == 'service_response') {
      _pendingCalls.remove(message['id'])?.complete(message);
      return;
    }
    if (message['op'] != 'publish') return;
    final sub = _subscriptions[message['topic']];
    final msg = message['msg'];
    if (sub != null && msg is Map<String, dynamic>) sub.onMessage(msg);
  }

  /// 1つのトピックにつき購読は1つだけ持つ。接続し直したときは自動で購読し直す。
  /// ownerを渡すと、同じトピックを別の画面が購読し直した後は、その画面のunsubscribeでは止めない
  /// (タブを切り替えた時、新しい画面の購読の後に古い画面の購読の取り消しが来るため)。
  void subscribe(String topic, String type, void Function(Map<String, dynamic> msg) onMessage,
      {int throttleMs = 0, Object? owner}) {
    _remove(topic);
    final sub = _Subscription(topic, type, throttleMs, onMessage, owner);
    _subscriptions[topic] = sub;
    if (isConnected.value) _sendSubscribe(sub);
  }

  void unsubscribe(String topic, {Object? owner}) {
    final sub = _subscriptions[topic];
    if (sub == null || (owner != null && sub.owner != owner)) return;
    _remove(topic);
  }

  void _remove(String topic) {
    if (_subscriptions.remove(topic) == null) return;
    if (isConnected.value) _channel?.sink.add(jsonEncode({'op': 'unsubscribe', 'id': topic, 'topic': topic}));
  }

  void _sendSubscribe(_Subscription sub) {
    // queue_lengthを1にし、Wi-Fiが詰まったときは古い画像を捨てて最新だけを送らせる。
    _channel?.sink.add(jsonEncode({
      'op': 'subscribe',
      'id': sub.topic,
      'topic': sub.topic,
      'type': sub.type,
      'throttle_rate': sub.throttleMs,
      'queue_length': 1,
    }));
  }

  void publishCmdVel(double linearX, double angularZ) {
    if (!isConnected.value) return;
    final message = jsonEncode({
      'op': 'publish',
      'topic': '/cmd_vel',
      'type': 'geometry_msgs/msg/Twist',
      'msg': {
        'linear': {'x': linearX, 'y': 0.0, 'z': 0.0},
        'angular': {'x': 0.0, 'y': 0.0, 'z': angularZ},
      },
    });
    _channel?.sink.add(message);
  }

  void publish(String topic, String type, Map<String, dynamic> msg) {
    if (!isConnected.value) return;
    _channel?.sink.add(jsonEncode({'op': 'publish', 'topic': topic, 'type': type, 'msg': msg}));
  }

  /// サービスを呼び、rosbridgeのservice_response(result・values)を返す。つながっていないか時間切れならnull。
  Future<Map<String, dynamic>?> callService(String service,
      {Map<String, dynamic> args = const {}, Duration timeout = const Duration(seconds: 30)}) async {
    if (!isConnected.value) return null;
    final id = 'call_${_callId++}';
    final completer = Completer<Map<String, dynamic>>();
    _pendingCalls[id] = completer;
    _channel?.sink.add(jsonEncode({'op': 'call_service', 'id': id, 'service': service, 'args': args}));
    try {
      return await completer.future.timeout(timeout);
    } on TimeoutException {
      return null;
    } finally {
      _pendingCalls.remove(id);
    }
  }

  /// 結果は待たない(グリッパーのように、送ったらそのまま動き終わる指令に使う)。
  void sendActionGoal(String action, String actionType, Map<String, dynamic> goal) {
    if (!isConnected.value) return;
    _channel?.sink.add(jsonEncode({
      'op': 'send_action_goal',
      'action': action,
      'action_type': actionType,
      'args': goal,
    }));
  }

  Future<void> stop() async {
    _stopped = true;
    _reconnectTimer?.cancel();
    isConnected.value = false;
    await _channel?.sink.close();
    _channel = null;
  }
}
