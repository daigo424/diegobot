import 'dart:convert';
import 'dart:ui' as ui;

import 'package:flutter/foundation.dart';
import 'package:flutter/material.dart';

import '../services/depth_colormap.dart';
import '../services/rosbridge_service.dart';
import 'connection_banner.dart';

const _imageType = 'sensor_msgs/msg/CompressedImage';

enum CameraMode { rgb, depth, obb }

class CameraSource {
  const CameraSource({
    required this.name,
    required this.colorTopic,
    required this.depthTopic,
    required this.resultTopics,
    required this.near,
    required this.far,
  });

  final String name;
  final String colorTopic;
  final String depthTopic;
  /// 探した結果を描いた画像(object_finderの候補とOBB、object_resolverが選んだ物)。同じ写真から作った画像なら後ろのものを出す。
  final List<String> resultTopics;

  /// 深度がほとんど写っていないときの色分けの範囲[m]。
  final double near;
  final double far;

  List<String> topics(CameraMode mode) => switch (mode) {
        CameraMode.rgb => [colorTopic],
        CameraMode.depth => [depthTopic],
        CameraMode.obb => resultTopics,
      };
}

const _cameras = [
  CameraSource(
    name: '頭部カメラ',
    colorTopic: '/head_camera/color/image_raw/compressed',
    depthTopic: '/head_camera/depth/image_raw/compressed',
    resultTopics: ['/head_object_finder/result_image/compressed'],
    near: 0.2,
    far: 3.0,
  ),
  CameraSource(
    name: '手首カメラ',
    colorTopic: '/camera/camera/color/image_raw/compressed',
    depthTopic: '/camera/camera/depth/image_raw/compressed',
    // object_resolverは手首カメラのobject_finderの結果から選ぶ。
    resultTopics: ['/object_finder/result_image/compressed', '/object_resolver/result_image/compressed'],
    near: 0.1,
    far: 1.0,
  ),
];

/// 頭部と手首のカメラを上下に並べて見る。タブを開いている間だけ画像を受け取る。
class CameraScreen extends StatelessWidget {
  const CameraScreen({super.key, required this.rosbridge, required this.serverRosbridge, required this.active});

  final RosbridgeService rosbridge;
  final RosbridgeService serverRosbridge;
  final bool active;

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      appBar: AppBar(title: const Text('カメラ')),
      body: Column(
        children: [
          ConnectionBanner(rosbridge: rosbridge),
          for (final camera in _cameras)
            Expanded(
              child: CameraPanel(camera: camera, rosbridge: rosbridge, serverRosbridge: serverRosbridge, active: active),
            ),
        ],
      ),
    );
  }
}

class CameraPanel extends StatefulWidget {
  const CameraPanel(
      {super.key, required this.camera, required this.rosbridge, required this.serverRosbridge, required this.active});

  final CameraSource camera;
  final RosbridgeService rosbridge;
  final RosbridgeService serverRosbridge;
  final bool active;

  @override
  State<CameraPanel> createState() => _CameraPanelState();
}

class _CameraPanelState extends State<CameraPanel> {
  CameraMode _mode = CameraMode.rgb;
  List<String> _subscribed = const [];
  RosbridgeService? _subscribedOn;

  Uint8List? _jpeg;
  ui.Image? _depth;
  (double, double)? _depthRange;
  bool _decodingDepth = false;
  DateTime? _stamp;
  int _priority = 0;
  String? _topic;

  @override
  void initState() {
    super.initState();
    _updateSubscription();
  }

  @override
  void didUpdateWidget(CameraPanel oldWidget) {
    super.didUpdateWidget(oldWidget);
    _updateSubscription();
  }

  @override
  void dispose() {
    _unsubscribeAll();
    _depth?.dispose();
    super.dispose();
  }

  void _setMode(CameraMode mode) {
    setState(() {
      _mode = mode;
      _jpeg = null;
      _depth?.dispose();
      _depth = null;
      _stamp = null;
      _priority = 0;
    });
    _updateSubscription();
  }

  void _updateSubscription() {
    final wanted = widget.active ? widget.camera.topics(_mode) : const <String>[];
    if (listEquals(wanted, _subscribed)) return;
    _unsubscribeAll();
    _subscribed = wanted;
    if (wanted.isEmpty) return;
    final rosbridge = _mode == CameraMode.obb ? widget.serverRosbridge : widget.rosbridge;
    _subscribedOn = rosbridge;
    // Wi-Fiでスマホへ送る量を抑えるため間引く。探した結果は探したときにしか出ないので間引かない。
    final throttleMs = switch (_mode) {
      CameraMode.rgb => 200,
      CameraMode.depth => 333,
      CameraMode.obb => 0,
    };
    final mode = _mode;
    for (final (priority, topic) in wanted.indexed) {
      rosbridge.subscribe(topic, _imageType, (msg) => _onImage(mode, topic, msg, priority), throttleMs: throttleMs);
    }
  }

  void _unsubscribeAll() {
    for (final topic in _subscribed) {
      _subscribedOn!.unsubscribe(topic);
    }
    _subscribed = const [];
  }

  void _onImage(CameraMode mode, String topic, Map<String, dynamic> msg, int priority) {
    if (!mounted || mode != _mode) return;
    final data = msg['data'];
    if (data is! String) return;
    final bytes = base64Decode(data);
    final stamp = msg['header']?['stamp'];
    final time = stamp is Map
        ? DateTime.fromMillisecondsSinceEpoch((stamp['sec'] as int) * 1000 + (stamp['nanosec'] as int) ~/ 1000000)
        : null;
    if (mode == CameraMode.depth) {
      _showDepth(bytes);
      return;
    }
    if (mode == CameraMode.obb && time != null && _stamp != null) {
      final older = time.isBefore(_stamp!) || (time == _stamp && priority < _priority);
      if (older) return;
    }
    setState(() {
      _jpeg = bytes;
      _stamp = time;
      _priority = priority;
      _topic = topic;
    });
  }

  // 前の1枚を色分けしている間に届いた分は捨て、いつも最新に追いつくようにする。
  Future<void> _showDepth(Uint8List png) async {
    if (_decodingDepth) return;
    _decodingDepth = true;
    try {
      final pixels = await compute(decodeDepthPng, (png, widget.camera.near, widget.camera.far));
      if (pixels == null || !mounted || _mode != CameraMode.depth) return;
      final image = await _toImage(pixels);
      if (!mounted || _mode != CameraMode.depth) {
        image.dispose();
        return;
      }
      setState(() {
        _depth?.dispose();
        _depth = image;
        _depthRange = (pixels.near, pixels.far);
      });
    } finally {
      _decodingDepth = false;
    }
  }

  Future<ui.Image> _toImage(DepthPixels pixels) async {
    final buffer = await ui.ImmutableBuffer.fromUint8List(pixels.rgba);
    final descriptor = ui.ImageDescriptor.raw(buffer,
        width: pixels.width, height: pixels.height, pixelFormat: ui.PixelFormat.rgba8888);
    final codec = await descriptor.instantiateCodec();
    final frame = await codec.getNextFrame();
    codec.dispose();
    descriptor.dispose();
    buffer.dispose();
    return frame.image;
  }

  @override
  Widget build(BuildContext context) {
    final theme = Theme.of(context);
    return Padding(
      padding: const EdgeInsets.fromLTRB(8, 8, 8, 0),
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.stretch,
        children: [
          Row(
            children: [
              Expanded(child: Text(widget.camera.name, style: theme.textTheme.titleSmall)),
              SegmentedButton<CameraMode>(
                showSelectedIcon: false,
                style: const ButtonStyle(visualDensity: VisualDensity.compact),
                segments: const [
                  ButtonSegment(value: CameraMode.rgb, label: Text('RGB')),
                  ButtonSegment(value: CameraMode.depth, label: Text('深度')),
                  ButtonSegment(value: CameraMode.obb, label: Text('RGB+OBB')),
                ],
                selected: {_mode},
                onSelectionChanged: (s) => _setMode(s.first),
              ),
            ],
          ),
          const SizedBox(height: 4),
          Expanded(
            child: Container(
              color: Colors.black,
              alignment: Alignment.center,
              child: ValueListenableBuilder<bool>(
                valueListenable: widget.serverRosbridge.isConnected,
                builder: (context, _, _) => _buildImage(theme),
              ),
            ),
          ),
          SizedBox(height: 20, child: _buildCaption(theme)),
        ],
      ),
    );
  }

  Widget _buildImage(ThemeData theme) {
    if (_mode == CameraMode.depth && _depth != null) return RawImage(image: _depth, fit: BoxFit.contain);
    if (_mode != CameraMode.depth && _jpeg != null) {
      return Image.memory(_jpeg!, gaplessPlayback: true, fit: BoxFit.contain);
    }
    final String text;
    if (_mode != CameraMode.obb) {
      text = '受信待ち…';
    } else if (!widget.serverRosbridge.isConnected.value) {
      text = 'サーバーにつながっていません\n(チャットの設定のDifyのURLのIPアドレスの9090番につなぎます)';
    } else {
      text = 'まだ探していません\n(物を探す・つかむと、その時の候補が出ます)';
    }
    return Text(text, textAlign: TextAlign.center, style: const TextStyle(color: Colors.white70));
  }

  Widget _buildCaption(ThemeData theme) {
    final style = theme.textTheme.bodySmall;
    switch (_mode) {
      case CameraMode.rgb:
        return const SizedBox.shrink();
      case CameraMode.depth:
        final range = _depthRange;
        if (range == null) return const SizedBox.shrink();
        final (near, far) = range;
        return Row(
          children: [
            Text('近 ${near.toStringAsFixed(2)}m ', style: style),
            Expanded(
              child: Container(
                height: 8,
                decoration: BoxDecoration(
                  gradient: LinearGradient(colors: [
                    for (var t = 0.0; t <= 1.0; t += 0.25)
                      () {
                        final (r, g, b) = depthColor(near + t * (far - near), near, far);
                        return Color.fromARGB(255, r, g, b);
                      }(),
                  ]),
                ),
              ),
            ),
            Text(' 遠 ${far.toStringAsFixed(2)}m', style: style),
          ],
        );
      case CameraMode.obb:
        final t = _stamp?.toLocal();
        if (t == null) return const SizedBox.shrink();
        String two(int v) => v.toString().padLeft(2, '0');
        final time = '${two(t.hour)}:${two(t.minute)}:${two(t.second)}';
        if (_topic?.startsWith('/object_resolver/') ?? false) {
          return Text('$timeに名前で見分けた結果  紫: 選んだ物 / 赤: VLMに見せた候補(#はVLMへの番号)', style: style);
        }
        return Text('$timeに探した候補  OBB 緑: 向きあり / 黄: 向きが定まらない',
            style: style);
    }
  }
}
