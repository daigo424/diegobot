import 'dart:async';
import 'dart:convert';
import 'dart:math' as math;
import 'dart:typed_data';
import 'dart:ui' as ui;

import 'package:flutter/material.dart';

import '../services/rosbridge_service.dart';
import 'connection_banner.dart';

const _node = '/nav_map';
// 角をつかんだとみなす、指と角の距離(画面の点)。
const _cornerGrab = 28.0;
// これより小さい長方形は、指が滑っただけとみなして作らない。
const _minZoneSize = 0.1; // m

class Zone {
  Zone(this.id, this.x0, this.y0, this.x1, this.y1);

  final String id;
  double x0, y0, x1, y1;

  Rect get rect => Rect.fromLTRB(math.min(x0, x1), math.min(y0, y1), math.max(x0, x1), math.max(y0, y1));

  Map<String, dynamic> toJson() => {'id': id, 'x0': x0, 'y0': y0, 'x1': x1, 'y1': y1};
}

class Goal {
  Goal(this.name, this.x, this.y, this.yaw);

  String name;
  double x, y, yaw;

  Map<String, dynamic> toJson() => {'name': name, 'x': x, 'y': y, 'yaw': yaw};
}

/// 地図の格子。座標は壁にそろえた地図[m]で、画像は上がyの正の向き。
class GridMap {
  GridMap(this.image, this.resolution, this.originX, this.originY, this.width, this.height);

  final ui.Image image;
  final double resolution, originX, originY;
  final int width, height;

  Offset toPixel(Offset world) =>
      Offset((world.dx - originX) / resolution, height - (world.dy - originY) / resolution);

  Offset toWorld(Offset pixel) =>
      Offset(originX + pixel.dx * resolution, originY + (height - pixel.dy) * resolution);
}

(List<Zone>, List<Goal>) decodeZones(Map<String, dynamic> msg) {
  final data = jsonDecode(msg['data'] as String) as Map<String, dynamic>;
  final zones = (data['zones'] as List? ?? [])
      .map((z) => Zone(z['id'].toString(), (z['x0'] as num).toDouble(), (z['y0'] as num).toDouble(),
          (z['x1'] as num).toDouble(), (z['y1'] as num).toDouble()))
      .toList();
  final goals = (data['goals'] as List? ?? [])
      .map((g) => Goal(g['name'] as String, (g['x'] as num).toDouble(), (g['y'] as num).toDouble(),
          (g['yaw'] as num? ?? 0).toDouble()))
      .toList();
  return (zones, goals);
}

/// 地図にある AprilTag。yawはタグの表の向き。
class TagMark {
  TagMark(this.id, this.x, this.y, this.yaw);

  final int id;
  final double x, y, yaw;
}

List<TagMark> decodeTags(Map<String, dynamic> msg) {
  final data = jsonDecode(msg['data'] as String) as List;
  return data
      .map((t) => TagMark(t['id'] as int, (t['x'] as num).toDouble(), (t['y'] as num).toDouble(),
          (t['yaw'] as num).toDouble()))
      .toList();
}

/// 地図のノードが位置を決めた・直した時の知らせを、利用者に見せる文にする。
void showLocalizeNotice(BuildContext context, Map<String, dynamic> msg) {
  final data = jsonDecode(msg['data'] as String) as Map<String, dynamic>;
  final byTag = data['by'] == 'tag';
  final how = byTag ? 'AprilTag' : 'スキャン';
  final text = switch (data['kind']) {
    'localized' => '$howで位置を決めました',
    'relocalized' => 'AprilTagで位置を直しました',
    'continued' => '$howで位置を決め、保存した地図の続きから作ります',
    'rewound' => '位置のずれにAprilTagで気づいたので、最後に保存した地図に戻しました',
    _ => null,
  };
  if (text == null) return;
  ScaffoldMessenger.of(context)
    ..hideCurrentSnackBar()
    ..showSnackBar(SnackBar(
      content: Row(children: [
        Icon(byTag ? Icons.qr_code_2 : Icons.radar, color: Colors.white),
        const SizedBox(width: 8),
        Expanded(child: Text(text)),
      ]),
      backgroundColor: Colors.deepPurple,
      duration: const Duration(seconds: 5),
    ));
}

/// OccupancyGridのメッセージを画像にする(格子の0行目は一番下なので、画像の下の行へ置く)。
Future<GridMap?> decodeGridMap(Map<String, dynamic> msg) async {
  final info = msg['info'] as Map<String, dynamic>;
  final width = info['width'] as int, height = info['height'] as int;
  final origin = (info['origin'] as Map<String, dynamic>)['position'] as Map<String, dynamic>;
  final data = (msg['data'] as List).cast<num>();
  if (data.length != width * height || width == 0 || height == 0) return null;
  final pixels = Uint8List(width * height * 4);
  for (var row = 0; row < height; row++) {
    for (var col = 0; col < width; col++) {
      final v = data[row * width + col].toInt();
      final shade = v < 0 ? 205 : (v >= 65 ? 30 : 255);
      final i = ((height - 1 - row) * width + col) * 4;
      pixels[i] = pixels[i + 1] = pixels[i + 2] = shade;
      pixels[i + 3] = 255;
    }
  }
  final completer = Completer<ui.Image>();
  ui.decodeImageFromPixels(pixels, width, height, ui.PixelFormat.rgba8888, completer.complete);
  return GridMap(await completer.future, (info['resolution'] as num).toDouble(), (origin['x'] as num).toDouble(),
      (origin['y'] as num).toDouble(), width, height);
}

(Offset, double) decodePose(Map<String, dynamic> msg) {
  final pose = msg['pose'] as Map<String, dynamic>;
  final p = pose['position'] as Map<String, dynamic>;
  final q = pose['orientation'] as Map<String, dynamic>;
  return (
    Offset((p['x'] as num).toDouble(), (p['y'] as num).toDouble()),
    2 * math.atan2((q['z'] as num).toDouble(), (q['w'] as num).toDouble()),
  );
}

/// 操縦の画面に置く、見るだけの小さな地図(地図全体とロボットの位置・向き)。地図を作りながら走らせる時に使う。
class MiniMap extends StatefulWidget {
  const MiniMap({super.key, required this.rosbridge, required this.active});

  final RosbridgeService rosbridge;
  final bool active;

  @override
  State<MiniMap> createState() => _MiniMapState();
}

class _MiniMapState extends State<MiniMap> {
  GridMap? _map;
  Offset? _robot;
  double _robotYaw = 0;
  List<TagMark> _tags = const [];
  List<Zone> _zones = const [];
  List<Goal> _goals = const [];
  // 画面の短い辺に映す長さ(m)。ロボットを真ん中に置いて追う。
  static const _minSpan = 1.0, _maxSpan = 20.0;
  double _span = 3.0;
  double _pinchSpan = 3.0;

  @override
  void initState() {
    super.initState();
    _subscribe();
  }

  @override
  void didUpdateWidget(MiniMap old) {
    super.didUpdateWidget(old);
    if (old.active != widget.active) widget.active ? _subscribe() : _unsubscribe();
  }

  @override
  void dispose() {
    _unsubscribe();
    super.dispose();
  }

  void _subscribe() {
    if (!widget.active) return;
    widget.rosbridge.subscribe('$_node/map', 'nav_msgs/msg/OccupancyGrid', _onMap, throttleMs: 1000, owner: this);
    widget.rosbridge
        .subscribe('$_node/robot_pose', 'geometry_msgs/msg/PoseStamped', _onPose, throttleMs: 200, owner: this);
    widget.rosbridge.subscribe('$_node/tags', 'std_msgs/msg/String', (m) => setState(() => _tags = decodeTags(m)),
        owner: this);
    widget.rosbridge.subscribe('$_node/zones', 'std_msgs/msg/String', (m) {
      final (zones, goals) = decodeZones(m);
      setState(() {
        _zones = zones;
        _goals = goals;
      });
    }, owner: this);
    widget.rosbridge.subscribe('$_node/notice', 'std_msgs/msg/String', (m) {
      if (mounted) showLocalizeNotice(context, m);
    }, owner: this);
  }

  void _unsubscribe() {
    for (final t in ['map', 'robot_pose', 'tags', 'zones', 'notice']) {
      widget.rosbridge.unsubscribe('$_node/$t', owner: this);
    }
  }

  Future<void> _onMap(Map<String, dynamic> msg) async {
    final map = await decodeGridMap(msg);
    if (map != null && mounted) setState(() => _map = map);
  }

  void _onPose(Map<String, dynamic> msg) {
    final (pos, yaw) = decodePose(msg);
    setState(() {
      _robot = pos;
      _robotYaw = yaw;
    });
  }

  void _zoom(double factor) => setState(() => _span = (_span / factor).clamp(_minSpan, _maxSpan));

  @override
  Widget build(BuildContext context) {
    final map = _map;
    if (map == null) {
      return const Center(child: Text('地図はまだありません(開発機でmake nav-mapかmake nav-runを起動する)'));
    }
    return LayoutBuilder(builder: (context, constraints) {
      final size = constraints.biggest;
      final scale = math.min(size.width, size.height) / (_span / map.resolution);
      final center = _robot != null ? map.toPixel(_robot!) : Offset(map.width / 2, map.height / 2);
      final offset = Offset(size.width / 2, size.height / 2) - center * scale;
      return Stack(children: [
        GestureDetector(
          onScaleStart: (_) => _pinchSpan = _span,
          onScaleUpdate: (d) {
            if (d.pointerCount < 2) return;
            setState(() => _span = (_pinchSpan / d.scale).clamp(_minSpan, _maxSpan));
          },
          child: ClipRect(
            child: CustomPaint(
              size: Size.infinite,
              painter: _MapPainter(
                map: map,
                scale: scale,
                offset: offset,
                robot: _robot,
                robotYaw: _robotYaw,
                zones: _zones,
                goals: _goals,
                tags: _tags,
                selectedZone: null,
                selectedGoal: null,
              ),
            ),
          ),
        ),
        Positioned(
          right: 8,
          bottom: 8,
          child: Column(mainAxisSize: MainAxisSize.min, children: [
            IconButton.filledTonal(onPressed: () => _zoom(1.5), icon: const Icon(Icons.zoom_in)),
            const SizedBox(height: 4),
            IconButton.filledTonal(onPressed: () => _zoom(1 / 1.5), icon: const Icon(Icons.zoom_out)),
          ]),
        ),
      ]);
    });
  }
}

enum _Tool { none, addZone, addGoal }

enum _Drag { none, view, moveZone, resizeZone, newZone, moveGoal }

/// 地図・ロボットの位置・進入禁止の長方形・行き先を見て、長方形と行き先を編集する。地図のノードは開発機で動くため、
/// サーバーのrosbridgeとやり取りする。
class MapScreen extends StatefulWidget {
  const MapScreen({super.key, required this.rosbridge, required this.active});

  final RosbridgeService rosbridge;
  final bool active;

  @override
  State<MapScreen> createState() => _MapScreenState();
}

class _MapScreenState extends State<MapScreen> {
  RosbridgeService get _ros => widget.rosbridge;

  GridMap? _map;
  Offset? _robot;
  double _robotYaw = 0;
  double? _angle;
  final _zones = <Zone>[];
  List<TagMark> _tags = const [];
  final _goals = <Goal>[];
  bool _dirty = false;
  String? _selectedZone;
  int? _selectedGoal;
  _Tool _tool = _Tool.none;
  bool _busy = false;

  // 画面への写し方: 画面 = _offset + _scale * 地図の画素。
  double _scale = 1;
  Offset _offset = Offset.zero;
  bool _fitted = false;
  Size _viewSize = Size.zero;

  _Drag _drag = _Drag.none;
  int _corner = 0;
  Offset _dragStartWorld = Offset.zero;
  Rect _dragStartRect = Rect.zero;
  Offset _dragStartGoal = Offset.zero;
  double _gestureStartScale = 1;
  Offset _gestureStartFocal = Offset.zero;
  Offset _gestureStartOffset = Offset.zero;
  Zone? _newZone;

  @override
  void initState() {
    super.initState();
    _ros.isConnected.addListener(_onConnection);
    _subscribe();
  }

  @override
  void didUpdateWidget(MapScreen old) {
    super.didUpdateWidget(old);
    if (old.active != widget.active) widget.active ? _subscribe() : _unsubscribe();
  }

  @override
  void dispose() {
    _ros.isConnected.removeListener(_onConnection);
    _unsubscribe();
    super.dispose();
  }

  void _onConnection() => setState(() {});

  void _subscribe() {
    if (!widget.active) return;
    _ros.subscribe('$_node/map', 'nav_msgs/msg/OccupancyGrid', _onMap, throttleMs: 1000, owner: this);
    _ros.subscribe('$_node/robot_pose', 'geometry_msgs/msg/PoseStamped', _onPose, throttleMs: 200, owner: this);
    _ros.subscribe('$_node/zones', 'std_msgs/msg/String', _onZones, owner: this);
    _ros.subscribe('$_node/angle', 'std_msgs/msg/Float64', (m) => setState(() => _angle = (m['data'] as num).toDouble()),
        owner: this);
    _ros.subscribe('$_node/tags', 'std_msgs/msg/String', (m) => setState(() => _tags = decodeTags(m)), owner: this);
    _ros.subscribe('$_node/notice', 'std_msgs/msg/String', (m) {
      if (mounted) showLocalizeNotice(context, m);
    }, owner: this);
  }

  void _unsubscribe() {
    for (final t in ['map', 'robot_pose', 'zones', 'angle', 'tags', 'notice']) {
      _ros.unsubscribe('$_node/$t', owner: this);
    }
  }

  Future<void> _onMap(Map<String, dynamic> msg) async {
    final map = await decodeGridMap(msg);
    if (map == null || !mounted) return;
    setState(() {
      _map = map;
      if (!_fitted) _fit();
    });
  }

  void _onPose(Map<String, dynamic> msg) {
    final (pos, yaw) = decodePose(msg);
    setState(() {
      _robot = pos;
      _robotYaw = yaw;
    });
  }

  void _onZones(Map<String, dynamic> msg) {
    // 保存していない編集は、ノードから届いた古い内容で上書きしない。
    if (_dirty) return;
    final (zones, goals) = decodeZones(msg);
    setState(() {
      _zones
        ..clear()
        ..addAll(zones);
      _goals
        ..clear()
        ..addAll(goals);
    });
  }

  // --- 写し方 ---

  void _fit() {
    final map = _map;
    if (map == null || _viewSize.isEmpty) return;
    _scale = math.min(_viewSize.width / map.width, _viewSize.height / map.height) * 0.95;
    _offset = Offset((_viewSize.width - map.width * _scale) / 2, (_viewSize.height - map.height * _scale) / 2);
    _fitted = true;
  }

  Offset _toScreen(Offset world) => _offset + _map!.toPixel(world) * _scale;

  Offset _toWorld(Offset screen) => _map!.toWorld((screen - _offset) / _scale);

  // --- 触った物を探す ---

  int? _goalAt(Offset screen) {
    for (var i = _goals.length - 1; i >= 0; i--) {
      if ((_toScreen(Offset(_goals[i].x, _goals[i].y)) - screen).distance < _cornerGrab) return i;
    }
    return null;
  }

  Zone? _zoneAt(Offset world) {
    for (final z in _zones.reversed) {
      if (z.rect.contains(world)) return z;
    }
    return null;
  }

  List<Offset> _corners(Rect r) => [r.bottomLeft, r.bottomRight, r.topRight, r.topLeft];

  Zone? get _selected => _zones.where((z) => z.id == _selectedZone).firstOrNull;

  // --- 指の操作 ---

  void _onTapUp(TapUpDetails d) {
    if (_map == null) return;
    final world = _toWorld(d.localPosition);
    if (_tool == _Tool.addGoal) {
      _addGoal(world);
      return;
    }
    setState(() {
      _selectedGoal = _goalAt(d.localPosition);
      _selectedZone = _selectedGoal == null ? _zoneAt(world)?.id : null;
    });
  }

  void _onScaleStart(ScaleStartDetails d) {
    if (_map == null) return;
    _gestureStartScale = _scale;
    _gestureStartFocal = d.localFocalPoint;
    _gestureStartOffset = _offset;
    _drag = _Drag.view;
    if (d.pointerCount != 1) return;
    final world = _toWorld(d.localFocalPoint);
    _dragStartWorld = world;
    if (_tool == _Tool.addZone) {
      _newZone = Zone(DateTime.now().millisecondsSinceEpoch.toString(), world.dx, world.dy, world.dx, world.dy);
      _drag = _Drag.newZone;
      return;
    }
    final zone = _selected;
    if (zone != null) {
      final corners = _corners(zone.rect);
      for (var i = 0; i < 4; i++) {
        if ((_toScreen(corners[i]) - d.localFocalPoint).distance < _cornerGrab) {
          _drag = _Drag.resizeZone;
          _corner = i;
          _dragStartRect = zone.rect;
          return;
        }
      }
      if (zone.rect.contains(world)) {
        _drag = _Drag.moveZone;
        _dragStartRect = zone.rect;
        return;
      }
    }
    final goal = _selectedGoal;
    if (goal != null && _goalAt(d.localFocalPoint) == goal) {
      _drag = _Drag.moveGoal;
      _dragStartGoal = Offset(_goals[goal].x, _goals[goal].y);
    }
  }

  void _onScaleUpdate(ScaleUpdateDetails d) {
    if (_map == null) return;
    if (d.pointerCount > 1 || _drag == _Drag.view) {
      setState(() {
        _scale = (_gestureStartScale * d.scale).clamp(0.5, 40.0);
        // 2本の指の中点の下の地図の点を、指に付いてこさせる。
        final pixel = (_gestureStartFocal - _gestureStartOffset) / _gestureStartScale;
        _offset = d.localFocalPoint - pixel * _scale;
      });
      return;
    }
    final delta = _toWorld(d.localFocalPoint) - _dragStartWorld;
    setState(() {
      switch (_drag) {
        case _Drag.newZone:
          _newZone!
            ..x1 = _dragStartWorld.dx + delta.dx
            ..y1 = _dragStartWorld.dy + delta.dy;
        case _Drag.moveZone:
          final r = _dragStartRect.shift(delta);
          _selected!
            ..x0 = r.left
            ..y0 = r.top
            ..x1 = r.right
            ..y1 = r.bottom;
          _dirty = true;
        case _Drag.resizeZone:
          final corners = _corners(_dragStartRect);
          final moved = corners[_corner] + delta;
          final fixed = corners[(_corner + 2) % 4];
          _selected!
            ..x0 = fixed.dx
            ..y0 = fixed.dy
            ..x1 = moved.dx
            ..y1 = moved.dy;
          _dirty = true;
        case _Drag.moveGoal:
          _goals[_selectedGoal!]
            ..x = _dragStartGoal.dx + delta.dx
            ..y = _dragStartGoal.dy + delta.dy;
          _dirty = true;
        case _Drag.view:
        case _Drag.none:
          break;
      }
    });
  }

  void _onScaleEnd(ScaleEndDetails d) {
    final zone = _newZone;
    if (_drag == _Drag.newZone && zone != null) {
      setState(() {
        if (zone.rect.width >= _minZoneSize && zone.rect.height >= _minZoneSize) {
          _zones.add(zone);
          _selectedZone = zone.id;
          _dirty = true;
        }
        _newZone = null;
        _tool = _Tool.none;
      });
    }
    _drag = _Drag.none;
  }

  // --- 編集 ---

  Future<void> _addGoal(Offset world) async {
    final controller = TextEditingController();
    final name = await showDialog<String>(
      context: context,
      builder: (context) => AlertDialog(
        title: const Text('行き先の名前'),
        content: TextField(controller: controller, autofocus: true, decoration: const InputDecoration(hintText: '例: 入口')),
        actions: [
          TextButton(onPressed: () => Navigator.pop(context), child: const Text('やめる')),
          FilledButton(onPressed: () => Navigator.pop(context, controller.text.trim()), child: const Text('追加')),
        ],
      ),
    );
    setState(() {
      _tool = _Tool.none;
      if (name == null || name.isEmpty) return;
      _goals.add(Goal(name, world.dx, world.dy, 0));
      _selectedGoal = _goals.length - 1;
      _selectedZone = null;
      _dirty = true;
    });
  }

  void _deleteSelected() {
    setState(() {
      if (_selectedZone != null) _zones.removeWhere((z) => z.id == _selectedZone);
      if (_selectedGoal != null) _goals.removeAt(_selectedGoal!);
      _selectedZone = null;
      _selectedGoal = null;
      _dirty = true;
    });
  }

  // 長方形・行き先を送り(変更が無くても送る)、地図を作っている間(地図のノードに~/saveがある間)は地図も保存する。
  Future<void> _save() async {
    _ros.publish('$_node/zones_set', 'std_msgs/msg/String', {
      'data': jsonEncode({
        'zones': _zones.map((z) => z.toJson()).toList(),
        'goals': _goals.map((g) => g.toJson()).toList(),
      }),
    });
    setState(() {
      _dirty = false;
      _busy = true;
    });
    final res = await _ros.callService('$_node/save', timeout: const Duration(seconds: 5));
    if (!mounted) return;
    setState(() => _busy = false);
    // 失敗した時のvaluesは、結果の中身ではなくエラーの文字列になる。
    final values = res?['values'] is Map<String, dynamic> ? res!['values'] as Map<String, dynamic> : null;
    final mapSaved = res?['result'] == true && values?['success'] == true;
    _show(mapSaved ? '長方形・行き先と地図を保存しました' : '長方形・行き先を保存しました', ok: true);
  }

  void _setAngle(double delta) {
    final angle = _angle;
    if (angle == null) return;
    _ros.publish('$_node/manual_angle_set', 'std_msgs/msg/Float64', {'data': angle + delta});
  }

  Future<void> _call(String service, String doing, {Duration timeout = const Duration(seconds: 30)}) async {
    setState(() => _busy = true);
    _show('$doing…');
    final res = await _ros.callService('$_node/$service', timeout: timeout);
    if (!mounted) return;
    setState(() => _busy = false);
    // 失敗した時のvaluesは、結果の中身ではなくエラーの文字列になる。
    final values = res?['values'] is Map<String, dynamic> ? res!['values'] as Map<String, dynamic> : null;
    if (res == null || res['result'] != true || values == null) {
      _show('$doingできませんでした(地図のノードが動いていないかもしれません)', ok: false);
    } else {
      final ok = values['success'] == true;
      _show(ok ? '$doing: ${values['message']}' : '$doingできませんでした: ${values['message']}', ok: ok);
    }
  }

  Future<void> _confirmThenCall(String service, String title, String body) async {
    final ok = await showDialog<bool>(
      context: context,
      builder: (context) => AlertDialog(
        title: Text(title),
        content: Text(body),
        actions: [
          TextButton(onPressed: () => Navigator.pop(context, false), child: const Text('やめる')),
          FilledButton(onPressed: () => Navigator.pop(context, true), child: Text(title)),
        ],
      ),
    );
    if (ok == true && mounted) await _call(service, title);
  }

  /// okを渡すと、結果が分かるよう色と印を付けて長めに出す(渡さなければ途中の知らせ)。
  void _show(String text, {bool? ok}) {
    final content = ok == null
        ? Text(text)
        : Row(children: [
            Icon(ok ? Icons.check_circle : Icons.error, color: Colors.white),
            const SizedBox(width: 8),
            Expanded(child: Text(text)),
          ]);
    ScaffoldMessenger.of(context)
      ..hideCurrentSnackBar()
      ..showSnackBar(SnackBar(
        content: content,
        backgroundColor: ok == null ? null : (ok ? Colors.green.shade700 : Colors.red.shade700),
        duration: Duration(seconds: ok == null ? 4 : 5),
      ));
  }

  // --- 画面 ---

  @override
  Widget build(BuildContext context) {
    final selected = _selectedZone != null || _selectedGoal != null;
    return Scaffold(
      appBar: AppBar(
        title: const Text('地図'),
        actions: [
          PopupMenuButton<String>(
            enabled: !_busy,
            onSelected: (v) => switch (v) {
              'look' => _call('look_around', '見回し', timeout: const Duration(seconds: 150)),
              'save_map' => _call('save', '地図の保存'),
              'localize' => _call('localize', '位置の探し直し'),
              'rewind' => _confirmThenCall('rewind_map', '保存した地図に戻す',
                  '最後に保存した後に広げた所を捨てて、保存した地図に戻します。ロボットの位置はAprilTag(見えなければスキャン)で決め直します。'),
              'clear' => _confirmThenCall('clear_map', '地図を空にする',
                  '今の地図を捨てて、今いる所から作り直します。保存した地図は、次に保存するまで残ります。進入禁止の長方形と行き先は前の地図の位置のままなので、合わなければ描き直してください。'),
              _ => null,
            },
            itemBuilder: (context) => const [
              PopupMenuItem(value: 'look', child: Text('見回して地図を作る')),
              PopupMenuItem(value: 'save_map', child: Text('地図を保存する')),
              PopupMenuItem(value: 'localize', child: Text('位置を探し直す')),
              PopupMenuDivider(),
              PopupMenuItem(value: 'rewind', child: Text('保存した地図に戻す(地図作りの間)')),
              PopupMenuItem(value: 'clear', child: Text('地図を空にする(地図作りの間)')),
            ],
          ),
        ],
      ),
      body: Column(
        children: [
          ConnectionBanner(rosbridge: _ros, target: '開発機'),
          Expanded(
            child: LayoutBuilder(builder: (context, constraints) {
              _viewSize = constraints.biggest;
              if (!_fitted) _fit();
              if (_map == null) {
                return const Center(child: Text('地図を待っています(開発機でmake nav-mapかナビを起動する)'));
              }
              return ClipRect(
                child: GestureDetector(
                  onTapUp: _onTapUp,
                  onScaleStart: _onScaleStart,
                  onScaleUpdate: _onScaleUpdate,
                  onScaleEnd: _onScaleEnd,
                  child: CustomPaint(
                    size: Size.infinite,
                    painter: _MapPainter(
                      map: _map!,
                      scale: _scale,
                      offset: _offset,
                      robot: _robot,
                      robotYaw: _robotYaw,
                      zones: [..._zones, ?_newZone],
                      goals: _goals,
                      tags: _tags,
                      selectedZone: _drag == _Drag.newZone ? _newZone?.id : _selectedZone,
                      selectedGoal: _selectedGoal,
                    ),
                  ),
                ),
              );
            }),
          ),
          _toolbar(selected),
        ],
      ),
    );
  }

  Widget _toolbar(bool selected) {
    final hint = switch (_tool) {
      _Tool.addZone => '進入禁止にする所を指でなぞる',
      _Tool.addGoal => '行き先にする所をタップ',
      _Tool.none => selected ? '選んだ物をドラッグで動かす(長方形は角で大きさを変える)' : '2本の指で拡大・移動。タップで選ぶ',
    };
    return SafeArea(
      top: false,
      child: Padding(
        padding: const EdgeInsets.fromLTRB(8, 4, 8, 4),
        child: Column(
          mainAxisSize: MainAxisSize.min,
          children: [
            Text(hint, style: Theme.of(context).textTheme.bodySmall),
            const SizedBox(height: 4),
            // 狭い画面では名前を省いてアイコンだけにし、4つを必ず1行に収める。
            LayoutBuilder(builder: (context, constraints) {
              final labels = constraints.maxWidth >= 360;
              return Row(
                children: [
                  _action(Icons.block, _tool == _Tool.addZone ? 'やめる' : '進入禁止', labels,
                      () => setState(() => _tool = _tool == _Tool.addZone ? _Tool.none : _Tool.addZone)),
                  _action(Icons.flag, _tool == _Tool.addGoal ? 'やめる' : '行き先', labels,
                      () => setState(() => _tool = _tool == _Tool.addGoal ? _Tool.none : _Tool.addGoal)),
                  _action(Icons.delete, '削除', labels, selected ? _deleteSelected : null),
                  _action(Icons.save, '保存', labels, _busy ? null : _save, primary: true),
                ],
              );
            }),
            Row(
              mainAxisAlignment: MainAxisAlignment.center,
              children: [
                Text(_angle == null ? '向き -' : '向き ${_angle!.toStringAsFixed(1)}°'),
                const SizedBox(width: 4),
                _rotate(Icons.u_turn_left, -90, '-90°'),
                _rotate(Icons.rotate_left, -1, '-1°'),
                _rotate(Icons.chevron_left, -0.2, '-0.2°'),
                _rotate(Icons.chevron_right, 0.2, '+0.2°'),
                _rotate(Icons.rotate_right, 1, '+1°'),
                _rotate(Icons.u_turn_right, 90, '+90°'),
              ],
            ),
            Wrap(
              alignment: WrapAlignment.center,
              children: [
                TextButton.icon(
                  onPressed: _busy ? null : () => _call('align_to_tag', 'タグを上にそろえる'),
                  icon: const Icon(Icons.qr_code_2),
                  label: const Text('タグを上に'),
                ),
                TextButton.icon(
                  onPressed: _busy ? null : () => _call('reset_angle', '向きのリセット'),
                  icon: const Icon(Icons.restart_alt),
                  label: const Text('向きをリセット'),
                ),
                TextButton.icon(
                  onPressed: () => setState(_fit),
                  icon: const Icon(Icons.fit_screen),
                  label: const Text('全体を表示'),
                ),
              ],
            ),
          ],
        ),
      ),
    );
  }

  Widget _action(IconData icon, String label, bool showLabel, VoidCallback? onPressed, {bool primary = false}) {
    final style = ButtonStyle(
      padding: const WidgetStatePropertyAll(EdgeInsets.symmetric(horizontal: 6)),
      visualDensity: VisualDensity.compact,
    );
    final child = showLabel
        ? Row(mainAxisSize: MainAxisSize.min, children: [
            Icon(icon, size: 18),
            const SizedBox(width: 4),
            Flexible(child: Text(label, maxLines: 1, overflow: TextOverflow.fade, softWrap: false)),
          ])
        : Icon(icon, size: 20);
    final button = primary
        ? FilledButton(onPressed: onPressed, style: style, child: child)
        : FilledButton.tonal(onPressed: onPressed, style: style, child: child);
    return Expanded(
      child: Padding(
        padding: const EdgeInsets.symmetric(horizontal: 3),
        child: Tooltip(message: label, child: button),
      ),
    );
  }

  Widget _rotate(IconData icon, double delta, String tooltip) => IconButton(
        onPressed: () => _setAngle(delta),
        icon: Icon(icon),
        tooltip: tooltip,
        visualDensity: VisualDensity.compact,
      );
}

class _MapPainter extends CustomPainter {
  _MapPainter({
    required this.map,
    required this.scale,
    required this.offset,
    required this.robot,
    required this.robotYaw,
    required this.zones,
    required this.goals,
    required this.tags,
    required this.selectedZone,
    required this.selectedGoal,
  });

  final GridMap map;
  final double scale;
  final Offset offset;
  final Offset? robot;
  final double robotYaw;
  final List<Zone> zones;
  final List<Goal> goals;
  final List<TagMark> tags;
  final String? selectedZone;
  final int? selectedGoal;

  Offset _screen(Offset world) => offset + map.toPixel(world) * scale;

  @override
  void paint(Canvas canvas, Size size) {
    canvas.drawRect(Offset.zero & size, Paint()..color = const Color(0xFFCDCDCD));
    canvas.save();
    canvas.translate(offset.dx, offset.dy);
    canvas.scale(scale);
    canvas.drawImage(map.image, Offset.zero, Paint()..filterQuality = FilterQuality.none);
    canvas.restore();

    for (final z in zones) {
      final r = z.rect;
      final rect = Rect.fromPoints(_screen(r.topLeft), _screen(r.bottomRight));
      final isSelected = z.id == selectedZone;
      canvas.drawRect(rect, Paint()..color = Colors.red.withValues(alpha: isSelected ? 0.35 : 0.22));
      canvas.drawRect(
          rect,
          Paint()
            ..color = Colors.red
            ..style = PaintingStyle.stroke
            ..strokeWidth = isSelected ? 2.5 : 1.5);
      if (isSelected) {
        for (final c in [rect.topLeft, rect.topRight, rect.bottomLeft, rect.bottomRight]) {
          canvas.drawCircle(c, 7, Paint()..color = Colors.white);
          canvas.drawCircle(
              c,
              7,
              Paint()
                ..color = Colors.red
                ..style = PaintingStyle.stroke
                ..strokeWidth = 2);
        }
      }
    }

    for (var i = 0; i < goals.length; i++) {
      final p = _screen(Offset(goals[i].x, goals[i].y));
      final isSelected = i == selectedGoal;
      canvas.drawCircle(p, isSelected ? 10 : 8, Paint()..color = isSelected ? Colors.orange : Colors.green);
      final label = TextPainter(
        text: TextSpan(
            text: goals[i].name,
            style: const TextStyle(color: Colors.black, fontSize: 13, backgroundColor: Color(0xCCFFFFFF))),
        textDirection: TextDirection.ltr,
      )..layout();
      label.paint(canvas, p + const Offset(10, -20));
    }

    for (final t in tags) {
      final p = _screen(Offset(t.x, t.y));
      // 紙は表の向きに垂直に貼ってあるので、紙を太い線、表の向きを短い線で描く。
      final face = Offset(math.cos(t.yaw), -math.sin(t.yaw));
      final along = Offset(-face.dy, face.dx) * 8;
      final purple = Paint()
        ..color = Colors.deepPurple
        ..strokeWidth = 5
        ..strokeCap = StrokeCap.round;
      canvas.drawLine(p - along, p + along, purple);
      canvas.drawLine(p, p + face * 10, purple..strokeWidth = 2);
      final label = TextPainter(
        text: TextSpan(
            text: 'Tag ${t.id}',
            style: const TextStyle(color: Colors.deepPurple, fontSize: 12, backgroundColor: Color(0xCCFFFFFF))),
        textDirection: TextDirection.ltr,
      )..layout();
      label.paint(canvas, p + const Offset(8, 4));
    }

    final r = robot;
    if (r != null) {
      final p = _screen(r);
      // 画面の上がyの正なので、向きは画面では時計回りが負になる。
      final dir = Offset(math.cos(robotYaw), -math.sin(robotYaw));
      final side = Offset(-dir.dy, dir.dx);
      final path = Path()
        ..moveTo(p.dx + dir.dx * 16, p.dy + dir.dy * 16)
        ..lineTo(p.dx - dir.dx * 9 + side.dx * 9, p.dy - dir.dy * 9 + side.dy * 9)
        ..lineTo(p.dx - dir.dx * 9 - side.dx * 9, p.dy - dir.dy * 9 - side.dy * 9)
        ..close();
      canvas.drawPath(path, Paint()..color = Colors.blue);
      canvas.drawPath(
          path,
          Paint()
            ..color = Colors.white
            ..style = PaintingStyle.stroke
            ..strokeWidth = 1.5);
    }
  }

  @override
  bool shouldRepaint(_MapPainter old) => true;
}
