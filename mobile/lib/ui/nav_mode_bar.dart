import 'dart:convert';

import 'package:flutter/material.dart';

import '../services/rosbridge_service.dart';

const _manager = '/nav_manager';
const _newMap = '\u0000new';
final _validName = RegExp(r'^[A-Za-z0-9_-]{1,32}$');

/// 地図を作るか、保存した地図で走るかを、地図の名前と一緒に開発機のnav_managerへ頼む。
class NavModeBar extends StatefulWidget {
  const NavModeBar({super.key, required this.rosbridge, required this.active});

  final RosbridgeService rosbridge;
  final bool active;

  @override
  State<NavModeBar> createState() => _NavModeBarState();
}

class _NavModeBarState extends State<NavModeBar> {
  String? _mode;
  String _running = '';
  List<String> _maps = const [];
  String _error = '';
  String? _picked;

  @override
  void initState() {
    super.initState();
    _subscribe();
  }

  @override
  void didUpdateWidget(NavModeBar old) {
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
    widget.rosbridge.subscribe('$_manager/state', 'std_msgs/msg/String', _onState, owner: this);
  }

  void _unsubscribe() => widget.rosbridge.unsubscribe('$_manager/state', owner: this);

  void _onState(Map<String, dynamic> msg) {
    final data = jsonDecode(msg['data'] as String) as Map<String, dynamic>;
    setState(() {
      _mode = data['mode'] as String?;
      _running = data['map'] as String? ?? '';
      _maps = (data['maps'] as List? ?? []).cast<String>();
      _error = data['error'] as String? ?? '';
      if (_running.isNotEmpty && (_picked == null || !_names.contains(_picked))) _picked = _running;
      _picked ??= _maps.isNotEmpty ? _maps.first : null;
    });
  }

  List<String> get _names => {..._maps, if (_running.isNotEmpty) _running, ?_picked}.toList()..sort();

  Future<void> _pickNew() async {
    final controller = TextEditingController();
    final name = await showDialog<String>(
      context: context,
      builder: (context) => AlertDialog(
        title: const Text('新しい地図の名前'),
        content: TextField(
          controller: controller,
          autofocus: true,
          decoration: const InputDecoration(helperText: '英数字と - _ だけ(例: kitchen)'),
        ),
        actions: [
          TextButton(onPressed: () => Navigator.pop(context), child: const Text('やめる')),
          FilledButton(onPressed: () => Navigator.pop(context, controller.text.trim()), child: const Text('決める')),
        ],
      ),
    );
    if (name == null || !mounted) return;
    if (!_validName.hasMatch(name)) {
      ScaffoldMessenger.of(context).showSnackBar(const SnackBar(content: Text('名前は英数字と - _ だけにしてください')));
      return;
    }
    setState(() => _picked = name);
  }

  Future<void> _switch(String mode) async {
    final map = _picked;
    if (mode != 'stopped' && map == null) return;
    final what = switch (mode) {
      'mapping' => _maps.contains(map) ? '「$map」の続きから地図を作ります' : '新しい地図「$map」を作ります',
      'navigation' => '「$map」の地図で走ります',
      _ => '地図作り・走るのを止めます',
    };
    final warn = _mode == 'mapping' ? '\n\n今の地図作りで保存していない所は消えます。' : '';
    final ok = await showDialog<bool>(
      context: context,
      builder: (context) => AlertDialog(
        content: Text('$what。$warn'),
        actions: [
          TextButton(onPressed: () => Navigator.pop(context, false), child: const Text('やめる')),
          FilledButton(onPressed: () => Navigator.pop(context, true), child: const Text('切り替える')),
        ],
      ),
    );
    if (ok != true) return;
    widget.rosbridge.publish('$_manager/command', 'std_msgs/msg/String', {
      'data': jsonEncode({'mode': mode, 'map': map ?? ''}),
    });
  }

  @override
  Widget build(BuildContext context) {
    final small = Theme.of(context).textTheme.bodySmall;
    if (_mode == null) {
      return Padding(
        padding: const EdgeInsets.symmetric(horizontal: 8, vertical: 4),
        child: Text('地図の切り替え: 開発機のnav-manager(make server-up)を待っています', style: small),
      );
    }
    final busy = _mode == 'stopping';
    final status = switch (_mode) {
      'mapping' => '地図作り中: $_running',
      'navigation' => '走る(地図: $_running)',
      'stopping' => '切り替え中…',
      _ => '止まっています',
    };
    return Padding(
      padding: const EdgeInsets.fromLTRB(8, 2, 8, 2),
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.start,
        mainAxisSize: MainAxisSize.min,
        children: [
          Row(children: [
            Expanded(child: Text(status, style: Theme.of(context).textTheme.titleSmall)),
            DropdownButton<String>(
              value: _picked,
              hint: const Text('地図を選ぶ'),
              isDense: true,
              items: [
                for (final m in _names) DropdownMenuItem(value: m, child: Text(m)),
                const DropdownMenuItem(value: _newMap, child: Text('新しい地図…')),
              ],
              onChanged: busy ? null : (v) => v == _newMap ? _pickNew() : setState(() => _picked = v),
            ),
          ]),
          LayoutBuilder(builder: (context, constraints) {
            final labels = constraints.maxWidth >= 340;
            return Row(children: [
              _button(Icons.edit_location_alt, '作る', 'mapping', labels, busy),
              _button(Icons.navigation, '走る', 'navigation', labels, busy || !_maps.contains(_picked)),
              _button(Icons.stop, '止める', 'stopped', labels, busy || _mode == 'stopped'),
            ]);
          }),
          if (_error.isNotEmpty) Text(_error, style: small?.copyWith(color: Colors.red)),
        ],
      ),
    );
  }

  Widget _button(IconData icon, String label, String mode, bool showLabel, bool disabled) {
    final current = _mode == mode && (mode == 'stopped' || _running == _picked);
    final child = showLabel
        ? Row(mainAxisSize: MainAxisSize.min, children: [Icon(icon, size: 18), const SizedBox(width: 4), Text(label)])
        : Icon(icon, size: 20);
    final onPressed = disabled || current ? null : () => _switch(mode);
    final style = ButtonStyle(visualDensity: VisualDensity.compact);
    return Expanded(
      child: Padding(
        padding: const EdgeInsets.symmetric(horizontal: 2),
        child: current
            ? FilledButton(onPressed: () {}, style: style, child: child)
            : FilledButton.tonal(onPressed: onPressed, style: style, child: child),
      ),
    );
  }
}
