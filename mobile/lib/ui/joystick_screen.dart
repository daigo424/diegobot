import 'package:flutter/material.dart';
import 'package:flutter_joystick/flutter_joystick.dart';

import '../services/rosbridge_service.dart';
import 'connection_banner.dart';
import 'map_screen.dart';

const _maxLinearSpeed = 0.5; // m/s
const _maxAngularSpeed = 1.0; // rad/s
const _sendPeriod = Duration(milliseconds: 40); // 25Hz (仕様の20〜30Hz範囲内)
// manipulatorがつかむときと同じ角度。開きすぎると可動側の指先が固定側より高く上がり、閉じるときに物を上から叩く。
const _gripperOpen = 0.7; // rad
const _gripperClose = -0.1745; // rad

class JoystickScreen extends StatefulWidget {
  const JoystickScreen({super.key, required this.rosbridge, required this.serverRosbridge, required this.active});

  final RosbridgeService rosbridge;
  // 地図のノードは開発機で動くため、地図はサーバーのrosbridgeから受ける。
  final RosbridgeService serverRosbridge;
  final bool active;

  @override
  State<JoystickScreen> createState() => _JoystickScreenState();
}

class _JoystickScreenState extends State<JoystickScreen> {
  RosbridgeService get _rosbridge => widget.rosbridge;

  void _onDrag(StickDragDetails details) {
    _rosbridge.publishCmdVel(-details.y * _maxLinearSpeed, -details.x * _maxAngularSpeed);
  }

  void _onDragEnd() {
    // 指を離した瞬間にゼロ速度を即送信しないと、直前の速度指令のままモーターが回り続ける。
    _rosbridge.publishCmdVel(0, 0);
  }

  void _grip(double position) {
    _rosbridge.sendActionGoal('/grip_group_controller/gripper_cmd', 'control_msgs/action/GripperCommand', {
      'command': {'position': position, 'max_effort': 0.0},
    });
  }

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      appBar: AppBar(title: const Text('操縦 (diegobot.local)')),
      body: Column(
        children: [
          ConnectionBanner(rosbridge: _rosbridge),
          Expanded(
            flex: 2,
            child: Padding(
              padding: const EdgeInsets.fromLTRB(8, 8, 8, 0),
              child: MiniMap(rosbridge: widget.serverRosbridge, active: widget.active),
            ),
          ),
          Expanded(
            flex: 3,
            child: Center(
              child: Joystick(
                period: _sendPeriod,
                listener: _onDrag,
                onStickDragEnd: _onDragEnd,
              ),
            ),
          ),
          Padding(
            padding: const EdgeInsets.fromLTRB(24, 0, 24, 32),
            child: Row(
              children: [
                Expanded(
                  child: FilledButton.tonalIcon(
                    onPressed: () => _grip(_gripperOpen),
                    icon: const Icon(Icons.open_in_full),
                    label: const Text('グリップを開く'),
                  ),
                ),
                const SizedBox(width: 16),
                Expanded(
                  child: FilledButton.tonalIcon(
                    onPressed: () => _grip(_gripperClose),
                    icon: const Icon(Icons.close_fullscreen),
                    label: const Text('グリップを閉じる'),
                  ),
                ),
              ],
            ),
          ),
        ],
      ),
    );
  }
}
