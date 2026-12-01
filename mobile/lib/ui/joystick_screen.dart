import 'package:flutter/material.dart';
import 'package:flutter_joystick/flutter_joystick.dart';

import '../services/rosbridge_service.dart';
import 'connection_banner.dart';

const _maxLinearSpeed = 0.5; // m/s
const _maxAngularSpeed = 1.0; // rad/s
const _sendPeriod = Duration(milliseconds: 40); // 25Hz (仕様の20〜30Hz範囲内)

class JoystickScreen extends StatefulWidget {
  const JoystickScreen({super.key, required this.rosbridge});

  final RosbridgeService rosbridge;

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

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      appBar: AppBar(title: const Text('操縦 (diegobot.local)')),
      body: Column(
        children: [
          ConnectionBanner(rosbridge: _rosbridge),
          Expanded(
            child: Center(
              child: Joystick(
                period: _sendPeriod,
                listener: _onDrag,
                onStickDragEnd: _onDragEnd,
              ),
            ),
          ),
        ],
      ),
    );
  }
}
