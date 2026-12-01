import 'package:flutter/material.dart';

import '../services/rosbridge_service.dart';

/// ロボット(rosbridge)とつながっていない間だけ、赤い帯と再接続のボタンを出す。
class ConnectionBanner extends StatelessWidget {
  const ConnectionBanner({super.key, required this.rosbridge});

  final RosbridgeService rosbridge;

  @override
  Widget build(BuildContext context) {
    return ValueListenableBuilder<bool>(
      valueListenable: rosbridge.isConnected,
      builder: (context, connected, _) {
        if (connected) return const SizedBox.shrink();
        return Container(
          width: double.infinity,
          color: Colors.red,
          padding: const EdgeInsets.all(8),
          child: Row(
            mainAxisAlignment: MainAxisAlignment.center,
            children: [
              const Text('未接続', style: TextStyle(color: Colors.white, fontWeight: FontWeight.bold)),
              const SizedBox(width: 12),
              TextButton(
                onPressed: rosbridge.retryNow,
                style: TextButton.styleFrom(foregroundColor: Colors.white),
                child: const Text('再接続'),
              ),
            ],
          ),
        );
      },
    );
  }
}
