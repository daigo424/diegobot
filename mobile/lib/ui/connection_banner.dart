import 'package:flutter/material.dart';

import '../services/rosbridge_service.dart';

/// rosbridgeとつながっていない間だけ、赤い帯と再接続のボタンを出す。
class ConnectionBanner extends StatelessWidget {
  const ConnectionBanner({super.key, required this.rosbridge, this.target = 'ロボット'});

  final RosbridgeService rosbridge;
  // どこにつながっていないか(ロボットか開発機か)。
  final String target;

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
              Text('$targetと未接続', style: const TextStyle(color: Colors.white, fontWeight: FontWeight.bold)),
              const SizedBox(width: 12),
              FilledButton.icon(
                onPressed: rosbridge.retryNow,
                style: FilledButton.styleFrom(backgroundColor: Colors.white, foregroundColor: Colors.red.shade700),
                icon: const Icon(Icons.refresh),
                label: const Text('再接続'),
              ),
            ],
          ),
        );
      },
    );
  }
}
