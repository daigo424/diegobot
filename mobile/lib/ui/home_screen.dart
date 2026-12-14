import 'package:flutter/material.dart';

import '../services/rosbridge_service.dart';
import '../services/settings_service.dart';
import 'camera_screen.dart';
import 'chat_screen.dart';
import 'joystick_screen.dart';
import 'map_screen.dart';

/// 下のタブで「操縦」「カメラ」「地図」「チャット」を切り替える。タブを替えても、ロボットとの接続と会話は続ける。
class HomeScreen extends StatefulWidget {
  const HomeScreen({super.key});

  @override
  State<HomeScreen> createState() => _HomeScreenState();
}

class _HomeScreenState extends State<HomeScreen> {
  static const _cameraTab = 1;
  static const _mapTab = 2;

  final _rosbridge = RosbridgeService();
  // 物体検出はサーバーで動き、ラズパイのrosbridgeからは見えないことがあるため、探した結果の画像はサーバーのrosbridgeから受ける。
  // サーバーのIPアドレスは、チャットの設定のDifyのURLのものを使う。
  final _serverRosbridge = RosbridgeService(resolveHost: () async {
    final host = Uri.tryParse(SettingsService.instance.dify.value.baseUrl)?.host ?? '';
    return host.isEmpty ? null : host;
  });
  int _tab = 0;

  @override
  void initState() {
    super.initState();
    _rosbridge.connect();
    _serverRosbridge.connect();
    SettingsService.instance.dify.addListener(_serverRosbridge.retryNow);
  }

  @override
  void dispose() {
    SettingsService.instance.dify.removeListener(_serverRosbridge.retryNow);
    _rosbridge.stop();
    _serverRosbridge.stop();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      body: IndexedStack(
        index: _tab,
        children: [
          JoystickScreen(rosbridge: _rosbridge, serverRosbridge: _serverRosbridge, active: _tab == 0),
          CameraScreen(rosbridge: _rosbridge, serverRosbridge: _serverRosbridge, active: _tab == _cameraTab),
          // 地図のノードは開発機で動くため、サーバーのrosbridgeとやり取りする。
          MapScreen(rosbridge: _serverRosbridge, active: _tab == _mapTab),
          const ChatScreen(),
        ],
      ),
      bottomNavigationBar: NavigationBar(
        selectedIndex: _tab,
        onDestinationSelected: (i) => setState(() => _tab = i),
        destinations: const [
          NavigationDestination(icon: Icon(Icons.gamepad_outlined), selectedIcon: Icon(Icons.gamepad), label: '操縦'),
          NavigationDestination(
              icon: Icon(Icons.videocam_outlined), selectedIcon: Icon(Icons.videocam), label: 'カメラ'),
          NavigationDestination(icon: Icon(Icons.map_outlined), selectedIcon: Icon(Icons.map), label: '地図'),
          NavigationDestination(
              icon: Icon(Icons.chat_bubble_outline), selectedIcon: Icon(Icons.chat_bubble), label: 'チャット'),
        ],
      ),
    );
  }
}
