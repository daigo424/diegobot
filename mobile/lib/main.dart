import 'package:flutter/material.dart';

import 'services/settings_service.dart';
import 'ui/provisioning_screen.dart';

Future<void> main() async {
  WidgetsFlutterBinding.ensureInitialized();
  await SettingsService.instance.load();
  runApp(const DiegoctlApp());
}

class DiegoctlApp extends StatelessWidget {
  const DiegoctlApp({super.key});

  @override
  Widget build(BuildContext context) {
    return MaterialApp(
      title: 'diegoctl',
      theme: ThemeData(colorSchemeSeed: Colors.blue, useMaterial3: true),
      home: const ProvisioningScreen(),
    );
  }
}
