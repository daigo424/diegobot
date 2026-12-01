import 'package:flutter/material.dart';

import '../services/settings_service.dart';

class SettingsScreen extends StatefulWidget {
  const SettingsScreen({super.key});

  @override
  State<SettingsScreen> createState() => _SettingsScreenState();
}

class _SettingsScreenState extends State<SettingsScreen> {
  final _settings = SettingsService.instance;
  late final _baseUrl = TextEditingController(text: _settings.dify.value.baseUrl);
  late final _apiKey = TextEditingController(text: _settings.dify.value.apiKey);
  bool _showKey = false;

  @override
  void dispose() {
    _baseUrl.dispose();
    _apiKey.dispose();
    super.dispose();
  }

  Future<void> _save() async {
    await _settings.saveDify(DifySettings(baseUrl: _baseUrl.text.trim(), apiKey: _apiKey.text.trim()));
    if (!mounted) return;
    ScaffoldMessenger.of(context).showSnackBar(const SnackBar(content: Text('保存した')));
    Navigator.of(context).pop();
  }

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      appBar: AppBar(title: const Text('設定')),
      body: ListView(
        padding: const EdgeInsets.all(16),
        children: [
          Text('Dify', style: Theme.of(context).textTheme.titleMedium),
          const SizedBox(height: 8),
          TextField(
            controller: _baseUrl,
            keyboardType: TextInputType.url,
            decoration: const InputDecoration(
              labelText: 'APIのURL',
              hintText: 'http://<サーバーのIPアドレス>:8080/v1',
              helperText:
                  'Difyのアプリの「APIアクセス」にある「バックエンドサービスAPI」のURL(http://localhost/v1)を、'
                  'このスマホから届く形に直したもの。localhostをサーバーのIPアドレスに変え、'
                  'ブラウザでDifyを開く時のポート番号(:8080)を付ける。',
              helperMaxLines: 4,
            ),
          ),
          const SizedBox(height: 16),
          TextField(
            controller: _apiKey,
            obscureText: !_showKey,
            decoration: InputDecoration(
              labelText: 'APIキー',
              hintText: 'app-...',
              helperText: '同じ「APIアクセス」の画面の「APIキー」から作ったキー。app-で始まる。',
              helperMaxLines: 2,
              suffixIcon: IconButton(
                icon: Icon(_showKey ? Icons.visibility_off : Icons.visibility),
                onPressed: () => setState(() => _showKey = !_showKey),
              ),
            ),
          ),
          const SizedBox(height: 8),
          Text('URLとAPIキーはこのスマホにだけ保存します。アプリを消すと消えます。', style: Theme.of(context).textTheme.bodySmall),
          const SizedBox(height: 24),
          FilledButton(onPressed: _save, child: const Text('保存')),
        ],
      ),
    );
  }
}
