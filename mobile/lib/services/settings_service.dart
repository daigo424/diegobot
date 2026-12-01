import 'package:flutter/foundation.dart';
import 'package:shared_preferences/shared_preferences.dart';

/// Difyにつなぐための設定。端末に保存し、アプリを消すと消える。
class DifySettings {
  const DifySettings({required this.baseUrl, required this.apiKey});

  final String baseUrl;
  final String apiKey;

  bool get isComplete => baseUrl.isNotEmpty && apiKey.isNotEmpty;
}

class SettingsService {
  SettingsService._();

  static final instance = SettingsService._();

  static const _baseUrlKey = 'dify_base_url';
  static const _apiKeyKey = 'dify_api_key';

  final ValueNotifier<DifySettings> dify =
      ValueNotifier(const DifySettings(baseUrl: '', apiKey: ''));

  Future<void> load() async {
    final prefs = await SharedPreferences.getInstance();
    dify.value = DifySettings(
      baseUrl: prefs.getString(_baseUrlKey) ?? '',
      apiKey: prefs.getString(_apiKeyKey) ?? '',
    );
  }

  Future<void> saveDify(DifySettings settings) async {
    final prefs = await SharedPreferences.getInstance();
    await prefs.setString(_baseUrlKey, settings.baseUrl);
    await prefs.setString(_apiKeyKey, settings.apiKey);
    dify.value = settings;
  }
}
