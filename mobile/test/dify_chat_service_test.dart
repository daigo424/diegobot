import 'dart:convert';
import 'dart:io';

import 'package:diegoctl/services/dify_chat_service.dart';
import 'package:diegoctl/services/settings_service.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:shared_preferences/shared_preferences.dart';

void main() {
  test('reads answer chunks and merges agent steps from the streaming API', () async {
    final server = await HttpServer.bind(InternetAddress.loopbackIPv4, 0);
    Map<String, dynamic>? body;
    server.listen((request) async {
      body = jsonDecode(await utf8.decoder.bind(request).join());
      expect(request.uri.path, '/v1/chat-messages');
      expect(request.headers.value('authorization'), 'Bearer app-test');
      request.response.headers.contentType = ContentType('text', 'event-stream', charset: 'utf-8');
      for (final event in [
        {'event': 'agent_thought', 'id': 't1', 'position': 1, 'thought': '探す', 'tool': 'search', 'tool_input': '{"search": {"queries": ["blue block"]}}', 'observation': '', 'conversation_id': 'c1'},
        {'event': 'ping'},
        {'event': 'agent_thought', 'id': 't1', 'position': 1, 'thought': '', 'tool': 'search', 'tool_input': '', 'observation': '{"success": true}', 'conversation_id': 'c1'},
        {'event': 'agent_message', 'answer': '見つけ', 'conversation_id': 'c1'},
        {'event': 'agent_message', 'answer': 'ました', 'conversation_id': 'c1'},
        {'event': 'message_end', 'conversation_id': 'c1'},
      ]) {
        request.response.write('data: ${jsonEncode(event)}\n\n');
        await request.response.flush();
      }
      await request.response.close();
    });

    SharedPreferences.setMockInitialValues({});
    await SettingsService.instance
        .saveDify(DifySettings(baseUrl: 'http://127.0.0.1:${server.port}/v1/', apiKey: 'app-test'));
    final service = DifyChatService();
    final events = await service.send('青い積み木を探して').toList();

    expect(body!['query'], '青い積み木を探して');
    expect(body!['response_mode'], 'streaming');
    expect(events.whereType<AnswerChunk>().map((e) => e.text).join(), '見つけました');
    final step = events.whereType<StepUpdate>().last.step;
    expect(step.thought, '探す');
    expect(step.tool, 'search');
    expect(step.observation, '{"success": true}');
    expect(events.last, isA<ChatFinished>());

    // 2回目は同じ会話のidを送る。
    await service.send('つかんで').toList();
    expect(body!['conversation_id'], 'c1');
    service.dispose();
    await server.close(force: true);
  });

  test('lists past conversations and loads one in time order with its steps', () async {
    final server = await HttpServer.bind(InternetAddress.loopbackIPv4, 0);
    server.listen((request) {
      expect(request.uri.queryParameters['user'], 'diegoctl');
      final body = switch (request.uri.path) {
        '/v1/conversations' => {
          'data': [
            {'id': 'c1', 'name': '積み木', 'created_at': 100, 'updated_at': 200},
          ],
        },
        '/v1/messages' => {
          'data': [
            {'query': 'つかんで', 'answer': 'つかみました', 'created_at': 20, 'agent_thoughts': []},
            {
              'query': '探して',
              'answer': '見つけました',
              'created_at': 10,
              'agent_thoughts': [
                {'id': 't2', 'position': 2, 'thought': '答える', 'tool': '', 'tool_input': '', 'observation': ''},
                {'id': 't1', 'position': 1, 'thought': '探す', 'tool': 'search', 'tool_input': '{}', 'observation': 'ok'},
              ],
            },
          ],
        },
        _ => {},
      };
      request.response
        ..headers.contentType = ContentType.json
        ..write(jsonEncode(body))
        ..close();
    });

    SharedPreferences.setMockInitialValues({});
    await SettingsService.instance
        .saveDify(DifySettings(baseUrl: 'http://127.0.0.1:${server.port}/v1', apiKey: 'app-test'));
    final service = DifyChatService();
    final conversations = await service.listConversations();
    expect(conversations.single.name, '積み木');
    final exchanges = await service.loadConversation('c1');
    expect(exchanges.map((e) => e.query), ['探して', 'つかんで']);
    expect(exchanges.first.steps.map((s) => s.tool), ['search', '']);
    service.dispose();
    await server.close(force: true);
  });

  test('asks for the settings when they are missing', () async {
    SharedPreferences.setMockInitialValues({});
    await SettingsService.instance.saveDify(const DifySettings(baseUrl: '', apiKey: ''));
    final events = await DifyChatService().send('こんにちは').toList();
    expect(events.single, isA<ChatFailed>());
  });
}
