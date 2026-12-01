import 'dart:async';
import 'dart:convert';
import 'dart:io';

import 'settings_service.dart';

/// エージェントの1ステップ(考えた内容と、呼んだツール・入力・結果)。
class AgentStep {
  AgentStep(this.id);

  final String id;
  int position = 0;
  String thought = '';
  String tool = '';
  String toolInput = '';
  String observation = '';
}

/// ストリーミングで届くDifyの出来事。答えの文章は少しずつ、ステップは同じidで書き足されながら届く。
sealed class DifyEvent {}

class AnswerChunk extends DifyEvent {
  AnswerChunk(this.text);
  final String text;
}

class StepUpdate extends DifyEvent {
  StepUpdate(this.step);
  final AgentStep step;
}

class ChatFinished extends DifyEvent {}

class ChatFailed extends DifyEvent {
  ChatFailed(this.message);
  final String message;
}

class ConversationSummary {
  ConversationSummary(this.id, this.name, this.updatedAt);
  final String id;
  final String name;
  final DateTime updatedAt;
}

/// 過去の会話の1往復(頼みごと・ステップ・答え)。
class PastExchange {
  PastExchange(this.query, this.answer, this.steps);
  final String query;
  final String answer;
  final List<AgentStep> steps;
}

class DifyException implements Exception {
  DifyException(this.message);
  final String message;
  @override
  String toString() => message;
}

/// DifyのチャットAPI(POST /v1/chat-messages、streaming)で、エージェントと会話する。
class DifyChatService {
  // Difyの会話はこのuserごとに分かれるので、Difyの画面で話した会話はアプリの一覧に出ない。
  static const _user = 'diegoctl';

  final _client = HttpClient()..connectionTimeout = const Duration(seconds: 10);
  final _steps = <String, AgentStep>{};
  String _conversationId = '';

  void newConversation() => _conversationId = '';

  void resumeConversation(String id) => _conversationId = id;

  Uri _uri(DifySettings settings, String path, [Map<String, String>? query]) =>
      Uri.parse('${settings.baseUrl.replaceAll(RegExp(r'/+$'), '')}/$path').replace(queryParameters: query);

  Future<Map<String, dynamic>> _getJson(String path, Map<String, String> query) async {
    final settings = SettingsService.instance.dify.value;
    if (!settings.isComplete) throw DifyException('設定でDifyのURLとAPIキーを入れてください');
    try {
      final request = await _client.getUrl(_uri(settings, path, {...query, 'user': _user}));
      request.headers.set(HttpHeaders.authorizationHeader, 'Bearer ${settings.apiKey}');
      final response = await request.close();
      final body = await response.transform(utf8.decoder).join();
      if (response.statusCode != HttpStatus.ok) {
        throw DifyException('Difyがエラーを返した(${response.statusCode}): $body');
      }
      return jsonDecode(body);
    } on IOException catch (e) {
      throw DifyException('Difyにつながらない: $e');
    } on FormatException {
      throw DifyException('Difyの返事が読めなかった(URLが違うかもしれない)');
    }
  }

  Future<List<ConversationSummary>> listConversations() async {
    final data = await _getJson('conversations', {'limit': '100'});
    return [
      for (final c in data['data'] as List)
        ConversationSummary(
          c['id'],
          (c['name'] as String?)?.isNotEmpty == true ? c['name'] : '(名前なし)',
          DateTime.fromMillisecondsSinceEpoch((c['updated_at'] ?? c['created_at'] ?? 0) * 1000),
        ),
    ];
  }

  Future<List<PastExchange>> loadConversation(String id) async {
    final data = await _getJson('messages', {'conversation_id': id, 'limit': '100'});
    final messages = (data['data'] as List).cast<Map<String, dynamic>>()
      ..sort((a, b) => (a['created_at'] ?? 0).compareTo(b['created_at'] ?? 0));
    return [
      for (final m in messages)
        PastExchange(
          m['query'] ?? '',
          m['answer'] ?? '',
          [
            for (final t in ((m['agent_thoughts'] as List?) ?? []).cast<Map<String, dynamic>>())
              _fillStep(AgentStep('${t['id']}'), t),
          ]..sort((a, b) => a.position.compareTo(b.position)),
        ),
    ];
  }

  Stream<DifyEvent> send(String query) async* {
    final settings = SettingsService.instance.dify.value;
    if (!settings.isComplete) {
      yield ChatFailed('設定でDifyのURLとAPIキーを入れてください');
      return;
    }
    try {
      final request = await _client.postUrl(_uri(settings, 'chat-messages'));
      request.headers
        ..set(HttpHeaders.authorizationHeader, 'Bearer ${settings.apiKey}')
        ..contentType = ContentType.json;
      request.add(
        utf8.encode(
          jsonEncode({
            'inputs': {},
            'query': query,
            'response_mode': 'streaming',
            'conversation_id': _conversationId,
            'user': _user,
          }),
        ),
      );
      final response = await request.close();
      if (response.statusCode != HttpStatus.ok) {
        final body = await response.transform(utf8.decoder).join();
        yield ChatFailed('Difyがエラーを返した(${response.statusCode}): $body');
        return;
      }
      await for (final line in response.transform(utf8.decoder).transform(const LineSplitter())) {
        if (!line.startsWith('data:')) continue;
        final Map<String, dynamic> data = jsonDecode(line.substring(5).trim());
        final conversationId = data['conversation_id'];
        if (conversationId is String && conversationId.isNotEmpty) _conversationId = conversationId;
        switch (data['event']) {
          case 'message' || 'agent_message':
            yield AnswerChunk(data['answer'] ?? '');
          case 'agent_thought':
            yield StepUpdate(_mergeStep(data));
          case 'message_end':
            yield ChatFinished();
            return;
          case 'error':
            yield ChatFailed(data['message'] ?? 'Difyでエラーが起きた');
            return;
        }
      }
      yield ChatFinished();
    } on Exception catch (e) {
      yield ChatFailed('Difyにつながらない: $e');
    }
  }

  // 同じステップが、考えた内容→ツールの結果の順に同じidで何度か届くので、空でない値で上書きしていく。
  AgentStep _mergeStep(Map<String, dynamic> data) {
    final id = '${data['id']}';
    return _fillStep(_steps.putIfAbsent(id, () => AgentStep(id)), data);
  }

  AgentStep _fillStep(AgentStep step, Map<String, dynamic> data) {
    step.position = data['position'] ?? step.position;
    String text(String key) {
      final value = data[key];
      if (value == null) return '';
      return value is String ? value : jsonEncode(value);
    }

    for (final (key, apply) in [
      ('thought', (String v) => step.thought = v),
      ('tool', (String v) => step.tool = v),
      ('tool_input', (String v) => step.toolInput = v),
      ('observation', (String v) => step.observation = v),
    ]) {
      final value = text(key);
      if (value.isNotEmpty) apply(value);
    }
    return step;
  }

  void dispose() => _client.close(force: true);
}
