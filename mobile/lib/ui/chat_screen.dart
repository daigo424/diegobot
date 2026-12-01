import 'dart:async';
import 'dart:convert';

import 'package:flutter/material.dart';
import 'package:flutter/services.dart';

import '../services/dify_chat_service.dart';
import '../services/settings_service.dart';
import 'conversations_screen.dart';
import 'settings_screen.dart';

class _Message {
  _Message.user(this.text) : fromUser = true, done = true;
  _Message.agent() : fromUser = false, text = '', done = false;
  _Message.past(PastExchange exchange) : fromUser = false, text = exchange.answer, done = true {
    steps.addAll(exchange.steps);
  }

  final bool fromUser;
  String text;
  final steps = <AgentStep>[];
  String? error;
  bool done;
}

/// Difyのエージェントとの会話。答えの上に、考えた内容と呼んだツールをステップごとに開閉式で出す。
class ChatScreen extends StatefulWidget {
  const ChatScreen({super.key});

  @override
  State<ChatScreen> createState() => _ChatScreenState();
}

class _ChatScreenState extends State<ChatScreen> {
  final _service = DifyChatService();
  final _input = TextEditingController();
  final _scroll = ScrollController();
  final _messages = <_Message>[];
  StreamSubscription<DifyEvent>? _reply;

  bool _loading = false;

  bool get _busy => _reply != null || _loading;

  @override
  void dispose() {
    _reply?.cancel();
    _service.dispose();
    _input.dispose();
    _scroll.dispose();
    super.dispose();
  }

  void _send([String? text]) {
    final query = (text ?? _input.text).trim();
    if (query.isEmpty || _busy) return;
    final answer = _Message.agent();
    setState(() {
      _messages.addAll([_Message.user(query), answer]);
      if (text == null) _input.clear();
    });
    _scrollToEnd();
    _reply = _service.send(query).listen(
      (event) {
        setState(() {
          switch (event) {
            case AnswerChunk(:final text):
              answer.text += text;
            case StepUpdate(:final step):
              if (!answer.steps.contains(step)) answer.steps.add(step);
              answer.steps.sort((a, b) => a.position.compareTo(b.position));
            case ChatFailed(:final message):
              answer.error = message;
            case ChatFinished():
              break;
          }
        });
        _scrollToEnd();
      },
      onDone: () => setState(() {
        answer.done = true;
        _reply = null;
      }),
    );
  }

  void _newConversation() {
    _reply?.cancel();
    _service.newConversation();
    setState(() {
      _messages.clear();
      _reply = null;
    });
  }

  void _openSettings() => Navigator.of(context).push(MaterialPageRoute(builder: (_) => const SettingsScreen()));

  Future<void> _openHistory() async {
    final id = await Navigator.of(context)
        .push<String>(MaterialPageRoute(builder: (_) => ConversationsScreen(service: _service)));
    if (id == null || !mounted) return;
    _reply?.cancel();
    setState(() {
      _reply = null;
      _loading = true;
      _messages.clear();
    });
    try {
      final exchanges = await _service.loadConversation(id);
      _service.resumeConversation(id);
      setState(() {
        for (final e in exchanges) {
          _messages.addAll([_Message.user(e.query), _Message.past(e)]);
        }
      });
      _scrollToEnd();
    } on DifyException catch (e) {
      if (mounted) ScaffoldMessenger.of(context).showSnackBar(SnackBar(content: Text('$e')));
    } finally {
      if (mounted) setState(() => _loading = false);
    }
  }

  void _scrollToEnd() {
    WidgetsBinding.instance.addPostFrameCallback((_) {
      if (_scroll.hasClients) _scroll.jumpTo(_scroll.position.maxScrollExtent);
    });
  }

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      appBar: AppBar(
        title: const Text('チャット'),
        actions: [
          IconButton(tooltip: '過去の会話', icon: const Icon(Icons.history), onPressed: _busy ? null : _openHistory),
          IconButton(tooltip: '新しい会話', icon: const Icon(Icons.add_comment_outlined), onPressed: _newConversation),
          IconButton(tooltip: '設定', icon: const Icon(Icons.settings), onPressed: _openSettings),
        ],
      ),
      body: ValueListenableBuilder(
        valueListenable: SettingsService.instance.dify,
        builder: (context, settings, _) => settings.isComplete ? _buildChat() : _buildNeedsSettings(),
      ),
    );
  }

  Widget _buildNeedsSettings() {
    return Center(
      child: Padding(
        padding: const EdgeInsets.all(24),
        child: Column(
          mainAxisSize: MainAxisSize.min,
          children: [
            const Icon(Icons.settings_suggest_outlined, size: 48),
            const SizedBox(height: 12),
            const Text('チャットを使うには、DifyのAPIのURLとAPIキーを設定してください', textAlign: TextAlign.center),
            const SizedBox(height: 16),
            FilledButton.icon(onPressed: _openSettings, icon: const Icon(Icons.settings), label: const Text('設定を開く')),
          ],
        ),
      ),
    );
  }

  Widget _buildChat() {
    return Column(
      children: [
        Expanded(
          child: _loading
              ? const Center(child: CircularProgressIndicator())
              : _messages.isEmpty
              ? const Center(child: Text('ロボットへの頼みごとを書いてください'))
              : ListView.builder(
                  controller: _scroll,
                  padding: const EdgeInsets.all(12),
                  itemCount: _messages.length,
                  itemBuilder: (context, i) => _buildMessage(_messages[i]),
                ),
        ),
        SafeArea(
          top: false,
          child: Padding(
            padding: const EdgeInsets.fromLTRB(12, 4, 8, 8),
            child: Row(
              children: [
                Expanded(
                  child: TextField(
                    controller: _input,
                    minLines: 1,
                    maxLines: 4,
                    textInputAction: TextInputAction.send,
                    onSubmitted: (_) => _send(),
                    decoration: const InputDecoration(hintText: '例: 青い積み木を持ってきて', border: OutlineInputBorder()),
                  ),
                ),
                const SizedBox(width: 8),
                IconButton.filled(onPressed: _busy ? null : () => _send(), icon: const Icon(Icons.send)),
              ],
            ),
          ),
        ),
      ],
    );
  }

  Widget _buildMessage(_Message message) {
    final scheme = Theme.of(context).colorScheme;
    if (message.fromUser) {
      return Align(
        alignment: Alignment.centerRight,
        child: Container(
          margin: const EdgeInsets.only(left: 48, bottom: 8),
          padding: const EdgeInsets.all(12),
          decoration: BoxDecoration(color: scheme.primaryContainer, borderRadius: BorderRadius.circular(12)),
          // 長押しは範囲選択に使うため、送り直しなどはタップで出す。
          child: SelectableText(message.text, onTap: () => _showUserMessageActions(message.text)),
        ),
      );
    }
    return Container(
      margin: const EdgeInsets.only(right: 24, bottom: 12),
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.start,
        children: [
          for (final step in message.steps) _buildStep(step),
          if (message.text.isNotEmpty)
            Container(
              width: double.infinity,
              padding: const EdgeInsets.all(12),
              decoration: BoxDecoration(color: scheme.surfaceContainerHighest, borderRadius: BorderRadius.circular(12)),
              child: Row(
                crossAxisAlignment: CrossAxisAlignment.start,
                children: [
                  Expanded(child: SelectableText(message.text)),
                  if (message.done) _copyButton(message.text),
                ],
              ),
            ),
          if (message.error != null) Text(message.error!, style: TextStyle(color: scheme.error)),
          if (!message.done && message.error == null)
            const Padding(
              padding: EdgeInsets.all(8),
              child: SizedBox(width: 16, height: 16, child: CircularProgressIndicator(strokeWidth: 2)),
            ),
        ],
      ),
    );
  }

  Widget _buildStep(AgentStep step) {
    final title = step.tool.isNotEmpty ? 'ツール: ${step.tool}' : '考えた内容';
    final waiting = step.tool.isNotEmpty && step.observation.isEmpty;
    return Card(
      margin: const EdgeInsets.only(bottom: 6),
      child: ExpansionTile(
        dense: true,
        leading: Icon(step.tool.isNotEmpty ? Icons.build_outlined : Icons.psychology_outlined, size: 20),
        title: Text(title),
        subtitle: waiting ? const Text('実行中…') : null,
        childrenPadding: const EdgeInsets.fromLTRB(16, 0, 16, 12),
        expandedCrossAxisAlignment: CrossAxisAlignment.start,
        children: [
          if (step.thought.isNotEmpty) _section('考えた内容', step.thought),
          if (step.toolInput.isNotEmpty) _section('入力', _pretty(step.toolInput)),
          if (step.observation.isNotEmpty) _section('結果', _pretty(step.observation)),
        ],
      ),
    );
  }

  Widget _section(String label, String body) {
    return Padding(
      padding: const EdgeInsets.only(top: 8),
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.start,
        children: [
          Row(
            children: [
              Expanded(child: Text(label, style: Theme.of(context).textTheme.labelMedium)),
              _copyButton(body),
            ],
          ),
          SelectableText(body, style: const TextStyle(fontFamily: 'monospace', fontSize: 12)),
        ],
      ),
    );
  }

  Widget _copyButton(String text) {
    return IconButton(
      tooltip: 'コピー',
      visualDensity: VisualDensity.compact,
      iconSize: 18,
      icon: const Icon(Icons.copy),
      onPressed: () => _copy(text),
    );
  }

  Future<void> _copy(String text) async {
    await Clipboard.setData(ClipboardData(text: text));
    if (!mounted) return;
    ScaffoldMessenger.of(context)
      ..hideCurrentSnackBar()
      ..showSnackBar(const SnackBar(content: Text('コピーしました'), duration: Duration(seconds: 1)));
  }

  void _showUserMessageActions(String text) {
    showModalBottomSheet<void>(
      context: context,
      builder: (sheet) => SafeArea(
        child: Column(
          mainAxisSize: MainAxisSize.min,
          children: [
            ListTile(
              leading: const Icon(Icons.replay),
              title: const Text('もう一度送る'),
              enabled: !_busy,
              onTap: () {
                Navigator.pop(sheet);
                _send(text);
              },
            ),
            ListTile(
              leading: const Icon(Icons.edit_outlined),
              title: const Text('入力欄に入れて直す'),
              onTap: () {
                Navigator.pop(sheet);
                _input.text = text;
                _input.selection = TextSelection.collapsed(offset: text.length);
              },
            ),
            ListTile(
              leading: const Icon(Icons.copy),
              title: const Text('コピー'),
              onTap: () {
                Navigator.pop(sheet);
                _copy(text);
              },
            ),
          ],
        ),
      ),
    );
  }

  // ツールの入力と結果はJSONの文字列で届くので、読めるように字下げする。
  String _pretty(String text) {
    try {
      return const JsonEncoder.withIndent('  ').convert(jsonDecode(text));
    } on FormatException {
      return text;
    }
  }
}
