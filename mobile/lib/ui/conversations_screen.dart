import 'package:flutter/material.dart';

import '../services/dify_chat_service.dart';

/// Difyに残っている過去の会話の一覧。選んだ会話のidを返す。
class ConversationsScreen extends StatefulWidget {
  const ConversationsScreen({super.key, required this.service});

  final DifyChatService service;

  @override
  State<ConversationsScreen> createState() => _ConversationsScreenState();
}

class _ConversationsScreenState extends State<ConversationsScreen> {
  late Future<List<ConversationSummary>> _conversations = widget.service.listConversations();

  String _date(DateTime t) =>
      '${t.year}/${t.month}/${t.day} ${t.hour.toString().padLeft(2, '0')}:${t.minute.toString().padLeft(2, '0')}';

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      appBar: AppBar(title: const Text('過去の会話')),
      body: FutureBuilder(
        future: _conversations,
        builder: (context, snapshot) {
          if (snapshot.hasError) {
            return Center(
              child: Padding(
                padding: const EdgeInsets.all(24),
                child: Column(
                  mainAxisSize: MainAxisSize.min,
                  children: [
                    Text('${snapshot.error}', textAlign: TextAlign.center),
                    const SizedBox(height: 16),
                    OutlinedButton(
                      onPressed: () => setState(() => _conversations = widget.service.listConversations()),
                      child: const Text('もう一度読む'),
                    ),
                  ],
                ),
              ),
            );
          }
          if (!snapshot.hasData) return const Center(child: CircularProgressIndicator());
          final conversations = snapshot.data!;
          if (conversations.isEmpty) return const Center(child: Text('まだ会話はありません'));
          return ListView.separated(
            itemCount: conversations.length,
            separatorBuilder: (_, _) => const Divider(height: 1),
            itemBuilder: (context, i) {
              final c = conversations[i];
              return ListTile(
                title: Text(c.name, maxLines: 1, overflow: TextOverflow.ellipsis),
                subtitle: Text(_date(c.updatedAt)),
                onTap: () => Navigator.of(context).pop(c.id),
              );
            },
          );
        },
      ),
    );
  }
}
