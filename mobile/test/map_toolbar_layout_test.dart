import 'package:diegoctl/services/rosbridge_service.dart';
import 'package:diegoctl/ui/map_screen.dart';
import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';

void main() {
  for (final width in [320.0, 412.0]) {
    testWidgets('map toolbar fits in $width dp without overflow', (tester) async {
      tester.view.physicalSize = Size(width * 2.625, 900 * 2.625);
      tester.view.devicePixelRatio = 2.625;
      addTearDown(tester.view.reset);
      await tester.pumpWidget(MaterialApp(home: MapScreen(rosbridge: RosbridgeService(), active: false)));
      await tester.pump();
      expect(tester.takeException(), isNull);
      expect(find.text('向きをリセット'), findsOneWidget);
      if (width >= 360) expect(find.text('保存'), findsOneWidget);
    });
  }
}
