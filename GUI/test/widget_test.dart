import 'package:flutter_test/flutter_test.dart';
import 'package:micropivot_m6_gui/main.dart';

void main() {
  testWidgets('M6 dashboard renders', (tester) async {
    await tester.pumpWidget(const M6App());
    expect(find.text('MicroPivot M6'), findsOneWidget);
    expect(find.text('主控连接'), findsOneWidget);
    expect(find.text('实时 3D 模拟'), findsOneWidget);
    expect(find.text('设置复位姿态'), findsOneWidget);
    expect(find.text('复位到保存姿态'), findsOneWidget);
    expect(find.text('末端坐标点'), findsOneWidget);
    expect(find.text('模拟运行'), findsOneWidget);
    expect(find.text('实际运行'), findsOneWidget);
  });
}
