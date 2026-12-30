import 'dart:async';
import 'dart:convert';
import 'dart:io';

import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:micropivot_m6_gui/joint_home.dart';
import 'package:micropivot_m6_gui/main.dart';
import 'package:micropivot_m6_gui/m6_protocol.dart';

const _home = [-89.67497, 67.93244, 112.39912, 4.7577, 63.04161, -104.3099];
const _button = '复位到保存姿态';
const _import = '导入复位角到 MCU';

class _Board extends M6ProtocolClient {
  _Board() : super('mock');

  bool _open = false;
  bool loseWrite = false;
  bool reject = false;
  bool scanFailure = false;
  bool watchdog = false;
  bool wrongTcp = false;
  final posePlans = <Map<String, dynamic>>[];
  bool previewOnly = false;
  bool holding = false;
  bool ready = false;
  Completer<void>? pausePlan;
  int waitSamples = 0;
  bool detour = false;
  bool failTask = false;
  final plans = <List<double>>[];
  int tasks = 0;
  final calls = <String>[];
  List<double> q = [-9.4, -31.9, 101.6, 160.7, -40.6, -104.31];
  List<double>? planned;
  List<bool> valid = List.filled(6, true);
  List<double> saved = _home;
  List<List<num>> limits = [
    for (final n in [180, 75, 120, 180, 90, 180]) [-n, n],
  ];

  @override
  String get actualPath =>
      '/dev/serial/by-id/usb-MCU_Main_MicroPivot-M6_Joint_Control_ABC-if02';
  @override
  bool get isOpen => _open;

  @override
  Future<void> connect() async {
    _open = true;
    profile = {
      'ops': [
        'STATE',
        'GET_JOINT_CONFIG',
        'SET_HOME',
        'PLAN',
        'REACHABILITY',
        'ENABLE',
        'EXECUTE',
        'TASK',
        'HEARTBEAT',
      ],
      'tool_rev': 1,
      'zone_rev': 1,
      'station': 'station1',
      'kinds': ['MOVEJ', 'MOVEP'],
    };
  }

  @override
  Future<void> close() async => _open = false;

  Map<String, dynamic> get config => {
    'home_deg': saved,
    'home_valid': valid,
    'persistent': true,
    'limits_deg': limits,
  };

  @override
  Future<Map<String, dynamic>> request(
    String operation, [
    Map<String, dynamic>? args,
  ]) async {
    calls.add(operation);
    switch (operation) {
      case 'STATE':
        if (scanFailure) {
          throw M6ProtocolError(
            'STATE feedback',
            code: 'feedback',
            detail: {'reason': 'can_tx_error', 'axis': 1},
          );
        }
        return {
          'mode': watchdog
              ? 'FAULT'
              : holding || ready
              ? 'READY'
              : 'LOCKED',
          if (watchdog) 'fault': 'watchdog',
          'locked': !holding && !ready,
          'enabled': holding,
          'q_deg': q,
          'tcp': [0, -130, 50, 180, 0, 15],
          'velocity_rad_s': List.filled(6, 0.0),
          'task_id': null,
          'phase': holding ? 5 : -1,
          'target_deg': holding ? planned : null,
          'tool_type': 'bare',
          'quiet_ms': 3100,
          'stop_state': waitSamples-- > 0 ? 'sampling' : 'observed_still',
        };
      case 'GET_JOINT_CONFIG':
        return config;
      case 'SET_HOME':
        final rounded = <double>[
          for (final v in args!['q_deg'] as List) (v * 1000).round() / 1000,
        ];
        if (!loseWrite) {
          saved = rounded;
          valid = List.filled(6, true);
        }
        return {
          ...config,
          'home_deg': rounded,
          'home_valid': List.filled(6, true),
        };
      case 'REACHABILITY':
        return {
          'reachable': false,
          'axis': 4,
          'reason': 'joint_limit',
          'tool_rev': 1,
          'zone_rev': 1,
          'truncated': false,
          'candidates': [
            <String, dynamic>{
              'xyz_mm': [0, -130, 52.5],
              'rpy_deg': [180, 0, 15],
              'q_deg': _home,
              'position_error_mm': 2.5,
              'orientation_error_deg': 0,
            },
          ],
        };
      case 'PLAN':
        final pose = args!['kind'] == 'MOVEP';
        if (pose) posePlans.add(args);
        planned = pose ? _home : sixAngles(args['q_deg']);
        plans.add(planned!);
        if (pausePlan != null) await pausePlan!.future;
        if (reject) {
          throw M6ProtocolError('PLAN 拒绝 joint_limit', code: 'joint_limit');
        }
        return {
          'plan_id': 'p1',
          'preview_only': previewOnly,
          'tool_rev': 1,
          'zone_rev': 1,
          'start_deg': q,
          'end_deg': planned,
          if (pose) 'duration_s': args['duration_s'],
          if (pose) 'end_tcp': [0, -130, wrongTcp ? 55 : 50, -180, 0, 15],
        };
      case 'ENABLE':
        ready = true;
        return {'mode': 'READY', 'locked': false};
      case 'EXECUTE':
        ready = false;
        tasks = 0;
        holding = false;
        return {'task_id': 't1'};
      case 'STOP':
        holding = false;
        return {'mode': 'STOPPING'};
      case 'TASK':
        if (failTask) {
          return {
            'task_id': 't1',
            'status': 'FAILED',
            'error': 'worker',
            'detail': {
              'reason': 'joint_limit',
              'axis': 4,
              'measured_deg': -.003,
            },
          };
        }
        holding = ++tasks == 2;
        if (holding) q = planned!;
        return {'task_id': 't1', 'status': holding ? 'DONE' : 'RUNNING'};
      case 'HEARTBEAT':
        throw M6ProtocolError('locked', code: 'locked');
      default:
        throw StateError(operation);
    }
  }
}

bool _active(WidgetTester tester, String text) =>
    tester
        .widget<ButtonStyleButton>(
          find
              .ancestor(
                of: find.text(text),
                matching: find.byWidgetPredicate((w) => w is ButtonStyleButton),
              )
              .first,
        )
        .onPressed !=
    null;

void main() {
  test('停稳要求连续六帧总波动不超过 0.1 度', () {
    final drift = List.generate(6, (i) => <double>[0, 0, 0, 0, .05 * i, 0]);
    expect(holdWindowStable(drift), isFalse);
    expect(holdWindowStable(drift.take(5).toList()), isFalse);
    expect(holdWindowStable(List.filled(6, drift.last)), isTrue);
  });
  late Directory root;
  setUp(() {
    root = Directory.systemTemp.createTempSync('m6-home-');
    final config = Directory('${root.path}/MCUMain/config')
      ..createSync(recursive: true);
    File('${config.path}/home.json').writeAsStringSync(
      jsonEncode({
        'schema': 1,
        'serial': 'ABC',
        'zone_revision': 'station1',
        'q_deg': _home,
      }),
    );
  });
  tearDown(() => root.deleteSync(recursive: true));

  Future<void> connect(WidgetTester tester, _Board board) async {
    tester.view.physicalSize = const Size(1450, 1700);
    tester.view.devicePixelRatio = 1;
    addTearDown(tester.view.resetPhysicalSize);
    addTearDown(tester.view.resetDevicePixelRatio);
    await tester.pumpWidget(
      MaterialApp(
        home: M6HomePage(
          client: board,
          projectRoot: root.path,
          homePlanner: (r) async => [
            if (board.detour)
              (target: <double>[-60, 45, 90, 12, 60, -100], ms: 8000),
            (target: sixAngles(r['home'])!, ms: 8000),
          ],
        ),
      ),
    );
    await tester.tap(find.text('连接'));
    await tester.pumpAndSettle();
    expect(board.calls, contains('GET_JOINT_CONFIG'));
  }

  Future<void> finishMotion(WidgetTester tester) async {
    // Between USB samples there may be no scheduled Flutter frame.
    await tester.pump();
    for (int tick = 0; tick < 50 && !_active(tester, '断开'); ++tick) {
      await tester.pump(const Duration(milliseconds: 200));
    }
    expect(_active(tester, '断开'), isTrue);
    await tester.pumpAndSettle();
  }

  testWidgets(
    'CAN scan loss invalidates feedback and recovers without commands',
    (tester) async {
      final b = _Board()..scanFailure = true;
      await connect(tester, b);
      expect(find.textContaining('CAN 发送失败（轮询至 J1）'), findsOneWidget);
      expect(find.text('未取得实时姿态'), findsOneWidget);
      expect(find.text('当前角度未知'), findsOneWidget);
      expect(find.textContaining('MCU 复位角  '), findsOneWidget);
      expect(_active(tester, _button), isFalse);
      b.scanFailure = false;
      b.watchdog = true;
      await tester.pump(const Duration(milliseconds: 800));
      await tester.pumpAndSettle();
      expect(find.textContaining('CAN 发送失败'), findsNothing);
      expect(find.textContaining('驱动通信超时配置不匹配'), findsOneWidget);
      expect(find.text('当前角度未知'), findsNothing);
      expect(_active(tester, _button), isFalse);
      b.watchdog = false;
      await tester.pump(const Duration(milliseconds: 800));
      await tester.pumpAndSettle();
      expect(_active(tester, _button), isTrue);
      expect(find.textContaining('超时参数尚未匹配'), findsNothing);
      expect(b.calls, everyElement(isIn(['STATE', 'GET_JOINT_CONFIG'])));
      await tester.pumpWidget(const SizedBox.shrink());
    },
  );

  testWidgets(
    'J3 beyond configured and nominal limits returns directly to Flash home',
    (tester) async {
      final b = _Board()
        ..q = [-93.901, 13.269, 121.149, 18.395, 44.740, 86.811]
        ..limits[2] = [-110, 110]
        ..saved = [-89.675, 67.932, 90, 15, 63.042, 100];
      await connect(tester, b);
      expect(find.textContaining('J3 当前在限位外。可点'), findsOneWidget);
      expect(_active(tester, _button), isTrue);
      await tester.tap(find.text(_button));
      await finishMotion(tester);
      expect(b.plans, [b.saved]);
      expect(b.calls, isNot(contains('SET_JOINT_LIMIT')));
      expect(b.calls, isNot(contains('CLEAR_FAULT')));
      await tester.pumpWidget(const SizedBox.shrink());
    },
  );

  test('home requires all six validity bits and finite values', () {
    final b = _Board();
    expect(targetIssue(_home, b.config), isNull);
    expect(targetIssue([..._home.take(5), 178.0], b.config), contains('J6'));
    expect(
      targetIssue([..._home.take(2), 119.0, ..._home.skip(3)], b.config),
      contains('J3'),
    );
    expect(flashHome(b.config), _home);
    expect(flashHome({...b.config, 'home_valid': null}), isNull);
    expect(
      flashHome({...b.config, 'home_valid': List.filled(5, true)}),
      isNull,
    );
    expect(
      flashHome({
        ...b.config,
        'home_deg': [..._home.take(5), double.nan],
      }),
      isNull,
    );
    final backup = HomeBackup.read(root.path)!;
    expect(backup.matches(b.actualPath, 'station1'), isTrue);
    expect(backup.matches(b.actualPath, 'station2'), isFalse);
    expect(
      backup.matches(b.actualPath.replaceFirst('ABC', 'DEF'), 'station1'),
      isFalse,
    );
  });

  testWidgets('empty and partial home never become a real target', (
    tester,
  ) async {
    final b = _Board()
      ..valid = List.filled(6, false)
      ..saved = List.filled(6, 0.0);
    b.q[5] = 181.0;
    await connect(tester, b);
    expect(find.textContaining('0/6 轴有效'), findsOneWidget);
    expect(find.textContaining('J6 反馈超出绝对角度范围'), findsOneWidget);
    expect(_active(tester, _button), isFalse);
    expect(_active(tester, _import), isTrue);
    b.q[5] = -104.31;
    b.saved = _home;
    b.valid = List.filled(6, true)..[2] = false;
    await tester.pump(const Duration(milliseconds: 750));
    await tester.pump();
    expect(find.textContaining('5/6 轴有效'), findsOneWidget);
    expect(_active(tester, _button), isFalse);
    expect(b.calls, everyElement(isIn(['STATE', 'GET_JOINT_CONFIG'])));
    await tester.pumpWidget(const SizedBox.shrink());
  });

  for (final lost in [false, true]) {
    testWidgets(
      'backup import requires confirmation and independent readback (lost=$lost)',
      (tester) async {
        final b = _Board()
          ..valid = List.filled(6, false)
          ..loseWrite = lost;
        b.q[5] = 181.0;
        await connect(tester, b);
        await tester.tap(find.text(_import));
        await tester.pumpAndSettle();
        expect(b.calls, isNot(contains('SET_HOME')));
        await tester.tap(find.text('确认写入'));
        await tester.pumpAndSettle();
        expect(b.calls.where((op) => op == 'SET_HOME'), hasLength(1));
        expect(
          b.calls,
          everyElement(isIn(['STATE', 'GET_JOINT_CONFIG', 'SET_HOME'])),
        );
        expect(
          find.textContaining(lost ? '未能核对六轴回读' : '六轴回读一致'),
          findsOneWidget,
        );
        expect(_active(tester, _button), isFalse);
        await tester.pumpWidget(const SizedBox.shrink());
      },
    );
  }

  test('r22 exact Flash endpoints and wrapped Euler angles', () {
    final b = _Board()..limits[3] = [0, 90];
    final cfg = {...b.config, 'target_limits_deg': b.limits};
    for (final j in [0.0, 90.0]) {
      expect(targetIssue([..._home]..[3] = j, cfg), isNull);
    }
    expect(targetIssue([..._home]..[3] = -.001, cfg), contains('J4'));
    expect(matchesTcp([0, 0, 0, 180, 0, 15], [0, 0, 0, -180, 0, 15]), isTrue);
    expect(matchesTcp([0, 0, 0, 180, 0, 15], [0, 0, 0, -180, 1, 15]), isFalse);
  });

  for (final reason in ['preview', 'reject', 'changed', 'valid']) {
    testWidgets('Cartesian request and no silent substitution ($reason)', (
      tester,
    ) async {
      final b = _Board()
        ..reject = reason == 'reject'
        ..wrongTcp = reason == 'changed';
      await connect(tester, b);
      await tester.tap(find.text(reason == 'preview' ? '检查可达性' : '实际运行'));
      await finishMotion(tester);
      if (reason == 'preview' || reason == 'reject') {
        expect(b.calls, contains('REACHABILITY'));
        expect(find.textContaining('原目标不可达（J4 关节限位）'), findsWidgets);
        await tester.tap(find.textContaining('2.50 mm'));
        await tester.pumpAndSettle();
        expect(find.text('52.500'), findsOneWidget);
        expect(
          b.calls.where((v) => v == 'PLAN'),
          hasLength(reason == 'preview' ? 0 : 1),
        );
      }
      if (reason != 'preview') {
        expect(b.posePlans.single['xyz_mm'], [0, -130, 50]);
      }
      expect(b.calls.contains('ENABLE'), reason == 'valid');
      expect(b.calls.contains('EXECUTE'), reason == 'valid');
      expect(b.calls, isNot(contains('IK')));
      await tester.pumpWidget(const SizedBox.shrink());
    });
  }

  testWidgets(
    'repair partial home with asymmetric limits without driving the arm',
    (tester) async {
      final b = _Board()
        ..valid = [true, true, false, true, true, false]
        ..saved = [-89.675, 67.932, 112.399, 4.758, 63.042, -104.31]
        ..limits = [
          [-180, 180],
          [-75, 75],
          [-90, 90],
          [0, 90],
          [-90, 90],
          [-100, 180],
        ]
        ..q = [-12.68, -59.65, -120.27, -173.85, 85.49, 172.36];
      await connect(tester, b);
      expect(find.textContaining('J3、J6 需重新设置'), findsOneWidget);
      expect(_active(tester, _button), isFalse);
      expect(_active(tester, _import), isFalse);
      await tester.tap(find.text('设置复位姿态'));
      await tester.pumpAndSettle();
      expect(_active(tester, '核对并保存'), isFalse);
      expect(find.text('-92.113 ～ 172.113'), findsOneWidget);
      for (final e in {3: '80', 4: '15', 6: '110'}.entries) {
        await tester.enterText(
          find.byKey(ValueKey('home-angle-${e.key}')),
          e.value,
        );
        await tester.pump();
      }
      expect(_active(tester, '核对并保存'), isTrue);
      await tester.tap(find.text('核对并保存'));
      await tester.pumpAndSettle();
      expect(b.calls, isNot(contains('SET_HOME')));
      await tester.tap(find.text('确认写入'));
      await tester.pumpAndSettle();
      expect(b.saved, [-89.675, 67.932, 80, 15, 63.042, 110]);
      expect(
        b.calls,
        everyElement(isIn(['STATE', 'GET_JOINT_CONFIG', 'SET_HOME'])),
      );
      expect(_active(tester, _button), isTrue);
      await tester.pumpWidget(const SizedBox.shrink());
    },
  );

  testWidgets('editing and cancelling only touches the draft', (tester) async {
    final b = _Board();
    await connect(tester, b);
    await tester.tap(find.text('设置复位姿态'));
    await tester.pumpAndSettle();
    await tester.tap(find.text('填入实测角'));
    await tester.pump();
    await tester.tap(find.text('取消'));
    await tester.pumpAndSettle();
    expect(b.saved, _home);
    expect(b.calls, everyElement(isIn(['STATE', 'GET_JOINT_CONFIG'])));
    await tester.pumpWidget(const SizedBox.shrink());
  });

  testWidgets(
    'home observes rest, checks both route legs, keeps hold on repeat',
    (tester) async {
      final b = _Board()
        ..waitSamples = 5
        ..detour = true;
      await connect(tester, b);
      await tester.tap(find.text(_button));
      await tester.pump();
      expect(b.plans, isEmpty);
      await finishMotion(tester);
      expect(b.plans, hasLength(2));
      expect(b.plans.last, _home);
      expect(
        b.calls,
        containsAllInOrder([
          'EXECUTE',
          'TASK',
          'STATE',
          'GET_JOINT_CONFIG',
          'PLAN',
          'ENABLE',
          'EXECUTE',
        ]),
      );
      await tester.tap(find.text(_button));
      await finishMotion(tester);
      expect(b.plans, hasLength(2));
      expect(find.textContaining('无需重复下发'), findsOneWidget);
      await tester.pumpWidget(const SizedBox.shrink());
    },
  );

  testWidgets('home supersedes an ordinary plan before ENABLE', (tester) async {
    final b = _Board()..pausePlan = Completer<void>();
    await connect(tester, b);
    await tester.tap(find.text('执行 MOVEJ'));
    await tester.pump();
    expect(b.calls.last, 'PLAN');
    await tester.tap(find.text(_button));
    b.pausePlan!.complete();
    await finishMotion(tester);
    expect(b.plans, hasLength(2));
    expect(b.plans.last, _home);
    expect(b.calls.where((v) => v == 'ENABLE'), hasLength(1));
    expect(b.calls.where((v) => v == 'EXECUTE'), hasLength(1));
    await tester.pumpWidget(const SizedBox.shrink());
  });

  for (final action in ['home', 'stop', 'fail']) {
    testWidgets('request home during ordinary task ($action)', (tester) async {
      final b = _Board()..failTask = action == 'fail';
      await connect(tester, b);
      await tester.tap(find.text('执行 MOVEJ'));
      await tester.pump();
      expect(b.calls, contains('EXECUTE'));
      expect(_active(tester, _button), isTrue);
      await tester.tap(find.text(_button));
      await tester.pump();
      expect(find.text('已安排复位'), findsOneWidget);
      if (action == 'stop') await tester.tap(find.text('停止'));
      await finishMotion(tester);
      expect(b.plans, hasLength(action == 'home' ? 2 : 1));
      if (action == 'home') {
        expect(b.plans.last, _home);
        expect(
          b.calls,
          containsAllInOrder(['TASK', 'STATE', 'PLAN', 'ENABLE', 'EXECUTE']),
        );
      }
      if (action == 'fail') {
        expect(find.textContaining('J4 实测 -0.00300°'), findsOneWidget);
      }
      expect(b.calls.contains('STOP'), action == 'stop');
      expect(b.calls, isNot(contains('CLEAR_FAULT')));
      await tester.pumpWidget(const SizedBox.shrink());
    });
  }

  for (final reason in ['changed', 'preview', 'rejected', 'valid']) {
    testWidgets('home preflight and task completion ($reason)', (tester) async {
      final b = _Board()
        ..previewOnly = reason == 'preview'
        ..reject = reason == 'rejected';
      await connect(tester, b);
      expect(_active(tester, _button), isTrue);
      if (reason == 'changed') b.valid = List.filled(6, false);
      await tester.tap(find.text(_button));
      await finishMotion(tester);
      if (reason == 'changed') {
        expect(b.calls, isNot(contains('PLAN')));
      } else {
        expect(b.planned, _home);
      }
      if (reason == 'valid') {
        expect(
          b.calls,
          containsAllInOrder([
            'PLAN',
            'ENABLE',
            'EXECUTE',
            'TASK',
            'HEARTBEAT',
            'TASK',
            'STATE',
          ]),
        );
        expect(find.textContaining('复位 完成，保持中'), findsOneWidget);
      } else {
        expect(b.calls, isNot(contains('ENABLE')));
        expect(b.calls, isNot(contains('EXECUTE')));
      }
      await tester.pumpWidget(const SizedBox.shrink());
    });
  }
}
