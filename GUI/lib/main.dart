import 'dart:async';
import 'dart:io';
import 'dart:math' as math;
import 'dart:typed_data';

import 'package:flutter/foundation.dart' show listEquals;
import 'package:flutter/material.dart';

import 'home_editor.dart';
import 'joint_home.dart';
import 'm6_protocol.dart';
import 'mujoco_renderer.dart';

const _bg = Color(0xff0b1220);
const _panel = Color(0xff111c2d);
const _panel2 = Color(0xff17253a);
const _line = Color(0xff263955);
const _text = Color(0xffe6edf7);
const _muted = Color(0xff8fa3bd);
const _teal = Color(0xff35d0bd);
const _orange = Color(0xffffb86b);

bool holdWindowStable(List<List<double>> samples) {
  if (samples.length != 6) return false;
  for (var i = 0; i < 6; ++i) {
    final values = samples.map((q) => q[i]);
    if (values.reduce(math.max) - values.reduce(math.min) > .1) return false;
  }
  return true;
}

bool matchesTcp(List<double> requested, List<double> solved) {
  if (sixAngles(requested) == null || sixAngles(solved) == null) return false;
  List<double> quaternion(List<double> v) {
    final a = v.skip(3).map((x) => x * math.pi / 360).toList();
    final cr = math.cos(a[0]), sr = math.sin(a[0]);
    final cp = math.cos(a[1]), sp = math.sin(a[1]);
    final cy = math.cos(a[2]), sy = math.sin(a[2]);
    return [
      cr * cp * cy + sr * sp * sy,
      sr * cp * cy - cr * sp * sy,
      cr * sp * cy + sr * cp * sy,
      cr * cp * sy - sr * sp * cy,
    ];
  }

  final a = quaternion(requested), b = quaternion(solved);
  double d2 = 0, dot = 0;
  for (var i = 0; i < 3; i++) {
    final d = requested[i] - solved[i];
    d2 += d * d;
  }
  for (var i = 0; i < 4; i++) {
    dot += a[i] * b[i];
  }
  return d2 <= .05 * .05 && dot.abs() >= math.cos(.05 * math.pi / 360);
}

void main() => runApp(const M6App());

class M6App extends StatelessWidget {
  const M6App({super.key});

  @override
  Widget build(BuildContext context) {
    return MaterialApp(
      debugShowCheckedModeBanner: false,
      title: 'MicroPivot M6',
      theme: ThemeData(
        brightness: Brightness.dark,
        scaffoldBackgroundColor: _bg,
        colorScheme: ColorScheme.fromSeed(
          seedColor: _teal,
          brightness: Brightness.dark,
        ),
        useMaterial3: true,
        fontFamily: 'Noto Sans CJK SC',
        inputDecorationTheme: InputDecorationTheme(
          isDense: true,
          filled: true,
          fillColor: const Color(0xff0d1728),
          border: OutlineInputBorder(
            borderRadius: BorderRadius.circular(8),
            borderSide: const BorderSide(color: _line),
          ),
          enabledBorder: OutlineInputBorder(
            borderRadius: BorderRadius.circular(8),
            borderSide: const BorderSide(color: _line),
          ),
          focusedBorder: OutlineInputBorder(
            borderRadius: BorderRadius.circular(8),
            borderSide: const BorderSide(color: _teal),
          ),
          contentPadding: const EdgeInsets.symmetric(
            horizontal: 10,
            vertical: 10,
          ),
        ),
      ),
      home: const M6HomePage(),
    );
  }
}

enum _Motion { normal, home }

class _Preempted implements Exception {}

class M6HomePage extends StatefulWidget {
  const M6HomePage({
    super.key,
    this.client,
    this.projectRoot,
    this.homePlanner,
  });
  final HomePlanner? homePlanner;
  final M6ProtocolClient? client;
  final String? projectRoot;

  @override
  State<M6HomePage> createState() => _M6HomePageState();
}

class _M6HomePageState extends State<M6HomePage> {
  final _client = M6ProtocolClient(
    M6ProtocolClient.availablePorts().isNotEmpty
        ? M6ProtocolClient.availablePorts().first
        : '/dev/ttyACM0',
  );
  M6ProtocolClient get _device => widget.client ?? _client;
  String? get _root => widget.projectRoot ?? MuJoCoRenderer.projectRoot();
  HomeBackup? _backup;
  Timer? _pollTimer;
  Completer<void>? _refreshDone;
  bool _refreshInFlight = false;
  bool _busy = false;
  _Motion? _motion;
  List<double>? _queuedHome;
  bool _stopRequested = false;
  Object? _simulationRequest;
  String _message = '未连接。请选择主控的原生 USB 控制端口。';
  String _state = 'DISCONNECTED';
  String? _readFailure;
  Map<String, dynamic> _telemetry = <String, dynamic>{};
  Map<String, dynamic> _config = <String, dynamic>{};
  String? _configNotice;
  String? _reachNotice;
  List<Map<String, dynamic>> _alternatives = [];
  void _clearReach() {
    _reachNotice = null;
    _alternatives = [];
  }

  List<TextEditingController> _target = [];
  List<TextEditingController> _delta = [];
  List<TextEditingController> _min = [];
  List<TextEditingController> _max = [];
  List<TextEditingController> _pose = [];
  final _pathController = TextEditingController();
  List<String> _ports = [];
  String? _selectedPort;
  bool _targetsInitialized = false;
  bool _poseInitialized = false;
  final _duration = TextEditingController(text: '8000');
  MuJoCoRenderer? _mujoco;
  Timer? _mujocoDebounce;
  Uint8List? _mujocoImage;
  String? _mujocoNotice;
  bool _mujocoBusy = false;
  List<double>? _mujocoPendingAngles;
  List<List<double>>? _mujocoPendingPath;
  bool _showPath = true;
  Timer? _simulationTimer;
  List<double>? _simulationAngles;
  List<double>? _simulationGoal;
  DateTime? _simulationStarted;
  int _simulationDurationMs = 0;

  @override
  void initState() {
    super.initState();
    _ports = M6ProtocolClient.availablePorts();
    _selectedPort = _ports.isNotEmpty ? _ports.first : '/dev/ttyACM0';
    _pathController.text = _selectedPort!;
    _target = List.generate(6, (_) => TextEditingController(text: '0.000'));
    _delta = List.generate(6, (_) => TextEditingController(text: '1.000'));
    _min = List.generate(6, (_) => TextEditingController());
    _max = List.generate(6, (_) => TextEditingController());
    _pose = List.generate(6, (_) => TextEditingController(text: '0.000'));
    if (!Platform.environment.containsKey('FLUTTER_TEST')) {
      WidgetsBinding.instance.addPostFrameCallback((_) => _startMuJoCo());
    }
  }

  @override
  void dispose() {
    _pollTimer?.cancel();
    _simulationTimer?.cancel();
    _mujocoDebounce?.cancel();
    (widget.client ?? _client).close();
    _mujoco?.close();
    for (final c in [
      ..._target,
      ..._delta,
      ..._min,
      ..._max,
      ..._pose,
      _duration,
      _pathController,
    ]) {
      c.dispose();
    }
    super.dispose();
  }

  Future<void> _run(Future<void> Function() operation) async {
    if (_busy) return;
    setState(() => _busy = true);
    try {
      // control-v1 allows only one outstanding request on this connection.
      if (_refreshDone != null) await _refreshDone!.future;
      if (!mounted) return;
      await operation();
    } catch (error) {
      if (mounted) setState(() => _message = '$error');
    } finally {
      if (mounted) setState(() => _busy = false);
    }
  }

  // Keep all requests on the same serial queue. Only a normal motion may
  // hand over to home, and only before EXECUTE or after a confirmed DONE.
  void _checkpoint() {
    if (!mounted || _stopRequested || _queuedHome != null) throw _Preempted();
  }

  Future<void> _runMotion(
    Future<void> Function() operation, {
    bool home = false,
  }) => _run(() async {
    setState(() => _motion = home ? _Motion.home : _Motion.normal);
    try {
      try {
        await operation();
      } on _Preempted {
        // An unissued plan can be discarded without touching the drives.
      }
      final next = _queuedHome;
      if (mounted && !_stopRequested && next != null) {
        setState(() {
          _queuedHome = null;
          _motion = _Motion.home;
        });
        await _returnHome(next);
      }
    } on _Preempted {
      // A manual stop also cancels any remaining home legs.
    } finally {
      _queuedHome = null;
      _motion = null;
      if (_stopRequested && mounted) {
        _stopRequested = false;
        await _device.request('STOP');
        await _refresh(force: true, silent: true);
        if (mounted) setState(() => _message = '已请求停止，已取消待执行的复位。');
      }
    }
  });

  Future<void> _connect() async {
    await _run(() async {
      _pollTimer?.cancel();
      _clearReach();
      _targetsInitialized = _poseInitialized = false;
      _config = {};
      _telemetry = {};
      _readFailure = null;
      _backup = null;
      await _device.close();
      final path = _selectedPort ?? '/dev/ttyACM0';
      _device.selectPath(path);
      await _device.connect();
      await _refresh(force: true);
      _pollTimer?.cancel();
      _pollTimer = Timer.periodic(const Duration(milliseconds: 700), (_) {
        if (!_refreshInFlight) _refresh(silent: true);
      });
      if (mounted && _state != 'FAULT') {
        setState(() => _message = '已连接 ${_device.actualPath}，正在轮询主控状态。');
      }
    });
  }

  Future<void> _startMuJoCo() async {
    try {
      final renderer = await MuJoCoRenderer.start();
      if (!mounted) {
        await renderer.close();
        return;
      }
      _mujoco = renderer;
      _scheduleMuJoCoRender();
    } catch (error) {
      if (mounted) setState(() => _mujocoNotice = '$error');
    }
  }

  List<List<double>>? _pathAngles(
    List<double> current, [
    List<double>? targetOverride,
  ]) {
    if (!_showPath ||
        current.length != 6 ||
        (targetOverride == null && _startIssue != null)) {
      return null;
    }
    final target = targetOverride ?? _previewAngles(_telemetry['target_deg']);
    if (target.length != 6 ||
        !current.every((angle) => angle.isFinite) ||
        !target.every((angle) => angle.isFinite)) {
      return null;
    }
    return List<List<double>>.generate(31, (index) {
      final ratio = index / 30.0;
      return List<double>.generate(
        6,
        (axis) => current[axis] + (target[axis] - current[axis]) * ratio,
      );
    });
  }

  void _scheduleMuJoCoRender([
    List<double>? angles,
    List<double>? targetOverride,
  ]) {
    final pose = angles ?? _previewAngles(_telemetry['q_deg']);
    _mujocoPendingAngles = pose;
    _mujocoPendingPath = _pathAngles(pose, targetOverride);
    if (_mujocoBusy || _mujocoDebounce?.isActive == true) return;
    _mujocoDebounce = Timer(
      Duration(milliseconds: _simulationTimer == null ? 90 : 12),
      _drainMuJoCoRender,
    );
  }

  Future<void> _drainMuJoCoRender() async {
    if (_mujocoBusy || _mujoco == null) return;
    final angles = _mujocoPendingAngles;
    final path = _mujocoPendingPath;
    _mujocoPendingAngles = null;
    _mujocoPendingPath = null;
    if (angles == null) return;
    _mujocoBusy = true;
    try {
      final image = await _mujoco!.render(angles, path: path);
      if (mounted) {
        setState(() {
          _mujocoImage = image;
          _mujocoNotice = null;
        });
      }
    } catch (error) {
      if (mounted) setState(() => _mujocoNotice = '$error');
    } finally {
      _mujocoBusy = false;
      if (mounted && _mujocoPendingAngles != null) {
        _mujocoDebounce?.cancel();
        _mujocoDebounce = Timer(
          const Duration(milliseconds: 20),
          _drainMuJoCoRender,
        );
      }
    }
  }

  Future<void> _handleConnectionLoss(Object error) async {
    _pollTimer?.cancel();
    if (mounted) {
      setState(() {
        _state = 'DISCONNECTED';
        _readFailure = null;
        _telemetry = <String, dynamic>{'fault': '$error'};
        _config = {};
        _backup = null;
        _configNotice = '主控 USB 连接已断开：$error';
        _message = '主控连接已断开，请重新点击连接。';
      });
    }
  }

  Future<void> _disconnect() async {
    _pollTimer?.cancel();
    await _device.close();
    if (mounted) {
      setState(() {
        _state = 'DISCONNECTED';
        _readFailure = null;
        _telemetry = <String, dynamic>{};
        _config = <String, dynamic>{};
        _backup = null;
        _targetsInitialized = false;
        _poseInitialized = false;
        _configNotice = null;
        _clearReach();
        _message = '已断开连接。';
      });
    }
    _scheduleMuJoCoRender();
  }

  String _stateFailure(M6ProtocolError error) {
    final detail = error.detail;
    final reason = detail is Map ? detail['reason'] : null;
    final axis = detail is Map ? detail['axis'] : null;
    final where = axis is int && axis >= 1 && axis <= 6 ? '（轮询至 J$axis）' : '';
    final cause = switch (reason) {
      'can_bus_off' => 'CAN 总线关闭',
      'can_tx_error' => 'CAN 发送失败',
      'can_tx_timeout' => 'CAN 发送超时',
      'can_rx_timeout' => 'CAN 回包超时',
      'drive' => '驱动器报警',
      'temperature' => '驱动器或电机温度过高',
      'enabled' => '检测到驱动器仍使能',
      'moving' => '关节未停稳',
      null => '主控未取得完整六轴反馈',
      _ => '六轴反馈不可用（$reason）',
    };
    final hint = reason == null || reason.toString().startsWith('can')
        ? '请检查电机供电和 CAN 连接。'
        : '';
    return 'USB 已连接，$cause$where。$hint';
  }

  Future<void> _refresh({bool silent = false, bool force = false}) async {
    if (!_device.isOpen || (_busy && !force) || _refreshInFlight) return;
    _refreshInFlight = true;
    _refreshDone = Completer<void>();
    try {
      // The Flash configuration is readable independently of a failed CAN scan.
      // Never substitute a previously measured pose for a rejected STATE.
      Map<String, dynamic> state;
      String? failure;
      try {
        state = await _device.request('STATE');
      } on M6ProtocolError catch (error) {
        if (error.code != 'feedback') rethrow;
        failure = _stateFailure(error);
        state = {'mode': 'FAULT', 'fault': 'feedback'};
      }
      Map<String, dynamic> config = {};
      String? configNotice = _configNotice;
      if (_device.supports('GET_JOINT_CONFIG')) {
        try {
          config = await _device.request('GET_JOINT_CONFIG');
          configNotice = null;
        } on M6ProtocolError catch (error) {
          // Keep state telemetry usable when an older firmware has no Flash
          // configuration endpoint or rejects it while the drives are faulted.
          configNotice = '关节 Flash 配置不可用：$error';
        }
      } else {
        configNotice =
            '当前固件 ${_device.profile['desk_rev'] ?? '未知'} 未声明关节 Flash 配置接口';
      }
      if (!mounted || !_device.isOpen) return;
      if (!silent || _backup == null) {
        _backup = HomeBackup.read(_root);
      }
      setState(() {
        final recovered =
            (_readFailure != null || _telemetry['fault'] == 'watchdog') &&
            failure == null;
        _readFailure = failure;
        _telemetry = state;
        _config = config;
        _configNotice = configNotice;
        _state = '${state['mode'] ?? state['state'] ?? 'UNKNOWN'}';
        final q = sixAngles(state['q_deg']);
        if (!_targetsInitialized && q != null) {
          _setTargetFields(q);
          _targetsInitialized = true;
        }
        final tcp = _numbers(state['tcp']);
        if (tcp.length == 6 && tcp.every((value) => value.isFinite)) {
          for (var i = 0; i < 6; i++) {
            if (!_poseInitialized) _pose[i].text = tcp[i].toStringAsFixed(3);
          }
          _poseInitialized = true;
        }
        final limits = config['limits_deg'];
        if (limits is List &&
            limits.length == 6 &&
            (!silent || _min.first.text.isEmpty)) {
          for (var i = 0; i < 6; i++) {
            final pair = limits[i];
            if (pair is List && pair.length == 2) {
              _min[i].text = _number(pair[0]).toStringAsFixed(2);
              _max[i].text = _number(pair[1]).toStringAsFixed(2);
            }
          }
        }
        if (failure != null) {
          _clearReach();
          _message = '等待六轴反馈，正在轮询。';
        } else if (_telemetry['fault'] == 'watchdog') {
          _message = '主控已连接，电机通信超时参数尚未匹配。';
        } else if (recovered) {
          _message = '已恢复读取六轴状态。';
        } else if (!silent) {
          _message = '状态已更新。';
        }
      });
      // STATE carries the measured six-axis pose.  Schedule the MuJoCo
      // render only after the telemetry has been committed so the image and
      // the displayed angle row use the same feedback sample.
      if (_simulationTimer != null || failure != null) return;
      final measured = _numbers(state['q_deg']);
      _scheduleMuJoCoRender(
        measured.length == 6 && measured.every((angle) => angle.isFinite)
            ? measured
            : null,
      );
    } catch (error) {
      if (!_device.isOpen) {
        await _handleConnectionLoss(error);
        return;
      }
      if (mounted) {
        setState(() {
          _state = 'FAULT';
          _readFailure = '$error';
          _telemetry = <String, dynamic>{'fault': '$error'};
          _config = {};
          _configNotice = _device.isOpen
              ? '无法读取实机状态，执行与配置按钮已保守停用：$error'
              : '主控 USB 连接已断开：$error';
          _message = '$error';
          _clearReach();
        });
      }
    } finally {
      _refreshInFlight = false;
      _refreshDone?.complete();
      _refreshDone = null;
    }
  }

  List<double> _numbers(dynamic values) =>
      values is List ? values.map(_number).toList() : <double>[];
  double _number(dynamic value) => value is num ? value.toDouble() : double.nan;

  List<double> _previewAngles(dynamic value) {
    final feedback = _numbers(value);
    if (feedback.length == 6 && feedback.every((angle) => angle.isFinite)) {
      return feedback;
    }
    final typed = _target
        .map((controller) => double.tryParse(controller.text.trim()) ?? 0.0)
        .toList();
    return typed.length == 6 ? typed : List<double>.filled(6, 0.0);
  }

  List<double> _typedPose() => _pose
      .map(
        (controller) => double.tryParse(controller.text.trim()) ?? double.nan,
      )
      .toList();

  void _setPoseFields(List<double> values) {
    if (values.length != 6) return;
    _clearReach();
    _poseInitialized = true;
    for (var i = 0; i < 6; i++) {
      _pose[i].text = values[i].toStringAsFixed(3);
    }
  }

  List<double> _poseFromTelemetry() {
    final tcp = _telemetry['tcp'];
    if (tcp is List && tcp.length == 6) {
      final values = tcp.map(_number).toList();
      if (values.every((value) => value.isFinite)) return values;
    }
    return List<double>.filled(6, double.nan);
  }

  void _stopSimulation() {
    _simulationRequest = null;
    _simulationTimer?.cancel();
    _simulationTimer = null;
    _simulationAngles = null;
    _simulationGoal = null;
    _simulationStarted = null;
    _scheduleMuJoCoRender();
    if (mounted) setState(() => _message = '模拟运行已停止。');
  }

  Future<void> _startSimulation() async {
    final pose = _typedPose();
    final start = _previewAngles(_telemetry['q_deg']);
    final duration = int.tryParse(_duration.text.trim());
    if (pose.length != 6 || pose.any((value) => !value.isFinite)) {
      setState(() => _message = '模拟运行需要六个有效坐标参数。');
      return;
    }
    if (duration == null || duration < 100 || duration > 120000) {
      setState(() => _message = '模拟时长须在 100–120000 ms 内。');
      return;
    }
    final renderer = _mujoco;
    if (renderer == null) {
      setState(() => _message = 'MuJoCo 尚未启动。');
      return;
    }
    List<double> goal;
    final request = _simulationRequest = Object();
    try {
      final solutions = await renderer.solveIk(start, pose);
      if (!mounted || _simulationRequest != request || _busy) return;
      if (solutions.isEmpty) {
        setState(() => _message = '当前坐标没有可用逆解。');
        return;
      }
      final valid = solutions.where(
        (q) => _config.isEmpty || targetIssue(q, _config) == null,
      );
      if (valid.isEmpty) {
        setState(() => _message = '模拟逆解均超出当前主控的可用目标范围。');
        return;
      }
      goal = valid.first;
    } catch (error) {
      if (!mounted || _simulationRequest != request || _busy) return;
      setState(() => _message = '模拟 IK 失败：$error');
      return;
    }
    _setTargetFields(goal);
    _simulationTimer?.cancel();
    _simulationAngles = List<double>.from(start);
    _simulationGoal = goal;
    _simulationStarted = DateTime.now();
    _simulationDurationMs = duration;
    _scheduleMuJoCoRender(start, goal);
    setState(() => _message = '模拟运行中，未下发实机。');
    _simulationTimer = Timer.periodic(const Duration(milliseconds: 33), (_) {
      final began = _simulationStarted;
      final from = _simulationAngles;
      final target = _simulationGoal;
      if (began == null || from == null || target == null) return;
      final elapsed = DateTime.now().difference(began).inMilliseconds;
      final ratio = (elapsed / _simulationDurationMs).clamp(0.0, 1.0);
      final smooth = ratio * ratio * (3.0 - 2.0 * ratio);
      final pose = List<double>.generate(
        6,
        (axis) => from[axis] + (target[axis] - from[axis]) * smooth,
      );
      _scheduleMuJoCoRender(pose, target);
      if (ratio >= 1.0) {
        _simulationTimer?.cancel();
        _simulationTimer = null;
        _simulationAngles = pose;
        if (mounted) setState(() => _message = '模拟运行完成，实机未改变。');
      }
    });
  }

  List<double> _checkedPose() {
    final pose = _typedPose();
    if (sixAngles(pose) == null ||
        pose.take(3).any((v) => v.abs() > 1000) ||
        pose.skip(3).any((v) => v.abs() > 180)) {
      throw M6ProtocolError('请检查 XYZ（±1000 mm）和 RPY（±180°）。');
    }
    return pose;
  }

  Map<String, dynamic> _poseArgs(List<double> pose) => {
    'xyz_mm': pose.sublist(0, 3),
    'rpy_deg': pose.sublist(3),
    'tool_rev': _device.profile['tool_rev'],
    'zone_rev': _device.profile['zone_rev'],
  };

  Future<void> _queryReach(List<double> pose) async {
    final report = await _device.request('REACHABILITY', {
      ..._poseArgs(pose),
      'policy': 'BEST_EFFORT',
      'position_tolerance_mm': 20,
      'orientation_tolerance_deg': 15,
      'max_candidates': 3,
    });
    if (!mounted) return;
    _checkpoint();
    if (!sameAngles(_typedPose(), pose, tolerance: 0) ||
        report['tool_rev'] != _device.profile['tool_rev'] ||
        report['zone_rev'] != _device.profile['zone_rev']) {
      throw M6ProtocolError('坐标或配置已变，请重新检查。');
    }
    final reachable = report['reachable'] == true;
    final candidates = report['candidates'];
    final axis = report['axis'];
    final cause = switch (report['reason']) {
      'joint_limit' => axis is num && axis > 0 ? 'J$axis 关节限位' : '关节限位',
      'collision' => '路径与工位或禁入区冲突',
      'ik_failed' => '未找到逆解',
      _ => report['reason']?.toString() ?? '无法确认',
    };
    setState(() {
      _alternatives = [
        if (!reachable && candidates is List)
          for (final row in candidates.whereType<Map<String, dynamic>>())
            if (_candidatePose(row) != null &&
                row['position_error_mm'] is num &&
                row['orientation_error_deg'] is num)
              row,
      ];
      _reachNotice = reachable
          ? (report['execution_supported'] == true ? '原目标可规划。' : '原目标仅支持预览。')
          : '原目标不可达（$cause）。'
                '${_alternatives.isEmpty ? "本轮未找到附近点。" : "点选候选只填入坐标。"}'
                '${report['truncated'] == true ? "搜索未完成。" : ""}';
      _message = '$_reachNotice 未发出运动指令。';
    });
  }

  List<double>? _candidatePose(Map<String, dynamic> row) {
    final xyz = row['xyz_mm'], rpy = row['rpy_deg'];
    if (xyz is! List || rpy is! List || xyz.length != 3 || rpy.length != 3) {
      return null;
    }
    return sixAngles([...xyz, ...rpy]);
  }

  Future<void> _movePose() async {
    await _runMotion(() async {
      final pose = _checkedPose();
      final ms = int.tryParse(_duration.text.trim());
      if (ms == null || ms < 1000 || ms > 120000) {
        throw M6ProtocolError('实际运行时长须在 1000–120000 ms 内。');
      }
      setState(_clearReach);
      await _refresh(force: true, silent: true);
      _checkpoint();
      if (!_hasJointFeedback || _config.isEmpty || _startIssue != null) {
        throw M6ProtocolError(_startIssue ?? '请检查主控反馈和限位。');
      }
      Map<String, dynamic> plan;
      try {
        // MOVEP compares up to eight branches using the actual start, Flash
        // limits and workcell. A naked IK response has no path guarantee.
        plan = await _device.request('PLAN', {
          'kind': 'MOVEP',
          ..._poseArgs(pose),
          'duration_s': ms / 1000.0,
        });
      } on M6ProtocolError catch (error) {
        _checkpoint();
        if (_supports('REACHABILITY') &&
            const {
              'joint_limit',
              'ik_failed',
              'collision',
            }.contains(error.code)) {
          await _queryReach(pose);
          return;
        }
        rethrow;
      }
      _checkpoint();
      final goal = sixAngles(plan['end_deg']);
      final tcp = sixAngles(plan['end_tcp']);
      final actual = plan['duration_s'];
      if (goal == null ||
          tcp == null ||
          !matchesTcp(pose, tcp) ||
          plan['preview_only'] != false ||
          actual is! num ||
          !actual.isFinite ||
          ((actual * 1000) - ((ms + 19) ~/ 20) * 20).abs() > .1 ||
          plan['tool_rev'] != _device.profile['tool_rev'] ||
          plan['zone_rev'] != _device.profile['zone_rev'] ||
          !sameAngles(
            sixAngles(plan['start_deg']),
            _numbers(_telemetry['q_deg']),
            tolerance: .1,
          )) {
        throw M6ProtocolError('坐标计划仅供预览，或位姿、时长、起点和配置未通过复查。未使能。');
      }
      final issue = targetIssue(goal, _config, label: '目标角');
      if (issue != null) throw M6ProtocolError(issue);
      _setTargetFields(goal);
      _scheduleMuJoCoRender(null, goal);
      await _executePlan(plan, (actual * 1000).round(), label: 'MOVEP');
    });
  }

  void _setTargetFields(List<double> values) {
    if (values.length != 6) return;
    for (var i = 0; i < 6; i++) {
      _target[i].text = values[i].toStringAsFixed(3);
    }
  }

  bool get _hasJointFeedback => sixAngles(_telemetry['q_deg']) != null;
  List<double>? get _flashHome =>
      _configNotice == null ? flashHome(_config) : null;
  String? get _startIssue {
    if (!_hasJointFeedback) return null;
    final q = _numbers(_telemetry['q_deg']);
    final limits = _config['limits_deg'];
    if (limits is! List || limits.length != 6) return '无法读取主控关节限位';
    for (var i = 0; i < 6; i++) {
      if (degreeRange(limits[i]) == null) return 'J${i + 1} 主控限位无效';
      if (q[i].abs() > 180) return 'J${i + 1} 反馈超出绝对角度范围';
    }
    // A resting start may be outside a newly narrowed software interval.
    // The controller validates the inward motion against its Flash home.
    final outside = outsideAxes(q, _config);
    if (_telemetry['enabled'] == true && outside.isNotEmpty) {
      return '${outside.join("、")} 保持角超出已设置的关节限位';
    }
    return null;
  }

  bool get _canSave =>
      _device.isOpen &&
      !_busy &&
      _simulationTimer == null &&
      _supports('SET_HOME') &&
      _hasJointFeedback &&
      _configNotice == null &&
      _telemetry['enabled'] == false &&
      _telemetry['task_id'] == null &&
      _state != 'FAULT' &&
      _config['persistent'] == true;

  String get _flashSummary {
    if (_configNotice != null || _config.isEmpty) return 'MCU 复位角未读取';
    final valid = _config['home_valid'];
    final home = _flashHome;
    if (home != null) {
      return 'MCU 复位角  ${home.map((q) => q.toStringAsFixed(2)).join('  ')} °';
    }
    if (valid is! List || valid.length != 6) return 'MCU 复位标记缺失';
    if (valid.every((v) => v == true)) return 'MCU 复位角数据无效';
    final missing = invalidHomeAxes(_config);
    return 'MCU 复位角 ${6 - missing.length}/6 轴有效，${missing.join("、")} 需重新设置。';
  }

  bool get _canRunMotion =>
      _device.isOpen &&
      !_busy &&
      _simulationTimer == null &&
      (_state == 'LOCKED' || _state == 'READY') &&
      _telemetry['task_id'] == null &&
      _hasJointFeedback &&
      _startIssue == null;
  bool _supports(String operation) => _device.supports(operation);

  void _requireOperation(String operation) {
    final ops = _device.profile['ops'];
    if (ops is! List || !ops.contains(operation)) {
      throw M6ProtocolError(
        '当前固件未提供 $operation。请先刷入支持关节配置的固件（当前 desk_rev=${_device.profile['desk_rev'] ?? '未知'}）。',
      );
    }
  }

  String? get _targetIssue {
    final q = _flashHome;
    return q == null ? null : targetIssue(q, _config);
  }

  bool _matchesDevice(HomeBackup backup) =>
      backup.matches(_device.actualPath, _device.profile['station']);

  Future<void> _editHome() async {
    if (!_canSave) return;
    final initial = _config;
    final measured = sixAngles(_telemetry['q_deg'])!;
    final backup = _backup;
    final edited = await showDialog<List<double>>(
      context: context,
      builder: (_) => HomeEditor(
        config: initial,
        measured: measured,
        renderer: _mujoco,
        typed: sixAngles(
          _target.map((c) => double.tryParse(c.text.trim())).toList(),
        ),
        backup: backup != null && _matchesDevice(backup) ? backup : null,
      ),
    );
    if (!mounted || edited == null) return;
    if (!_canSave || !_sameConfig(initial)) {
      setState(() => _message = '连接、姿态记录或限位有变化，请重新设置复位姿态。');
      return;
    }
    await _saveHome(edited: edited);
  }

  bool _sameConfig(Map<String, dynamic> previous) {
    final flags = previous['home_valid'];
    final nextFlags = _config['home_valid'];
    final q = sixAngles(previous['home_deg']);
    return flags is List &&
        nextFlags is List &&
        listEquals(flags, nextFlags) &&
        q != null &&
        sameAngles(sixAngles(_config['home_deg']), q, tolerance: 0) &&
        listEquals(
          _flattenLimits(previous['limits_deg']),
          _flattenLimits(_config['limits_deg']),
        );
  }

  Future<void> _saveHome({HomeBackup? backup, List<double>? edited}) async {
    if (!_canSave) return;
    final q = edited ?? backup?.angles ?? sixAngles(_telemetry['q_deg']);
    if (q == null) return;
    final source = edited != null
        ? '编辑后的复位姿态'
        : backup == null
        ? '当前实测姿态'
        : '电脑记录 home.json';
    final previous = _config;
    final problem = targetIssue(q, _config);
    if (problem != null) {
      setState(() => _message = problem);
      return;
    }
    final confirmed = await showDialog<bool>(
      context: context,
      builder: (ctx) => AlertDialog(
        title: const Text('保存复位角到 MCU Flash'),
        content: Text(
          '来源  $source\nJ1–J6 (°)\n${angleText(q)}\n\n只保存配置，机械臂不会运动。',
        ),
        actions: [
          TextButton(
            onPressed: () => Navigator.pop(ctx, false),
            child: const Text('取消'),
          ),
          FilledButton(
            onPressed: () => Navigator.pop(ctx, true),
            child: const Text('确认写入'),
          ),
        ],
      ),
    );
    if (!mounted || confirmed != true || !_canSave) return;
    await _run(() async {
      await _refresh(force: true, silent: true);
      if (!mounted ||
          _configNotice != null ||
          _state == 'FAULT' ||
          _telemetry['enabled'] != false ||
          _telemetry['task_id'] != null ||
          _config['persistent'] != true ||
          !_hasJointFeedback) {
        throw M6ProtocolError('复位角未写入，请检查连接及失能状态。');
      }
      if (!_sameConfig(previous)) {
        throw M6ProtocolError('已有复位记录发生变化，请重新核对。');
      }
      if (backup != null) {
        final file = HomeBackup.read(_root);
        if (file == null ||
            !_matchesDevice(file) ||
            !sameAngles(file.angles, q, tolerance: 0)) {
          throw M6ProtocolError('本机复位记录、设备或工位已变更，未写入。');
        }
      } else if (edited == null &&
          !sameAngles(sixAngles(_telemetry['q_deg']), q, tolerance: .1)) {
        throw M6ProtocolError('当前姿态已改变，请重新采集复位角。');
      }
      final issue = targetIssue(q, _config);
      if (issue != null) throw M6ProtocolError(issue);
      if (sameAngles(_flashHome, q)) {
        if (mounted) setState(() => _message = '复位角与 MCU 中的记录一致，无需重复写入。');
        return;
      }
      final result = await _device.request('SET_HOME', {'q_deg': q});
      await _refresh(force: true, silent: true);
      if (!sameAngles(flashHome(result), q) ||
          !sameAngles(_flashHome, q) ||
          _config['persistent'] != true) {
        throw M6ProtocolError('复位角写入后未能核对六轴回读，请刷新检查。');
      }
      if (mounted) {
        setState(() => _message = '已将 $source 保存到 MCU Flash，六轴回读一致。');
      }
    });
  }

  Future<void> _saveLimit(int axis) async {
    await _run(() async {
      _requireOperation('SET_JOINT_LIMIT');
      final minimum = double.parse(_min[axis].text);
      final maximum = double.parse(_max[axis].text);
      if (!(minimum < maximum)) {
        throw M6ProtocolError('J${axis + 1} 最小限位必须小于最大限位');
      }
      await _device.request('SET_JOINT_LIMIT', {
        'axis': axis + 1,
        'min_deg': minimum,
        'max_deg': maximum,
      });
      await _refresh(force: true);
      if (!mounted) return;
      final missing = invalidHomeAxes(_config);
      final warning =
          _configNotice ??
          (missing.isEmpty
              ? _targetIssue
              : '${missing.join("、")} 复位角无效，请在「设置复位姿态」中更新。');
      setState(
        () => _message = 'J${axis + 1} 限位已写入 MCU Flash。${warning ?? ""}',
      );
    });
  }

  Future<void> _moveTarget() async {
    await _runMotion(() async {
      final target = _target.map((c) => double.parse(c.text)).toList();
      await _planAndMove(target);
    });
  }

  Future<void> _planAndMove(
    List<double> target, {
    String label = 'MOVEJ',
    int? durationMs,
  }) async {
    _checkpoint();
    if (sixAngles(target) == null) throw M6ProtocolError('需要六个有效关节角。');
    final ms = durationMs ?? int.tryParse(_duration.text.trim());
    if (ms == null || ms < 1000 || ms > 120000) {
      throw M6ProtocolError('实际运行时长须在 1000–120000 ms 内。');
    }
    final issue = _startIssue ?? targetIssue(target, _config, label: '目标角');
    if (issue != null) throw M6ProtocolError(issue);
    _scheduleMuJoCoRender(null, target);
    final plan = await _device.request('PLAN', {
      'kind': 'MOVEJ',
      'q_deg': target,
      'duration_s': ms / 1000.0,
      'tool_rev': _device.profile['tool_rev'],
      'zone_rev': _device.profile['zone_rev'],
    });
    _checkpoint();
    if (plan['preview_only'] != false ||
        plan['tool_rev'] != _device.profile['tool_rev'] ||
        plan['zone_rev'] != _device.profile['zone_rev'] ||
        !sameAngles(sixAngles(plan['end_deg']), target) ||
        !sameAngles(
          sixAngles(plan['start_deg']),
          _numbers(_telemetry['q_deg']),
          tolerance: .1,
        )) {
      throw M6ProtocolError('主控计划仅供预览，或起点、目标及配置已变化。未使能。');
    }
    if (!mounted) return;
    await _executePlan(plan, ms, label: label);
  }

  Future<void> _jog(int axis) async {
    await _runMotion(() async {
      final q = _numbers(_telemetry['q_deg']);
      if (q.length != 6) throw M6ProtocolError('没有有效的当前角度');
      q[axis] += double.parse(_delta[axis].text);
      await _planAndMove(q, label: 'J${axis + 1} 点动');
    });
  }

  Future<void> _executePlan(
    Map<String, dynamic> plan,
    int durationMs, {
    String label = 'MOVEJ',
  }) async {
    final planId = plan['plan_id'];
    if (planId is! String) throw M6ProtocolError('PLAN 回包缺少 plan_id');
    _checkpoint();
    final ready = await _device.request('ENABLE');
    _checkpoint();
    if (!mounted || ready['mode'] != 'READY' || ready['locked'] != false) {
      throw M6ProtocolError('主控未就绪，未发送 EXECUTE。');
    }
    final state = await _device.request('STATE');
    _checkpoint();
    if (state['mode'] != 'READY' ||
        state['locked'] != false ||
        state['task_id'] != null ||
        state['fault'] != null ||
        state['enabled'] != _telemetry['enabled'] ||
        !sameAngles(
          sixAngles(state['q_deg']),
          sixAngles(plan['start_deg'])!,
          tolerance: .1,
        )) {
      throw M6ProtocolError('主控就绪状态或起点已变化，未发送 EXECUTE。');
    }
    final accepted = await _device.request('EXECUTE', {'plan_id': planId});
    final taskId = accepted['task_id'];
    if (taskId is! String) throw M6ProtocolError('EXECUTE 回包缺少 task_id');
    if (mounted) setState(() => _message = '$label 已受理，任务 $taskId。');
    final deadline = DateTime.now().add(
      Duration(milliseconds: durationMs + 30000),
    );
    while (DateTime.now().isBefore(deadline)) {
      await Future<void>.delayed(const Duration(milliseconds: 180));
      if (_stopRequested) throw _Preempted();
      var task = await _device.request('TASK', {'task_id': taskId});
      if (_stopRequested) throw _Preempted();
      if (task['task_id'] != taskId) throw M6ProtocolError('主控任务号不符。');
      if (task['status'] == 'ACCEPTED' || task['status'] == 'RUNNING') {
        try {
          await _device.request('HEARTBEAT');
        } on M6ProtocolError catch (error) {
          // A terminal transition can clear the lease between TASK and HEARTBEAT.
          if (error.code != 'locked') rethrow;
          task = await _device.request('TASK', {'task_id': taskId});
          if (!const ['DONE', 'FAILED', 'CANCELLED'].contains(task['status'])) {
            rethrow;
          }
        }
      }
      if (task['task_id'] != taskId) throw M6ProtocolError('主控任务号不符。');
      final status = task['status']?.toString() ?? 'UNKNOWN';
      if (mounted && _queuedHome == null && !_stopRequested) {
        setState(() => _message = '$label：$status');
      }
      if (status == 'DONE') {
        await _refresh(force: true, silent: true);
        if (_stopRequested) throw _Preempted();
        await _confirmHold(sixAngles(plan['end_deg'])!, label);
        if (mounted) setState(() => _message = '$label 完成，保持中。');
        return;
      }
      if (status == 'FAILED' || status == 'CANCELLED') {
        final detail = task['detail'];
        if (status == 'FAILED' &&
            detail is Map &&
            detail['reason'] == 'joint_limit') {
          final axis = detail['axis'];
          final angle = detail['measured_deg'];
          if (axis is int &&
              axis >= 1 &&
              axis <= 6 &&
              angle is num &&
              angle.isFinite) {
            throw M6ProtocolError(
              '$label 任务终止，J$axis 实测 ${angle.toStringAsFixed(5)}° 越过关节限位。请检查当前姿态。',
            );
          }
        }
        throw M6ProtocolError('$label 任务终止，$status ${task['error'] ?? ''}');
      }
    }
    await _device.request('STOP');
    throw M6ProtocolError('$label 等待任务完成超时，已请求停止');
  }

  Future<void> _stop() async {
    if (_motion != null) {
      setState(() {
        _queuedHome = null;
        _stopRequested = true;
        _message = '正在请求停止，已取消后续运动。';
      });
      return;
    }
    await _run(() async {
      await _device.request('STOP');
      await _refresh(force: true);
      if (mounted) setState(() => _message = '已请求停止。');
    });
  }

  Future<void> _clearFault() async {
    await _run(() async {
      _requireOperation('CLEAR_FAULT');
      await _device.request('CLEAR_FAULT');
      await _refresh(force: true);
      if (mounted) setState(() => _message = '已请求清除故障，请以刷新后的主控状态为准。');
    });
  }

  Future<void> _release() async {
    await _run(() async {
      await _device.request('DISABLE');
      await _refresh(force: true);
      if (mounted) setState(() => _message = '已请求释放保持。');
    });
  }

  bool _holding(List<double> goal) =>
      _state == 'READY' &&
      _telemetry['task_id'] == null &&
      _telemetry['enabled'] == true &&
      _telemetry['phase'] == 5 &&
      _telemetry['fault'] == null &&
      sameAngles(sixAngles(_telemetry['target_deg']), goal, tolerance: .001);

  // Match desk_run.hold_report before a new segment changes direction.
  Future<void> _confirmHold(List<double> goal, String label) async {
    final window = <List<double>>[];
    final deadline = DateTime.now().add(const Duration(seconds: 8));
    do {
      if (!mounted || _stopRequested) throw _Preempted();
      final q = sixAngles(_telemetry['q_deg']);
      final v = sixAngles(_telemetry['velocity_rad_s']);
      if (q == null || v == null || !_holding(goal)) {
        throw M6ProtocolError('$label 未确认目标保持，已取消后续运动。');
      }
      final j4 =
          _device.profile['fixed_target'] == true &&
          _device.profile['j4_arrive_deg'] == 2.2;
      final settled =
          v.every((speed) => speed.abs() <= .2) &&
          q.asMap().entries.every(
            (e) =>
                (e.value - goal[e.key]).abs() <= (e.key == 3 && j4 ? 2.2 : 1.7),
          );
      if (settled) {
        window.add(q);
        if (window.length > 6) window.removeAt(0);
        if (holdWindowStable(window)) return;
      } else {
        window.clear();
      }
      await Future<void>.delayed(const Duration(milliseconds: 50));
      if (!mounted || _stopRequested) throw _Preempted();
      await _refresh(force: true, silent: true);
    } while (DateTime.now().isBefore(deadline));
    throw M6ProtocolError('$label 到位保持未稳定，已取消后续运动。');
  }

  bool get _canHome =>
      _device.isOpen &&
      _flashHome != null &&
      _hasJointFeedback &&
      _startIssue == null &&
      _targetIssue == null &&
      !_stopRequested &&
      _queuedHome == null &&
      (!_busy || _motion == _Motion.normal) &&
      const ['READY', 'LOCKED'].contains(_state) &&
      _telemetry['task_id'] == null;

  Future<void> _home() async {
    final home = _flashHome;
    if (!_canHome || home == null) return;
    if (_simulationRequest != null || _simulationTimer != null) {
      _stopSimulation();
    }
    if (_motion == _Motion.normal) {
      setState(() {
        _queuedHome = home;
        _message = '已优先安排复位，等待当前实机段确认完成。';
      });
      return;
    }
    await _runMotion(() => _returnHome(home), home: true);
  }

  void _checkHome(List<double> home) {
    _checkpoint();
    if (!_device.isOpen ||
        !_hasJointFeedback ||
        !const ['READY', 'LOCKED'].contains(_state) ||
        _telemetry['task_id'] != null ||
        _telemetry['fault'] != null ||
        _telemetry['enabled'] is! bool ||
        !sameAngles(_flashHome, home, tolerance: 0)) {
      throw M6ProtocolError('复位记录或反馈已变化，未执行。请刷新后重新核对。');
    }
    if (_telemetry['tool_type'] != 'bare') {
      throw M6ProtocolError('当前主控仅支持裸座实机复位。');
    }
    final issue = _startIssue ?? _targetIssue;
    if (issue != null) throw M6ProtocolError(issue);
  }

  Future<void> _returnHome(List<double> home) async {
    _checkpoint();
    setState(() => _message = '正在读取实测姿态并规划复位路径…');
    await _refresh(force: true, silent: true);
    _checkHome(home);
    if (_holding(home)) {
      await _confirmHold(home, '复位');
      setState(() => _message = '已在保持复位目标，无需重复下发。');
      return;
    }
    if (_telemetry['enabled'] == true) {
      final current = sixAngles(_telemetry['target_deg']);
      if (current == null) throw M6ProtocolError('未读到当前保持目标。');
      await _confirmHold(current, '复位起点');
      _checkHome(home);
    }
    final start = sixAngles(_telemetry['q_deg'])!;
    final held = _telemetry['enabled'] as bool;
    final limits = _config['limits_deg'];
    final request = <String, dynamic>{
      'home': home,
      'start': start,
      'held': held,
      'ms': 8000,
      'limits': limits,
      'target_limits_deg': _config['target_limits_deg'],
      'station': _device.profile['station'],
    };
    final legs =
        await (widget.homePlanner?.call(request) ?? planHome(_root, request));
    _checkpoint();
    if (legs.isEmpty ||
        legs.length > 3 ||
        !sameAngles(legs.last.target, home, tolerance: 0) ||
        legs.any(
          (leg) =>
              sixAngles(leg.target) == null ||
              leg.ms < 8000 ||
              leg.ms > 120000 ||
              targetIssue(leg.target, _config) != null,
        )) {
      throw M6ProtocolError('复位路径或最终目标无效，未下发。');
    }
    _setTargetFields(home);
    for (var i = 0; i < legs.length; ++i) {
      final leg = legs[i];
      final label = legs.length == 1 ? '复位' : '复位 ${i + 1}/${legs.length}';
      // r19 resets quiet_ms after a 500 ms observation gap. Sample after
      // local planning, independently of the slower background GUI poll.
      for (int poll = 0; ; poll++) {
        _checkpoint();
        await _refresh(force: true, silent: true);
        _checkHome(home);
        if (_telemetry['enabled'] != (held || i > 0) ||
            (i == 0 &&
                !sameAngles(
                  sixAngles(_telemetry['q_deg']),
                  start,
                  tolerance: .1,
                )) ||
            (i > 0 && !_holding(legs[i - 1].target)) ||
            !listEquals(
              _flattenLimits(limits),
              _flattenLimits(_config['limits_deg']),
            )) {
          throw M6ProtocolError('起点、限位或保持状态已变化，已取消后续复位。');
        }
        if (_telemetry['enabled'] == true ||
            (_telemetry['stop_state'] == 'observed_still' &&
                _number(_telemetry['quiet_ms']) >= 3000)) {
          break;
        }
        if (poll >= 35) throw M6ProtocolError('未确认连续停稳，未下发复位。');
        if (poll == 0) setState(() => _message = '正在确认起点连续停稳 3 秒…');
        await Future<void>.delayed(const Duration(milliseconds: 150));
      }
      try {
        await _planAndMove(leg.target, label: label, durationMs: leg.ms);
      } on M6ProtocolError catch (error) {
        if (error.code != 'joint_limit') rethrow;
        final outside = outsideAxes(start, _config);
        if (outside.isEmpty) rethrow;
        final revision = _device.profile['desk_rev'];
        final hint = revision is num && revision < 24
            ? '当前固件 r$revision 仍要求起点不能超出模型范围 1° 以上。'
            : '请核对复位角、反馈及连续停稳状态。';
        throw M6ProtocolError('主控未批准从 ${outside.join("、")} 越界姿态复位。$hint');
      }
    }
  }

  List<num>? _flattenLimits(Object? value) {
    if (value is! List ||
        value.length != 6 ||
        value.any((v) => degreeRange(v) == null)) {
      return null;
    }
    return [for (final pair in value) ...List<num>.from(pair)];
  }

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      body: SafeArea(
        child: Column(
          children: [
            _header(),
            Expanded(
              child: LayoutBuilder(
                builder: (context, constraints) {
                  final wide = constraints.maxWidth > 1180;
                  return SingleChildScrollView(
                    padding: const EdgeInsets.fromLTRB(18, 0, 18, 18),
                    child: wide
                        ? Row(
                            crossAxisAlignment: CrossAxisAlignment.start,
                            children: [
                              Expanded(flex: 7, child: _controlColumn()),
                              const SizedBox(width: 16),
                              Expanded(flex: 5, child: _simulationCard()),
                            ],
                          )
                        : Column(
                            children: [
                              _simulationCard(),
                              const SizedBox(height: 16),
                              _controlColumn(),
                            ],
                          ),
                  );
                },
              ),
            ),
          ],
        ),
      ),
    );
  }

  Widget _header() {
    final connected = _device.isOpen;
    return Container(
      padding: const EdgeInsets.fromLTRB(22, 18, 22, 16),
      decoration: const BoxDecoration(
        border: Border(bottom: BorderSide(color: _line)),
      ),
      child: Row(
        children: [
          Container(
            width: 38,
            height: 38,
            decoration: BoxDecoration(
              color: _teal.withValues(alpha: .15),
              borderRadius: BorderRadius.circular(10),
            ),
            child: const Icon(Icons.precision_manufacturing, color: _teal),
          ),
          const SizedBox(width: 12),
          const Expanded(
            child: FittedBox(
              fit: BoxFit.scaleDown,
              alignment: Alignment.centerLeft,
              child: Column(
                crossAxisAlignment: CrossAxisAlignment.start,
                children: [
                  Text(
                    'MicroPivot M6',
                    style: TextStyle(
                      fontSize: 20,
                      fontWeight: FontWeight.w700,
                      color: _text,
                    ),
                  ),
                  Text(
                    'Flutter · control-v1 · 六轴桌面调试台',
                    style: TextStyle(fontSize: 12, color: _muted),
                  ),
                ],
              ),
            ),
          ),
          const SizedBox(width: 8),
          Tooltip(
            message: _canSave
                ? '编辑六轴复位角并写入主控，保存时不会运动'
                : '请先连接主控，确认六轴失能、无故障并停稳后再设置',
            child: OutlinedButton.icon(
              onPressed: _canSave ? _editHome : null,
              icon: const Icon(Icons.edit_outlined, size: 17),
              label: const Text('设置复位姿态'),
            ),
          ),
          const SizedBox(width: 10),
          FilledButton.icon(
            onPressed: _canHome ? _home : null,
            icon: const Icon(Icons.home_outlined, size: 18),
            label: Text(
              _queuedHome != null
                  ? '已安排复位'
                  : _motion == _Motion.home
                  ? '复位中'
                  : '复位到保存姿态',
            ),
          ),
          const SizedBox(width: 10),
          OutlinedButton.icon(
            onPressed:
                _device.isOpen && (!_busy || _motion != null) && !_stopRequested
                ? _stop
                : null,
            icon: const Icon(Icons.stop_circle_outlined, size: 17),
            label: const Text('停止'),
          ),
          const SizedBox(width: 16),
          Container(
            padding: const EdgeInsets.symmetric(horizontal: 10, vertical: 7),
            decoration: BoxDecoration(
              color: (connected ? _teal : _orange).withValues(alpha: .12),
              borderRadius: BorderRadius.circular(20),
            ),
            child: Row(
              children: [
                Icon(Icons.circle, size: 9, color: connected ? _teal : _orange),
                const SizedBox(width: 7),
                Text(
                  connected ? 'CONNECTED' : _state,
                  style: TextStyle(
                    color: connected ? _teal : _orange,
                    fontSize: 12,
                    fontWeight: FontWeight.w700,
                  ),
                ),
              ],
            ),
          ),
        ],
      ),
    );
  }

  Widget _controlColumn() => Column(
    children: [
      _connectionCard(),
      const SizedBox(height: 16),
      _statusCard(),
      const SizedBox(height: 16),
      _jointCard(),
      const SizedBox(height: 16),
      _configCard(),
    ],
  );

  Widget _card(String title, Widget child, {IconData? icon}) => Container(
    width: double.infinity,
    padding: const EdgeInsets.all(16),
    decoration: BoxDecoration(
      color: _panel,
      borderRadius: BorderRadius.circular(14),
      border: Border.all(color: _line),
    ),
    child: Column(
      crossAxisAlignment: CrossAxisAlignment.start,
      children: [
        Row(
          children: [
            if (icon != null) ...[
              Icon(icon, size: 18, color: _teal),
              const SizedBox(width: 8),
            ],
            Text(
              title,
              style: const TextStyle(
                color: _text,
                fontWeight: FontWeight.w700,
                fontSize: 15,
              ),
            ),
            const Spacer(),
          ],
        ),
        const SizedBox(height: 13),
        child,
      ],
    ),
  );

  Widget _connectionCard() => _card(
    '主控连接',
    Row(
      children: [
        Expanded(
          child: TextField(
            controller: _pathController,
            onChanged: (value) => _selectedPort = value,
            decoration: InputDecoration(
              labelText: 'USB 控制端口',
              hintText: _ports.isEmpty ? '/dev/serial/by-id/...-if00' : null,
            ),
          ),
        ),
        const SizedBox(width: 10),
        IconButton(
          onPressed: _device.isOpen
              ? null
              : () => setState(() {
                  _ports = M6ProtocolClient.availablePorts();
                  if (_ports.isNotEmpty) {
                    _selectedPort = _ports.first;
                    _pathController.text = _selectedPort!;
                  }
                }),
          icon: const Icon(Icons.refresh),
          tooltip: '刷新端口',
        ),
        const SizedBox(width: 4),
        OutlinedButton.icon(
          onPressed: _busy || _device.isOpen ? null : _connect,
          icon: const Icon(Icons.usb, size: 17),
          label: const Text('连接'),
        ),
        const SizedBox(width: 8),
        TextButton(
          onPressed: _device.isOpen && !_busy ? _disconnect : null,
          child: const Text('断开'),
        ),
      ],
    ),
    icon: Icons.usb,
  );

  Widget _statusCard() => _card(
    '实时状态',
    Column(
      children: [
        Row(
          children: [
            Expanded(child: _metric('模式', _state)),
            Expanded(child: _metric('驱动', _driveText())),
            Expanded(
              child: _metric('任务', (_telemetry['task_id'] ?? '无').toString()),
            ),
          ],
        ),
        const SizedBox(height: 8),
        Row(
          children: [
            Text(
              _showPath
                  ? (_startIssue != null && _simulationTimer == null
                        ? '起点越界，暂停实机路径显示'
                        : '已显示当前到目标的仿真路径')
                  : '路径显示已关闭',
              style: const TextStyle(color: _muted, fontSize: 12),
            ),
            const Spacer(),
            TextButton.icon(
              onPressed: () {
                setState(() => _showPath = !_showPath);
                _scheduleMuJoCoRender();
              },
              icon: Icon(
                _showPath ? Icons.visibility_off_outlined : Icons.route,
                size: 16,
              ),
              label: Text(_showPath ? '隐藏路径' : '显示路径'),
            ),
          ],
        ),
        const SizedBox(height: 2),
        Row(
          children: [
            Expanded(
              child: _metric(
                '固件',
                _device.profile.isEmpty
                    ? '—'
                    : 'r${_device.profile['desk_rev'] ?? '?'}',
              ),
            ),
            Expanded(
              child: _metric(
                '协议能力',
                _device.profile.isEmpty
                    ? '—'
                    : '${(_device.profile['ops'] as List?)?.length ?? 0} 项',
              ),
            ),
            Expanded(child: _metric('工位版本', _stationShort())),
          ],
        ),
        const SizedBox(height: 11),
        Row(
          children: [
            Expanded(child: _metric('TCP X', _tcp(0))),
            Expanded(child: _metric('TCP Y', _tcp(1))),
            Expanded(child: _metric('TCP Z', _tcp(2))),
            Expanded(
              child: _metric('故障', (_telemetry['fault'] ?? '无').toString()),
            ),
          ],
        ),
        const SizedBox(height: 12),
        if (_device.isOpen) _homeStatus(),
        if (_state == 'FAULT')
          Align(
            alignment: Alignment.centerLeft,
            child: Text(
              _telemetry['fault'] == 'watchdog'
                  ? '已读取角度，驱动通信超时配置不匹配。确认六轴失能并停稳后，点击“清除故障”复查。'
                  : _readFailure ?? '故障期间暂停实机运动。停止按钮仍可用。',
              style: const TextStyle(color: _orange, fontSize: 11),
            ),
          ),
        if (_state == 'FAULT') const SizedBox(height: 6),
        if (_configNotice != null) ...[
          Padding(
            padding: const EdgeInsets.only(bottom: 7),
            child: Align(
              alignment: Alignment.centerLeft,
              child: Text(
                _configNotice!,
                style: const TextStyle(color: _orange, fontSize: 11),
              ),
            ),
          ),
        ],
        Row(
          children: [
            Expanded(
              child: Text(
                _message,
                style: const TextStyle(color: _muted, fontSize: 12),
              ),
            ),
            TextButton.icon(
              onPressed: _device.isOpen && !_busy ? () => _refresh() : null,
              icon: const Icon(Icons.refresh, size: 16),
              label: const Text('刷新'),
            ),
          ],
        ),
      ],
    ),
    icon: Icons.monitor_heart,
  );

  String _stationShort() {
    final value = (_device.profile['station'] ?? '—').toString();
    return value.substring(0, math.min(8, value.length));
  }

  String _driveText() {
    final d = _telemetry['drive_state'];
    return d is List ? d.map((x) => x == 1 ? '●' : '○').join() : '—';
  }

  String _tcp(int i) {
    final t = _telemetry['tcp'];
    return t is List && t.length > i
        ? '${_number(t[i]).toStringAsFixed(1)} mm'
        : '—';
  }

  Widget _metric(String label, String value) => Container(
    margin: const EdgeInsets.only(right: 8),
    padding: const EdgeInsets.symmetric(horizontal: 10, vertical: 9),
    decoration: BoxDecoration(
      color: _panel2,
      borderRadius: BorderRadius.circular(9),
    ),
    child: Column(
      crossAxisAlignment: CrossAxisAlignment.start,
      children: [
        Text(label, style: const TextStyle(color: _muted, fontSize: 11)),
        const SizedBox(height: 3),
        Text(
          value,
          overflow: TextOverflow.ellipsis,
          style: const TextStyle(
            color: _text,
            fontSize: 13,
            fontWeight: FontWeight.w600,
          ),
        ),
      ],
    ),
  );

  Widget _homeStatus() {
    final backup = _backup;
    final backupIssue = backup == null
        ? null
        : !_matchesDevice(backup)
        ? '本机复位记录与设备或工位不匹配。'
        : targetIssue(backup.angles, _config);
    final importable = backup != null && backupIssue == null;
    final outside = _hasJointFeedback
        ? outsideAxes(sixAngles(_telemetry['q_deg'])!, _config)
        : <String>[];
    return SizedBox(
      width: double.infinity,
      child: Padding(
        padding: const EdgeInsets.only(bottom: 8),
        child: Column(
          crossAxisAlignment: CrossAxisAlignment.start,
          children: [
            Text(
              _flashSummary,
              style: TextStyle(
                color: _flashHome == null ? _orange : _teal,
                fontSize: 12,
              ),
            ),
            if ((_device.profile['desk_rev'] as num? ?? 0) < 21 &&
                _device.profile['desk_rev'] != null)
              const Text(
                '当前固件仍可能使用旧 J6 临时范围。使用 Flash 限位需 r21 或更新版本。',
                style: TextStyle(color: _orange, fontSize: 12),
              ),
            if (outside.isNotEmpty && _telemetry['enabled'] == false)
              Text(
                _canHome
                    ? '${outside.join("、")} 当前在限位外。可点“复位到保存姿态”，停稳后按实测角度向内规划。'
                    : '${outside.join("、")} 当前在限位外。复位将从实测角度向内规划。',
                style: const TextStyle(color: _orange, fontSize: 12),
              ),
            for (final issue in [_startIssue, _targetIssue].whereType<String>())
              Text(
                '$issue，无法复位。',
                style: const TextStyle(color: _orange, fontSize: 12),
              ),
            if (_flashHome == null && backup != null && _configNotice == null)
              Wrap(
                crossAxisAlignment: WrapCrossAlignment.center,
                spacing: 10,
                children: [
                  Text(
                    importable
                        ? '本机记录  ${angleText(backup.angles)} °'
                        : '本机记录无法直接导入，$backupIssue',
                    style: const TextStyle(color: _muted, fontSize: 12),
                  ),
                  OutlinedButton.icon(
                    onPressed: importable && _canSave
                        ? () => _saveHome(backup: backup)
                        : null,
                    icon: const Icon(Icons.file_download_outlined, size: 16),
                    label: const Text('导入复位角到 MCU'),
                  ),
                ],
              ),
          ],
        ),
      ),
    );
  }

  Widget _jointCard() => _card(
    '关节目标与点动',
    Column(
      children: [
        Row(
          children: [
            const Text('目标角度 °', style: TextStyle(color: _muted, fontSize: 12)),
            const Spacer(),
            SizedBox(
              width: 100,
              child: TextField(
                controller: _duration,
                keyboardType: TextInputType.number,
                decoration: InputDecoration(labelText: '时长 ms'),
              ),
            ),
            const SizedBox(width: 8),
            FilledButton(
              onPressed: _canRunMotion ? _moveTarget : null,
              child: const Text('执行 MOVEJ'),
            ),
            const SizedBox(width: 8),
            OutlinedButton(
              onPressed: _busy || !_hasJointFeedback
                  ? null
                  : () {
                      _setTargetFields(sixAngles(_telemetry['q_deg'])!);
                      _scheduleMuJoCoRender();
                    },
              child: const Text('填入当前角'),
            ),
          ],
        ),
        const SizedBox(height: 10),
        _poseCard(),
        const SizedBox(height: 9),
        ...List.generate(6, (i) => _jointRow(i)),
        const SizedBox(height: 8),
        Row(
          children: [
            OutlinedButton.icon(
              onPressed: _device.isOpen && !_busy && _supports('CLEAR_FAULT')
                  ? _clearFault
                  : null,
              icon: const Icon(Icons.lock_open_outlined, size: 17),
              label: const Text('清除故障'),
            ),
            const SizedBox(width: 8),
            TextButton(
              onPressed: _device.isOpen && !_busy ? _release : null,
              child: const Text('释放保持'),
            ),
          ],
        ),
      ],
    ),
    icon: Icons.tune,
  );

  Widget _jointRow(int i) {
    final q = _numbers(_telemetry['q_deg']);
    final target = q.length == 6 ? q[i] : double.nan;
    return Padding(
      padding: const EdgeInsets.only(bottom: 7),
      child: Row(
        children: [
          SizedBox(
            width: 36,
            child: Text(
              'J${i + 1}',
              style: const TextStyle(color: _teal, fontWeight: FontWeight.w700),
            ),
          ),
          SizedBox(
            width: 84,
            child: Text(
              target.isFinite ? target.toStringAsFixed(2) : '—',
              style: const TextStyle(color: _text),
            ),
          ),
          Expanded(
            child: TextField(
              controller: _target[i],
              onChanged: (_) => _scheduleMuJoCoRender(),
              keyboardType: const TextInputType.numberWithOptions(
                decimal: true,
                signed: true,
              ),
              decoration: const InputDecoration(hintText: '目标 °'),
            ),
          ),
          const SizedBox(width: 7),
          SizedBox(
            width: 85,
            child: TextField(
              controller: _delta[i],
              keyboardType: const TextInputType.numberWithOptions(
                decimal: true,
                signed: true,
              ),
              decoration: const InputDecoration(hintText: '增量'),
            ),
          ),
          const SizedBox(width: 7),
          OutlinedButton(
            onPressed: _canRunMotion ? () => _jog(i) : null,
            child: const Text('点动'),
          ),
        ],
      ),
    );
  }

  Widget _poseCard() => Container(
    padding: const EdgeInsets.all(11),
    decoration: BoxDecoration(
      color: _panel2,
      borderRadius: BorderRadius.circular(10),
      border: Border.all(color: _line),
    ),
    child: Column(
      crossAxisAlignment: CrossAxisAlignment.start,
      children: [
        Row(
          children: [
            const Text(
              '末端坐标点',
              style: TextStyle(color: _text, fontWeight: FontWeight.w600),
            ),
            const SizedBox(width: 8),
            const Text(
              'XYZ mm · RPY °',
              style: TextStyle(color: _muted, fontSize: 11),
            ),
            const Spacer(),
            TextButton(
              onPressed: () {
                final current = _poseFromTelemetry();
                if (current.every((value) => value.isFinite)) {
                  _setPoseFields(current);
                  setState(() => _message = '已填入当前 TCP 坐标。');
                } else {
                  setState(() => _message = '当前没有有效 TCP 反馈。');
                }
              },
              child: const Text('读取当前'),
            ),
          ],
        ),
        const SizedBox(height: 8),
        Row(
          children: List.generate(6, (index) {
            final labels = ['X', 'Y', 'Z', 'Rx', 'Ry', 'Rz'];
            return Expanded(
              child: Padding(
                padding: EdgeInsets.only(right: index == 5 ? 0 : 6),
                child: TextField(
                  controller: _pose[index],
                  enabled: !_busy,
                  onChanged: (_) {
                    _poseInitialized = true;
                    setState(_clearReach);
                    _scheduleMuJoCoRender();
                  },
                  keyboardType: const TextInputType.numberWithOptions(
                    decimal: true,
                    signed: true,
                  ),
                  decoration: InputDecoration(labelText: labels[index]),
                ),
              ),
            );
          }),
        ),
        const SizedBox(height: 9),
        Wrap(
          runSpacing: 6,
          children: [
            OutlinedButton.icon(
              onPressed: _mujoco == null || _busy ? null : _startSimulation,
              icon: const Icon(Icons.play_arrow_outlined, size: 17),
              label: const Text('模拟运行'),
            ),
            const SizedBox(width: 8),
            OutlinedButton.icon(
              onPressed: _simulationTimer == null ? null : _stopSimulation,
              icon: const Icon(Icons.stop_outlined, size: 17),
              label: const Text('停止模拟'),
            ),
            const SizedBox(width: 8),
            OutlinedButton.icon(
              onPressed: _canRunMotion && _supports('REACHABILITY')
                  ? () => _run(() async {
                      setState(_clearReach);
                      await _queryReach(_checkedPose());
                    })
                  : null,
              icon: const Icon(Icons.search, size: 17),
              label: const Text('检查可达性'),
            ),
            const SizedBox(width: 8),
            FilledButton.icon(
              onPressed:
                  _canRunMotion &&
                      _supports('PLAN') &&
                      (_device.profile['kinds'] as List?)?.contains('MOVEP') ==
                          true
                  ? _movePose
                  : null,
              icon: const Icon(
                Icons.precision_manufacturing_outlined,
                size: 17,
              ),
              label: const Text('实际运行'),
            ),
          ],
        ),
        const SizedBox(height: 5),
        if (_reachNotice != null)
          Text(_reachNotice!, style: const TextStyle(color: _text)),
        for (final row in _alternatives)
          TextButton(
            onPressed: _busy
                ? null
                : () => setState(() {
                    _setPoseFields(_candidatePose(row)!);
                    _message = '候选坐标已填入，未执行。';
                  }),
            child: Text(
              '${angleText(_candidatePose(row)!)}   '
              '偏差 ${_number(row["position_error_mm"]).toStringAsFixed(2)} mm  '
              '${_number(row["orientation_error_deg"]).toStringAsFixed(2)}°',
            ),
          ),
        const Text(
          '模拟仅更新 MuJoCo。附近点搜索范围为 20 mm、15°。实际运行会由主控重新规划原样输入的目标。',
          style: TextStyle(color: _muted, fontSize: 11),
        ),
      ],
    ),
  );

  Widget _configCard() => _card(
    'MCU Flash 配置',
    Column(
      children: [
        if (_device.isOpen && _configNotice == null) ...[
          if (_config['limits_deg'] is List)
            Align(
              alignment: Alignment.centerLeft,
              child: Text(
                '已写入限位 °   ${(_config['limits_deg'] as List).asMap().entries.map((e) {
                  final bounds = degreeRange(e.value);
                  return bounds == null ? 'J${e.key + 1} 无效' : 'J${e.key + 1} [${bounds.low.toStringAsFixed(1)}, ${bounds.high.toStringAsFixed(1)}]';
                }).join('   ')}',
                style: const TextStyle(color: _muted, fontSize: 12),
              ),
            ),
          const SizedBox(height: 8),
        ],
        if (_configNotice != null)
          Align(
            alignment: Alignment.centerLeft,
            child: Text(
              _configNotice!,
              style: const TextStyle(color: _orange, fontSize: 11),
            ),
          ),
        if (_configNotice != null) const SizedBox(height: 8),
        Row(
          children: [
            const Expanded(
              child: Text(
                '六轴失能并停稳后可保存。自定义角度请用顶栏「设置复位姿态」。',
                style: TextStyle(color: _muted, fontSize: 12),
              ),
            ),
            OutlinedButton.icon(
              onPressed:
                  _canSave &&
                      _startIssue == null &&
                      targetIssue(sixAngles(_telemetry['q_deg'])!, _config) ==
                          null
                  ? () => _saveHome()
                  : null,
              icon: const Icon(Icons.save_outlined, size: 17),
              label: const Text('保存当前复位角'),
            ),
          ],
        ),
        const SizedBox(height: 10),
        Row(
          children: [
            const SizedBox(width: 35),
            const Expanded(
              child: Text(
                '最小 °',
                style: TextStyle(color: _muted, fontSize: 11),
              ),
            ),
            const SizedBox(width: 8),
            const Expanded(
              child: Text(
                '最大 °',
                style: TextStyle(color: _muted, fontSize: 11),
              ),
            ),
            const SizedBox(width: 76),
          ],
        ),
        ...List.generate(
          6,
          (i) => Padding(
            padding: const EdgeInsets.only(bottom: 7),
            child: Row(
              children: [
                SizedBox(
                  width: 35,
                  child: Text(
                    'J${i + 1}',
                    style: const TextStyle(color: _teal),
                  ),
                ),
                Expanded(
                  child: TextField(
                    controller: _min[i],
                    keyboardType: const TextInputType.numberWithOptions(
                      decimal: true,
                      signed: true,
                    ),
                  ),
                ),
                const SizedBox(width: 8),
                Expanded(
                  child: TextField(
                    controller: _max[i],
                    keyboardType: const TextInputType.numberWithOptions(
                      decimal: true,
                      signed: true,
                    ),
                  ),
                ),
                const SizedBox(width: 8),
                SizedBox(
                  width: 82,
                  child: OutlinedButton(
                    onPressed:
                        _device.isOpen &&
                            !_busy &&
                            _hasJointFeedback &&
                            _state != 'FAULT' &&
                            _supports('SET_JOINT_LIMIT')
                        ? () => _saveLimit(i)
                        : null,
                    child: const Text('写入'),
                  ),
                ),
              ],
            ),
          ),
        ),
      ],
    ),
    icon: Icons.save_as_outlined,
  );

  Widget _simulationCard() => _card(
    '实时 3D 模拟',
    Column(
      crossAxisAlignment: CrossAxisAlignment.start,
      children: [
        SizedBox(
          height: 460,
          width: double.infinity,
          child: _readFailure != null && _simulationTimer == null
              ? const Center(child: Text('未取得实时姿态'))
              : CustomPaint(
                  painter: ArmPainter(
                    _previewAngles(_telemetry['q_deg']),
                    _previewAngles(_telemetry['target_deg']),
                  ),
                  child: _mujocoImage == null
                      ? null
                      : Image.memory(
                          _mujocoImage!,
                          fit: BoxFit.contain,
                          gaplessPlayback: true,
                        ),
                ),
        ),
        const SizedBox(height: 8),
        Text(
          _mujocoNotice ??
              (_simulationTimer != null || !_hasJointFeedback
                  ? 'MuJoCo m6.xml · 仿真预览'
                  : 'MuJoCo m6.xml · 当前姿态由 MCU 反馈角驱动'),
          style: const TextStyle(color: _muted, fontSize: 12),
        ),
        const SizedBox(height: 10),
        Row(
          children: [
            Expanded(
              child: Text(
                _hasJointFeedback
                    ? '当前: ${_previewAngles(_telemetry['q_deg']).map((v) => v.toStringAsFixed(1)).join('  ')}°'
                    : '当前角度未知',
                overflow: TextOverflow.ellipsis,
                style: const TextStyle(color: _text, fontSize: 11),
              ),
            ),
            const SizedBox(width: 12),
            Expanded(
              child: Text(
                _startIssue != null && _telemetry['target_deg'] == null
                    ? '暂无实机目标'
                    : '目标: ${_previewAngles(_telemetry['target_deg']).map((v) => v.toStringAsFixed(1)).join('  ')}°',
                textAlign: TextAlign.right,
                overflow: TextOverflow.ellipsis,
                style: const TextStyle(color: _orange, fontSize: 11),
              ),
            ),
          ],
        ),
      ],
    ),
    icon: Icons.view_in_ar_outlined,
  );
}

class ArmPainter extends CustomPainter {
  ArmPainter(this.q, this.target);
  final List<double> q;
  final List<double> target;

  @override
  void paint(Canvas canvas, Size size) {
    final bg = Paint()..color = const Color(0xff0d1728);
    canvas.drawRRect(
      RRect.fromRectAndRadius(Offset.zero & size, const Radius.circular(10)),
      bg,
    );
    final grid = Paint()
      ..color = const Color(0xff1c2b42)
      ..strokeWidth = 1;
    for (var x = 0.0; x < size.width; x += 32) {
      canvas.drawLine(
        Offset(x, size.height * .72),
        Offset(x - 70, size.height),
        grid,
      );
    }
    for (var y = size.height * .72; y < size.height; y += 24) {
      canvas.drawLine(Offset(0, y), Offset(size.width, y), grid);
    }
    final center = Offset(size.width * .52, size.height * .73);
    final angles = q.length == 6 ? q : List.filled(6, 0.0);
    final scale = math.min(size.width, size.height) / 430;
    final p = <Offset>[center];
    var yaw = angles[0] * math.pi / 180;
    var x = 0.0;
    var y = -80.0;
    p.add(center + Offset(x, y) * scale);
    var a = -math.pi / 2 + angles[1] * math.pi / 180;
    x += 82 * math.cos(a);
    y += 82 * math.sin(a);
    p.add(center + Offset(x, y) * scale);
    a += angles[2] * math.pi / 180;
    x += 88 * math.cos(a);
    y += 88 * math.sin(a);
    p.add(center + Offset(x, y) * scale);
    a += angles[4] * math.pi / 180;
    x += 62 * math.cos(a);
    y += 62 * math.sin(a);
    p.add(center + Offset(x, y) * scale);
    final shadow = Paint()
      ..color = Colors.black.withValues(alpha: .35)
      ..strokeWidth = 18 * scale
      ..strokeCap = StrokeCap.round;
    final link = Paint()
      ..color = const Color(0xff9cb1c9)
      ..strokeWidth = 12 * scale
      ..strokeCap = StrokeCap.round;
    final accent = Paint()
      ..color = _teal
      ..strokeWidth = 3
      ..style = PaintingStyle.stroke;
    for (var i = 0; i < p.length - 1; i++) {
      canvas.drawLine(
        p[i] + const Offset(5, 6),
        p[i + 1] + const Offset(5, 6),
        shadow,
      );
      canvas.drawLine(p[i], p[i + 1], link);
      canvas.drawLine(p[i], p[i + 1], accent);
    }
    for (final point in p) {
      canvas.drawCircle(point, 14 * scale, Paint()..color = _panel2);
      canvas.drawCircle(point, 9 * scale, Paint()..color = _teal);
      canvas.drawCircle(point, 4 * scale, Paint()..color = _bg);
    }
    final tcp = p.last;
    canvas.drawLine(
      tcp,
      tcp + Offset(math.cos(yaw) * 30, math.sin(yaw) * 30),
      Paint()
        ..color = _orange
        ..strokeWidth = 4,
    );
    final text = TextPainter(
      text: const TextSpan(
        text: 'M6',
        style: TextStyle(color: _teal, fontSize: 11, letterSpacing: 1.2),
      ),
      textDirection: TextDirection.ltr,
    )..layout();
    text.paint(canvas, const Offset(18, 18));
  }

  @override
  bool shouldRepaint(covariant ArmPainter oldDelegate) =>
      oldDelegate.q != q || oldDelegate.target != target;
}
