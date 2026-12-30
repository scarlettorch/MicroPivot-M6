import 'dart:convert';
import 'dart:io';
import 'dart:math' as math;

import 'm6_protocol.dart';
import 'mujoco_renderer.dart';

/// An array of six zeros is also returned for an empty Flash record.
List<double>? sixAngles(Object? values) {
  if (values is! List ||
      values.length != 6 ||
      !values.every((v) => v is num && v.isFinite)) {
    return null;
  }
  return [for (final v in values) (v as num).toDouble()];
}

List<double>? flashHome(Map<String, dynamic> config) {
  final flags = config['home_valid'];
  if (flags is! List || flags.length != 6 || !flags.every((v) => v == true)) {
    return null;
  }
  return sixAngles(config['home_deg']);
}

bool sameAngles(List<double>? a, List<double> b, {double tolerance = .0006}) =>
    a != null &&
    a.length == 6 &&
    b.length == 6 &&
    List.generate(6, (i) => (a[i] - b[i]).abs()).every((v) => v <= tolerance);

String angleText(List<double> q) =>
    q.map((v) => v.toStringAsFixed(3)).join('   ');

typedef DegreeRange = ({double low, double high});

DegreeRange? degreeRange(Object? pair) {
  if (pair is! List ||
      pair.length != 2 ||
      !pair.every((v) => v is num && v.isFinite) ||
      pair[0] >= pair[1]) {
    return null;
  }
  return (low: (pair[0] as num).toDouble(), high: (pair[1] as num).toDouble());
}

DegreeRange? targetRange(int i, Map<String, dynamic> config) {
  final reported = config['target_limits_deg'];
  final limits = reported ?? config['limits_deg'];
  if (limits is! List || limits.length != 6) return null;
  final pair = degreeRange(limits[i]);
  if (pair == null) return null;
  // Older desk firmware reports only the configured mechanical limits.
  // Mirror desk_limits.h and desk_run.POS_ENVELOPE_RAD in that case.
  const envelope = [.0702, .0702, .0702, .1602, .2202, .1202];
  final pad = reported == null ? envelope[i] * 180 / math.pi : 0.0;
  final inset = reported == null ? 1 + pad : 0.0;
  var low = pair.low + inset, high = pair.high - inset;
  // SET_HOME stores millidegrees. Only show representable values.
  low = (low * 1000).ceil() / 1000;
  high = (high * 1000).floor() / 1000;
  return low > high ? null : (low: low, high: high);
}

String? targetIssue(
  List<double> q,
  Map<String, dynamic> config, {
  String label = '复位角',
}) {
  if (sixAngles(q) == null) return '需要六个有效复位角';
  final issues = <String>[];
  for (int i = 0; i < 6; i++) {
    final pair = targetRange(i, config);
    if (pair == null) {
      issues.add('J${i + 1} 限位内没有可用目标');
    } else if (q[i] < pair.low || q[i] > pair.high) {
      issues.add(
        'J${i + 1} $label ${q[i].toStringAsFixed(3)}° 超出目标范围 '
        '${pair.low.toStringAsFixed(3)}° 至 ${pair.high.toStringAsFixed(3)}°',
      );
    }
  }
  return issues.isEmpty ? null : issues.join('，');
}

List<String> invalidHomeAxes(Map<String, dynamic> config) {
  final flags = config['home_valid'];
  return [
    for (int i = 0; i < 6; i++)
      if (flags is! List || flags.length != 6 || flags[i] != true) 'J${i + 1}',
  ];
}

List<String> outsideAxes(List<double> q, Map<String, dynamic> config) {
  final limits = config['limits_deg'];
  if (limits is! List || limits.length != 6) return [];
  final axes = <String>[];
  for (int i = 0; i < 6; i++) {
    final pair = degreeRange(limits[i]);
    if (pair != null && (q[i] < pair.low || q[i] > pair.high)) {
      axes.add('J${i + 1}');
    }
  }
  return axes;
}

class HomeBackup {
  const HomeBackup(this.serial, this.station, this.angles);

  final String serial;
  final String station;
  final List<double> angles;

  static HomeBackup? read(String? root) {
    if (root == null) return null;
    try {
      final data = jsonDecode(
        File('$root/MCUMain/config/home.json').readAsStringSync(),
      );
      if (data is! Map || data['schema'] != 1) return null;
      final q = sixAngles(data['q_deg']);
      final serial = data['serial'];
      final station = data['zone_revision'];
      if (q == null ||
          serial is! String ||
          !RegExp(r'^[A-Za-z0-9]+$').hasMatch(serial) ||
          station is! String ||
          station.isEmpty) {
        return null;
      }
      return HomeBackup(serial, station, q);
    } catch (_) {
      return null;
    }
  }

  bool matches(String path, Object? revision) {
    if (revision != station) return false;
    final byId =
        '/dev/serial/by-id/usb-MCU_Main_MicroPivot-M6_Joint_Control_$serial-if02';
    if (path == byId) return true;
    try {
      return File(path).resolveSymbolicLinksSync() ==
          File(byId).resolveSymbolicLinksSync();
    } on FileSystemException {
      return false;
    }
  }
}

typedef HomeLeg = ({List<double> target, int ms});
typedef HomePlanner =
    Future<List<HomeLeg>> Function(Map<String, dynamic> request);

/// Uses the project's existing MuJoCo, keep-out and independent drive checks.
/// The planner receives a snapshot only. Flutter retains sole ownership of USB.
Future<List<HomeLeg>> planHome(
  String? root,
  Map<String, dynamic> request,
) async {
  if (root == null) throw M6ProtocolError('未找到复位规划器，请检查工程目录。');
  final result =
      await Process.run(MuJoCoRenderer.pythonPath(root), [
        'tools/gui_home_plan.py',
        jsonEncode(request),
      ], workingDirectory: '$root/MCUMain').timeout(
        const Duration(seconds: 15),
        onTimeout: () => throw M6ProtocolError('本地复位规划超时。'),
      );
  if (result.exitCode != 0) {
    throw M6ProtocolError(
      '无法加载本地复位规划器，检查 MCUMain 的 Python 环境和 build/libm6.so。',
    );
  }
  final reply = jsonDecode(result.stdout as String);
  if (reply is! Map || reply['legs'] is! List) {
    throw M6ProtocolError(
      reply is Map ? '${reply["error"] ?? "缺少复位路径"}' : '本地规划响应无效',
    );
  }
  return [
    for (final row in reply['legs'])
      (target: sixAngles(row['q_deg']) ?? <double>[], ms: row['ms'] as int),
  ];
}
