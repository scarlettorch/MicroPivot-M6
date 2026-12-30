import 'dart:async';
import 'dart:convert';
import 'dart:io';
import 'dart:typed_data';

class MuJoCoRendererException implements Exception {
  MuJoCoRendererException(this.message);
  final String message;

  @override
  String toString() => message;
}

/// Persistent bridge to the project's Python MuJoCo renderer.
///
/// MuJoCo stays outside the Flutter process. This avoids coupling the GUI's
/// native event loop to the OpenGL runtime and lets the same MJCF and meshes be
/// used by the existing offline tools.
class MuJoCoRenderer {
  MuJoCoRenderer._(this._process, this.modelPath);

  final Process _process;
  final String modelPath;
  final Map<int, Completer<Uint8List>> _pending = <int, Completer<Uint8List>>{};
  final Map<int, Completer<List<List<double>>>> _pendingIk =
      <int, Completer<List<List<double>>>>{};
  int _requestId = 0;
  bool _closed = false;

  static Future<MuJoCoRenderer> start() async {
    final root = projectRoot();
    if (root == null) {
      throw MuJoCoRendererException('未找到 MicroPivot-M6 工程目录');
    }
    final model = File('$root/MCUMain/model/m6.xml');
    final script = File('$root/MCUMain/tools/gui_mujoco_renderer.py');
    if (!model.existsSync() || !script.existsSync()) {
      throw MuJoCoRendererException('未找到 MCUMain/model/m6.xml');
    }
    final python = pythonPath(root);
    final process = await Process.start(
      python,
      <String>[
        script.path,
        '--model',
        model.path,
        '--width',
        '620',
        '--height',
        '460',
      ],
      workingDirectory: root,
      environment: <String, String>{
        ...Platform.environment,
        'PYTHONUNBUFFERED': '1',
      },
    );
    final bridge = MuJoCoRenderer._(process, model.path);
    final ready = Completer<void>();
    process.stdout
        .transform(utf8.decoder)
        .transform(const LineSplitter())
        .listen((line) => bridge._onLine(line, ready));
    process.stderr.transform(utf8.decoder).listen((_) {});
    process.exitCode.then((code) {
      if (!ready.isCompleted) {
        ready.completeError(MuJoCoRendererException('MuJoCo 渲染进程退出，代码 $code'));
      }
      bridge._failPending('MuJoCo 渲染进程已退出');
    });
    try {
      await ready.future.timeout(const Duration(seconds: 8));
      return bridge;
    } catch (_) {
      await bridge.close();
      rethrow;
    }
  }

  Future<Uint8List> render(List<double> angles, {List<List<double>>? path}) {
    if (_closed) {
      return Future<Uint8List>.error(MuJoCoRendererException('MuJoCo 渲染器已关闭'));
    }
    if (angles.length != 6) {
      return Future<Uint8List>.error(
        MuJoCoRendererException('MuJoCo 渲染需要六个关节角'),
      );
    }
    final id = ++_requestId;
    final waiter = Completer<Uint8List>();
    _pending[id] = waiter;
    _process.stdin.writeln(
      jsonEncode(<String, dynamic>{
        'id': id,
        'angles': angles,
        if (path != null && path.length > 1) 'path': path,
      }),
    );
    return waiter.future.timeout(
      const Duration(seconds: 8),
      onTimeout: () {
        _pending.remove(id);
        throw MuJoCoRendererException('MuJoCo 渲染超时');
      },
    );
  }

  Future<List<List<double>>> solveIk(List<double> seed, List<double> pose) {
    if (_closed) {
      return Future<List<List<double>>>.error(
        MuJoCoRendererException('MuJoCo 渲染器已关闭'),
      );
    }
    if (seed.length != 6 || pose.length != 6) {
      return Future<List<List<double>>>.error(
        MuJoCoRendererException('IK 需要六个关节角和六个位姿参数'),
      );
    }
    final id = ++_requestId;
    final waiter = Completer<List<List<double>>>();
    _pendingIk[id] = waiter;
    _process.stdin.writeln(
      jsonEncode(<String, dynamic>{
        'id': id,
        'op': 'ik',
        'seed': seed,
        'pose': pose,
      }),
    );
    return waiter.future.timeout(
      const Duration(seconds: 8),
      onTimeout: () {
        _pendingIk.remove(id);
        throw MuJoCoRendererException('IK 计算超时');
      },
    );
  }

  Future<void> close() async {
    if (_closed) return;
    _closed = true;
    _failPending('MuJoCo 渲染器已关闭');
    _process.kill(ProcessSignal.sigterm);
    await _process.exitCode.timeout(
      const Duration(seconds: 1),
      onTimeout: () => -1,
    );
  }

  void _onLine(String line, Completer<void>? ready) {
    try {
      final value = jsonDecode(line);
      if (value is! Map) return;
      final map = Map<String, dynamic>.from(value);
      if (map['ready'] == true) {
        if (ready != null && !ready.isCompleted) ready.complete();
        return;
      }
      final id = map['id'];
      if (id is! int) return;
      final ikWaiter = _pendingIk.remove(id);
      if (ikWaiter != null) {
        final solutions = map['solutions'];
        if (solutions is List) {
          ikWaiter.complete(
            solutions
                .whereType<List>()
                .map(
                  (row) =>
                      row.map((value) => (value as num).toDouble()).toList(),
                )
                .toList(),
          );
        } else {
          ikWaiter.completeError(
            MuJoCoRendererException('${map['error'] ?? 'IK 失败'}'),
          );
        }
        return;
      }
      final waiter = _pending.remove(id);
      if (waiter == null || waiter.isCompleted) return;
      final encoded = map['png'];
      if (encoded is String) {
        waiter.complete(base64Decode(encoded));
      } else {
        waiter.completeError(
          MuJoCoRendererException('${map['error'] ?? '渲染失败'}'),
        );
      }
    } catch (error) {
      if (ready != null && !ready.isCompleted) ready.completeError(error);
    }
  }

  void _failPending(String message) {
    final error = MuJoCoRendererException(message);
    for (final waiter in _pending.values) {
      if (!waiter.isCompleted) waiter.completeError(error);
    }
    _pending.clear();
    for (final waiter in _pendingIk.values) {
      if (!waiter.isCompleted) waiter.completeError(error);
    }
    _pendingIk.clear();
  }

  static String pythonPath(String root) {
    final candidates = <String>[
      Platform.environment['M6_PYTHON'] ?? '',
      '$root/MCUMain/.venv/bin/python',
      '$root/MCUMain/.venv/bin/python3',
      'python3',
    ];
    for (final candidate in candidates) {
      if (candidate.isNotEmpty &&
          (candidate == 'python3' || File(candidate).existsSync())) {
        return candidate;
      }
    }
    return 'python3';
  }

  static String? projectRoot() {
    final candidates = <Directory>[Directory.current];
    var directory = File(Platform.resolvedExecutable).parent;
    for (var i = 0; i < 10; i++) {
      candidates.add(directory);
      if (directory.parent.path == directory.path) break;
      directory = directory.parent;
    }
    for (final candidate in candidates) {
      final model = File('${candidate.path}/MCUMain/model/m6.xml');
      if (model.existsSync()) return candidate.path;
      final parentModel = File('${candidate.path}/../MCUMain/model/m6.xml');
      if (parentModel.existsSync()) return candidate.parent.path;
    }
    return null;
  }
}
