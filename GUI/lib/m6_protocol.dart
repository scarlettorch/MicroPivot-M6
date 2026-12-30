import 'dart:async';
import 'dart:convert';
import 'dart:io';
import 'dart:typed_data';

import 'package:flutter_libserialport/flutter_libserialport.dart';

const int _hostId = 0x11223344;
const int _broadcastId = 0xffffffff;
const int _command = 0x4d36;
const int _headerSize = 32;

int _crc32(Iterable<int> bytes, [int crc = 0]) {
  var value = (~crc) & 0xffffffff;
  for (final byte in bytes) {
    value ^= byte & 0xff;
    for (var bit = 0; bit < 8; bit++) {
      value = (value & 1) != 0 ? (value >> 1) ^ 0xedb88320 : value >> 1;
    }
  }
  return (~value) & 0xffffffff;
}

class M6ProtocolError implements Exception {
  M6ProtocolError(this.message, {this.code, this.detail});
  final String message;
  final String? code;
  final Object? detail;

  @override
  String toString() => message;
}

class _M6Frame {
  _M6Frame(this.type, this.source, this.destination, this.payload);
  final int type;
  final int source;
  final int destination;
  final Uint8List payload;
}

class M6ProtocolClient {
  M6ProtocolClient(this.requestedPath);

  String requestedPath;
  SerialPort? _port;
  Timer? _readTimer;
  final List<int> _buffer = <int>[];
  Completer<_M6Frame>? _discoverWaiter;
  Completer<Map<String, dynamic>>? _requestWaiter;
  String? _pendingOperation;
  bool _closing = false;
  int _deviceId = 0;
  int _sequence = 0;
  int _requestId = 0;
  String? _session;
  String? _replySession;
  Map<String, dynamic> profile = <String, dynamic>{};

  String get actualPath => _port?.name ?? _devicePath(requestedPath);
  bool get isOpen => _port?.isOpen ?? false;
  bool supports(String operation) {
    final ops = profile['ops'];
    return ops is List && ops.contains(operation);
  }

  void selectPath(String path) {
    if (isOpen) throw M6ProtocolError('请先断开当前串口');
    requestedPath = path;
  }

  static List<String> availablePorts() {
    try {
      // The MCU exposes two CDC interfaces.  if00 is the shell endpoint and
      // if02 is the binary control endpoint.  Presenting raw ttyACM aliases
      // first made the GUI select ttyACM0, which is usually the shell, and a
      // binary discovery frame then went through the wrong endpoint.
      final byIdPorts = <String>{};
      try {
        final byId = Directory('/dev/serial/by-id');
        if (byId.existsSync()) {
          byIdPorts.addAll(
            byId
                .listSync()
                .where(
                  (entry) =>
                      FileSystemEntity.typeSync(
                        entry.path,
                        followLinks: false,
                      ) ==
                      FileSystemEntityType.link,
                )
                .map((entry) => entry.path)
                .where(
                  (path) =>
                      path.contains('MicroPivot') && path.endsWith('-if00'),
                ),
          );
        }
      } catch (_) {
        // Some Linux images do not mount /dev/serial/by-id.
      }
      if (byIdPorts.isNotEmpty) return byIdPorts.toList()..sort();

      // Keep a raw-device fallback for systems without by-id.  It is only a
      // fallback because a raw name cannot distinguish the shell CDC
      // interface from the native protocol interface.
      final rawPorts = <String>{
        ...SerialPort.availablePorts.where(
          (path) =>
              path.startsWith('/dev/ttyACM') || path.startsWith('/dev/ttyUSB'),
        ),
      };
      return rawPorts.toList()..sort();
    } catch (_) {
      // The Linux runner bundles libserialport. Widget tests and source-only
      // analysis may run without the native library, so keep the manual path
      // field available instead of failing during widget construction.
      return <String>[];
    }
  }

  static String _devicePath(String path) {
    if (path.endsWith('-if00')) {
      return '${path.substring(0, path.length - 5)}-if02';
    }
    return path;
  }

  static String _resolveControlPath(String requested) {
    if (requested.endsWith('-if00')) return _devicePath(requested);
    // When a caller has retained a raw ttyACM/ttyUSB selection, prefer the
    // unique MicroPivot by-id shell link and derive its if02 control link.
    // This also repairs selections saved by older GUI versions.
    if (requested.startsWith('/dev/ttyACM') ||
        requested.startsWith('/dev/ttyUSB')) {
      final byId = availablePorts()
          .where(
            (path) => path.contains('MicroPivot') && path.endsWith('-if00'),
          )
          .toList();
      if (byId.length == 1) return _devicePath(byId.first);
    }
    return _devicePath(requested);
  }

  Future<void> connect() async {
    if (isOpen) return;
    _closing = false;
    final path = _resolveControlPath(requestedPath);
    SerialPort? port;
    var handedOff = false;
    try {
      port = SerialPort(path);
      if (!port.openReadWrite()) {
        throw M6ProtocolError('无法打开串口 $path: ${SerialPort.lastError}');
      }
      final config = port.config;
      config.baudRate = 115200;
      config.bits = 8;
      config.stopBits = 1;
      config.parity = SerialPortParity.none;
      config.setFlowControl(SerialPortFlowControl.none);
      config.dtr = SerialPortDtr.on;
      port.config = config;
      // SerialPort.config keeps ownership of this object and disposes it
      // from SerialPort.dispose().  Disposing it here would double-free the
      // native config during disconnect.
      _port = port;
      handedOff = true;
      // Do not use SerialPortReader here.  flutter_libserialport 0.5 starts
      // a native read isolate that may still dereference sp_port after the
      // Dart side closes it.  A short non-blocking poll keeps all port access
      // on this isolate and makes connect/close deterministic.
      _readTimer = Timer.periodic(
        const Duration(milliseconds: 5),
        (_) => _pollRead(),
      );
      final frame = await _discover();
      _deviceId = frame.source;
      await hello();
    } catch (_) {
      if (handedOff) {
        await close();
      } else if (port != null) {
        // Opening/configuring failed before ownership moved to _port.  Close
        // this local handle so a later connect does not inherit a live native
        // serial-port object.
        try {
          if (port.isOpen) port.close();
        } finally {
          port.dispose();
        }
      }
      rethrow;
    }
  }

  Future<void> close() async {
    if (_closing) return;
    _closing = true;
    _failPending(M6ProtocolError('连接已关闭'));
    final discover = _discoverWaiter;
    _discoverWaiter = null;
    if (discover != null && !discover.isCompleted) {
      discover.completeError(M6ProtocolError('连接已关闭'));
    }
    _readTimer?.cancel();
    _readTimer = null;
    final port = _port;
    _port = null;
    if (port != null) {
      port.close();
      port.dispose();
    }
    _session = null;
    _replySession = null;
    _deviceId = 0;
    profile = <String, dynamic>{};
    _closing = false;
  }

  void _pollRead() {
    if (_closing) return;
    final port = _port;
    if (port == null || !port.isOpen) return;
    try {
      final available = port.bytesAvailable;
      if (available <= 0) return;
      final chunk = port.read(available > 4096 ? 4096 : available);
      if (chunk.isNotEmpty) _onBytes(chunk);
    } catch (error) {
      _failPending(M6ProtocolError('串口读取失败: $error'));
    }
  }

  Future<_M6Frame> _discover() {
    if (_discoverWaiter != null) throw M6ProtocolError('正在枚举主控');
    final completer = Completer<_M6Frame>();
    _discoverWaiter = completer;
    _writeFrame(Uint8List(0), type: 3, destination: _broadcastId);
    return completer.future.timeout(
      const Duration(seconds: 3),
      onTimeout: () {
        _discoverWaiter = null;
        throw M6ProtocolError('未收到 MCU 枚举响应');
      },
    );
  }

  Future<Map<String, dynamic>> hello() async {
    final data = await _request(
      'HELLO',
      <String, dynamic>{},
      allowBeforeHello: true,
    );
    if (data['device'] != 'MicroPivot-M6' || data['source'] != 'hardware') {
      throw M6ProtocolError('主控身份不匹配');
    }
    final ops = data['ops'];
    if (ops is! List || !ops.contains('STATE')) {
      throw M6ProtocolError('主控未声明 STATE 能力');
    }
    _session = _replySession;
    profile = data;
    return data;
  }

  Future<Map<String, dynamic>> request(
    String operation, [
    Map<String, dynamic>? args,
  ]) {
    return _request(operation, args ?? <String, dynamic>{});
  }

  Future<Map<String, dynamic>> _request(
    String operation,
    Map<String, dynamic> args, {
    bool allowBeforeHello = false,
  }) {
    if (!isOpen) {
      return Future<Map<String, dynamic>>.error(M6ProtocolError('未连接 MCU'));
    }
    if (_requestWaiter != null) {
      return Future<Map<String, dynamic>>.error(M6ProtocolError('已有请求正在等待回执'));
    }
    if (!allowBeforeHello && _session == null) {
      return Future<Map<String, dynamic>>.error(M6ProtocolError('尚未完成 HELLO'));
    }
    if (!allowBeforeHello &&
        profile['ops'] is List &&
        !(profile['ops'] as List).contains(operation)) {
      return Future<Map<String, dynamic>>.error(
        M6ProtocolError('主控未声明 $operation'),
      );
    }
    _requestId = (_requestId + 1) & 0xffffffff;
    if (_requestId == 0) _requestId = 1;
    final request = <String, dynamic>{
      'v': 1,
      'id': _requestId,
      'op': operation,
      'args': args,
    };
    if (!allowBeforeHello) request['session'] = _session;
    final completer = Completer<Map<String, dynamic>>();
    _requestWaiter = completer;
    _pendingOperation = operation;
    try {
      _writeFrame(
        Uint8List.fromList(utf8.encode(jsonEncode(request))),
        type: 1,
        destination: _deviceId,
      );
    } catch (error) {
      _failPending(M6ProtocolError('发送失败: $error'));
    }
    return completer.future.timeout(
      const Duration(seconds: 4),
      onTimeout: () {
        _failPending(M6ProtocolError('$operation 等待主控回执超时'));
        throw M6ProtocolError('$operation 等待主控回执超时');
      },
    );
  }

  void _writeFrame(Uint8List payload, {required int type, int? destination}) {
    final port = _port;
    if (port == null || !port.isOpen) throw M6ProtocolError('串口未打开');
    final body = Uint8List(_headerSize + payload.length);
    final view = ByteData.sublistView(body);
    view.setUint16(0, 0x4d43, Endian.big);
    view.setUint8(2, 2);
    view.setUint8(3, type);
    view.setUint8(4, type == 1 ? 1 : 1);
    view.setUint8(5, _headerSize);
    view.setUint16(6, payload.length, Endian.big);
    view.setUint16(8, type == 1 ? _command : 0, Endian.big);
    view.setUint16(10, 0, Endian.big);
    view.setUint32(12, _hostId, Endian.big);
    view.setUint32(16, destination ?? _deviceId, Endian.big);
    _sequence = (_sequence + 1) & 0xffffffff;
    view.setUint32(20, _sequence, Endian.big);
    view.setUint32(
      24,
      DateTime.now().millisecondsSinceEpoch & 0xffffffff,
      Endian.big,
    );
    body.setRange(_headerSize, body.length, payload);
    view.setUint32(
      28,
      _crc32(<int>[...body.sublist(0, 28), ...body.sublist(32)]),
      Endian.big,
    );
    final packet = Uint8List(2 + body.length);
    final packetView = ByteData.sublistView(packet);
    packetView.setUint16(0, body.length, Endian.big);
    packet.setRange(2, packet.length, body);
    if (port.write(packet) != packet.length) {
      throw M6ProtocolError('USB 帧写入不完整');
    }
  }

  void _onBytes(Uint8List chunk) {
    _buffer.addAll(chunk);
    while (_buffer.length >= 2) {
      final size = (_buffer[0] << 8) | _buffer[1];
      if (size < _headerSize || size > _headerSize + 2048) {
        _buffer.removeAt(0);
        continue;
      }
      if (_buffer.length < size + 2) return;
      final body = Uint8List.fromList(_buffer.sublist(2, size + 2));
      _buffer.removeRange(0, size + 2);
      final view = ByteData.sublistView(body);
      final payloadLength = view.getUint16(6, Endian.big);
      if (size != _headerSize + payloadLength ||
          view.getUint16(0, Endian.big) != 0x4d43 ||
          view.getUint8(2) != 2 ||
          view.getUint32(28, Endian.big) !=
              _crc32(<int>[...body.sublist(0, 28), ...body.sublist(32)])) {
        continue;
      }
      final frame = _M6Frame(
        view.getUint8(3),
        view.getUint32(12, Endian.big),
        view.getUint32(16, Endian.big),
        Uint8List.fromList(body.sublist(32)),
      );
      if (_discoverWaiter != null && frame.type == 4) {
        final waiter = _discoverWaiter!;
        _discoverWaiter = null;
        waiter.complete(frame);
      } else if (_requestWaiter != null && frame.type == 1) {
        _handleReply(frame.payload);
      }
    }
  }

  void _handleReply(Uint8List payload) {
    final waiter = _requestWaiter;
    if (waiter == null) return;
    try {
      final decoded = jsonDecode(utf8.decode(payload));
      if (decoded is! Map) return;
      final reply = Map<String, dynamic>.from(decoded);
      if (reply['id'] != _requestId || reply['op'] != _pendingOperation) return;
      if (reply['ok'] != true) {
        throw M6ProtocolError(
          '${reply['op']} 被主控拒绝 ${reply['error'] ?? 'unknown'} ${reply['detail'] ?? ''}',
          code: reply['error']?.toString(),
          detail: reply['detail'],
        );
      }
      final data = reply['data'];
      if (data is! Map) throw M6ProtocolError('主控回包缺少 data');
      _replySession = reply['session'] as String?;
      _requestWaiter = null;
      _pendingOperation = null;
      waiter.complete(Map<String, dynamic>.from(data));
    } catch (error) {
      _failPending(
        error is M6ProtocolError ? error : M6ProtocolError('回包解析失败: $error'),
      );
    }
  }

  void _failPending(Object error) {
    final waiter = _requestWaiter;
    _requestWaiter = null;
    _pendingOperation = null;
    if (waiter != null && !waiter.isCompleted) waiter.completeError(error);
  }
}
