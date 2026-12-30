import 'dart:typed_data';

import 'package:flutter/material.dart';

import 'joint_home.dart';
import 'mujoco_renderer.dart';

/// Edits a private snapshot. Closing the dialog cannot modify drive targets,
/// the on-disk backup or controller settings.
class HomeEditor extends StatefulWidget {
  const HomeEditor({
    super.key,
    required this.config,
    required this.measured,
    required this.typed,
    required this.backup,
    required this.renderer,
  });
  final Map<String, dynamic> config;
  final List<double> measured;
  final List<double>? typed;
  final HomeBackup? backup;
  final MuJoCoRenderer? renderer;

  @override
  State<HomeEditor> createState() => _HomeEditorState();
}

class _HomeEditorState extends State<HomeEditor> {
  late final List<TextEditingController> _fields;
  late final List<DegreeRange?> _ranges;
  late String _source;
  int _revision = 0;
  Uint8List? _preview;
  String? _error;
  bool _loading = false;
  List<double>? get _values =>
      sixAngles([for (final c in _fields) double.tryParse(c.text.trim())]);

  @override
  void initState() {
    super.initState();
    _ranges = [for (int i = 0; i < 6; i++) targetRange(i, widget.config)];
    final saved = sixAngles(widget.config['home_deg']);
    final valid = widget.config['home_valid'];
    final backup = widget.backup?.angles;
    _fields = List.generate(6, (i) {
      final value =
          valid is List &&
              valid.length == 6 &&
              valid[i] == true &&
              saved != null
          ? saved[i]
          : backup?[i];
      return TextEditingController(text: value?.toStringAsFixed(3) ?? '');
    });
    _source = flashHome(widget.config) != null
        ? 'MCU 已保存姿态'
        : (backup == null ? '无效轴需填写' : '已从本机记录补入缺失轴，请核对');
  }

  @override
  void dispose() {
    for (final c in _fields) {
      c.dispose();
    }
    super.dispose();
  }

  void _edit(String source, [List<double>? q]) {
    setState(() {
      if (q != null) {
        for (int i = 0; i < 6; i++) {
          _fields[i].text = q[i].toStringAsFixed(3);
        }
      }
      _source = source;
      _preview = null;
      _error = null;
      _loading = false;
      _revision++;
    });
  }

  Future<void> _render(List<double> q) async {
    final version = ++_revision;
    setState(() {
      _loading = true;
      _error = null;
    });
    try {
      final image = await widget.renderer!.render(q);
      if (mounted && version == _revision) {
        setState(() {
          _preview = image;
        });
      }
    } catch (e) {
      if (mounted && version == _revision) {
        setState(() {
          _error = e.toString();
        });
      }
    } finally {
      if (mounted && version == _revision) {
        setState(() {
          _loading = false;
        });
      }
    }
  }

  Widget _row(int i) {
    final bounds = _ranges[i];
    final v = double.tryParse(_fields[i].text.trim());
    final ok =
        bounds != null &&
        v != null &&
        v.isFinite &&
        v >= bounds.low &&
        v <= bounds.high;
    return Padding(
      padding: const EdgeInsets.symmetric(vertical: 4),
      child: Row(
        children: [
          SizedBox(
            width: 34,
            child: Text(
              'J${i + 1}',
              style: TextStyle(
                fontWeight: FontWeight.w600,
                color: ok
                    ? Theme.of(context).colorScheme.primary
                    : Theme.of(context).colorScheme.error,
              ),
            ),
          ),
          SizedBox(
            width: 92,
            child: Text(widget.measured[i].toStringAsFixed(2)),
          ),
          Expanded(
            child: TextField(
              key: ValueKey('home-angle-${i + 1}'),
              controller: _fields[i],
              keyboardType: const TextInputType.numberWithOptions(
                signed: true,
                decimal: true,
              ),
              onChanged: (_) => _edit('手动编辑'),
              decoration: InputDecoration(
                isDense: true,
                suffixText: '°',
                hintText: '必填',
                suffixIcon: ok
                    ? null
                    : const Icon(
                        Icons.warning_amber_rounded,
                        size: 18,
                        color: Colors.orange,
                      ),
              ),
            ),
          ),
          const SizedBox(width: 10),
          SizedBox(
            width: 178,
            child: Text(
              bounds == null
                  ? '无可用目标'
                  : '${bounds.low.toStringAsFixed(3)} ～ ${bounds.high.toStringAsFixed(3)}',
              style: TextStyle(
                fontSize: 12,
                color: ok ? null : Theme.of(context).colorScheme.error,
              ),
            ),
          ),
        ],
      ),
    );
  }

  @override
  Widget build(BuildContext context) {
    final q = _values;
    final canSave = q != null && targetIssue(q, widget.config) == null;
    return AlertDialog(
      title: const Text('设置复位姿态'),
      content: SizedBox(
        width: 546,
        child: SingleChildScrollView(
          child: Column(
            mainAxisSize: MainAxisSize.min,
            crossAxisAlignment: CrossAxisAlignment.start,
            children: [
              const Text(
                '设置六轴绝对角度。预览和保存都不会驱动电机。',
                style: TextStyle(fontSize: 13),
              ),
              Wrap(
                spacing: 8,
                children: [
                  TextButton(
                    onPressed: () => _edit('当前实测角快照', widget.measured),
                    child: const Text('填入实测角'),
                  ),
                  TextButton(
                    onPressed: widget.typed == null
                        ? null
                        : () => _edit('关节目标', widget.typed),
                    child: const Text('填入关节目标'),
                  ),
                  if (widget.backup != null)
                    TextButton(
                      onPressed: () => _edit('本机记录', widget.backup!.angles),
                      child: const Text('填入本机记录'),
                    ),
                ],
              ),
              Text(_source, style: const TextStyle(fontSize: 12)),
              const Divider(),
              const Row(
                children: [
                  SizedBox(width: 34, child: Text('轴')),
                  SizedBox(width: 92, child: Text('实测 °')),
                  Expanded(child: Text('复位角 °')),
                  SizedBox(width: 178, child: Text('可保存范围 °')),
                ],
              ),
              for (int i = 0; i < 6; i++) _row(i),
              if (!canSave)
                const Text(
                  '请修正标记的角度。范围来自主控返回的可用目标角。',
                  style: TextStyle(fontSize: 12, color: Colors.orange),
                ),
              if (_error != null) Text(_error!),
              if (_preview != null) ...[
                Center(child: Image.memory(_preview!, height: 175)),
                const Text(
                  '仅预览目标姿态，实际路径在复位时规划。',
                  style: TextStyle(fontSize: 12),
                ),
              ],
            ],
          ),
        ),
      ),
      actions: [
        TextButton(
          onPressed: () => Navigator.pop(context),
          child: const Text('取消'),
        ),
        OutlinedButton(
          onPressed: canSave && widget.renderer != null && !_loading
              ? () => _render(q)
              : null,
          child: Text(_loading ? '渲染中…' : '预览姿态'),
        ),
        FilledButton(
          onPressed: canSave ? () => Navigator.pop(context, q) : null,
          child: const Text('核对并保存'),
        ),
      ],
    );
  }
}
