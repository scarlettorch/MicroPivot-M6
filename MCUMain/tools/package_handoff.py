#!/usr/bin/env python3
"""Create an offline handoff from the working tree. Never access a device."""
import argparse
import hashlib
from pathlib import Path
import zipfile

ROOT = Path(__file__).resolve().parents[2]
WORKSPACE = ROOT.parent
IGNORE = {'.git', '.venv', '.idea', '.dart_tool', '.flutter-plugins-dependencies',
          '.ruff_cache', '.pytest_cache', '__pycache__', 'ephemeral', 'coverage',
          'build', 'node_modules', '.DS_Store', '.vscode', 'local', '.cache',
          '.mypy_cache', '.coverage', '.tox', '.venv-test', 'venv'}
DEPS = (
    'digital_twin/c_kinematics/src/arm_kinematics.c',
    'digital_twin/c_kinematics/include/arm_kinematics.h',
    'VectorSpin/src/damiao_protocol.c', 'VectorSpin/src/damiao_protocol.h',
    'mcu_base_app/Kconfig', 'mcu_base_app/src', 'mcu_base_app/VERSION',
    'mcu_comm/zephyr/module.yml', 'mcu_comm/lib',
    'mcu_ota/zephyr/module.yml', 'mcu_ota/lib', 'mcu_ota/host/ota20.py',
    'mcu_ota/host/requirements.txt', 'mcu_main/src/usb_shell_demo.c',
    'mcu_main/boards/fk723m1_zgt6.overlay',
)
BOARD = 'boards/fanke/fk723m1_zgt6'
TOP = 'MicroPivot-M6-r25'
PROJECT = Path('MicroPivot-M6')


def collect(path, dest, files):
    if path.is_symlink():
        raise ValueError(f'Unexpected symbolic link {path}')
    if path.is_dir():
        for f in sorted(path.iterdir()):
            if f.name in IGNORE or f.name.startswith(('build-', 'cmake-build-')):
                continue
            collect(f, dest / f.name, files)
        return
    if path.suffix.lower() in {'.pyc', '.pyo', '.iml', '.bak', '.tmp', '.swp',
                               '.log', '.zip', '.o', '.so', '.a', '.elf', '.bin'}:
        return
    if path.suffix.lower() in {'.key', '.pem', '.p12', '.pfx', '.jks'} or path.name.startswith('.env'):
        raise ValueError(f'Unexpected local secret file {path}')
    if not path.is_file() or dest in files:
        raise ValueError(path)
    files[dest] = path


def software():
    files = {}
    for name in ['README.md', 'run_gui.sh', 'GUI', 'protocol', 'MCUMain']:
        collect(ROOT / name, PROJECT / name, files)
    for name in list(files):
        if name.is_relative_to(PROJECT / 'MCUMain/config') and name.name not in {
                'home.json', 'workcell.json', 'desk_level_50.json', 'desk-points-r25.json'}:
            del files[name]
    for name in DEPS:
        collect(WORKSPACE / name, Path(name), files)
    source = WORKSPACE / 'zephyr'
    if not (source / BOARD).is_dir():
        source = WORKSPACE / 'board-support'
    for name in (BOARD, 'LICENSE'):
        collect(source / name, Path('board-support') / name, files)
    return files


def designs():
    files = {}
    for folder, suffixes in [('step', {'.step', '.stp'}), ('hw', {'.epro2'})]:
        paths = [p for p in (ROOT / folder).iterdir() if p.suffix.lower() in suffixes]
        if not paths:
            raise ValueError(f'No design files found in {folder}')
        for path in paths:
            collect(path, PROJECT / folder / path.name, files)
    return files


def main(output, cad):
    files = designs() if cad else software()
    manifest = 'CAD-SHA256SUMS' if cad else 'SHA256SUMS'
    with zipfile.ZipFile(output, 'x', compression=zipfile.ZIP_DEFLATED, compresslevel=6) as z:
        hashes = []
        if not cad:
            intro = ('# MicroPivot M6 r25\n\n'
                     '请保留解压后的同级目录结构。先读 [工程说明](MicroPivot-M6/README.md)。\n\n'
                     '在此目录运行 `sha256sum -c SHA256SUMS` 可以校验工程文件。'
                     '软件包已包含编译所需的项目源码和 MuJoCo 网格。'
                     '原始 STEP 和电路板设计另附在设计资料包中。\n').encode()
            z.writestr(f'{TOP}/README.md', intro)
            hashes.append(f'{hashlib.sha256(intro).hexdigest()}  README.md\n')
        for name, path in sorted(files.items()):
            payload = path.read_bytes()
            if b'-----BEGIN ' in payload and b'PRIVATE KEY' + b'-----' in payload:
                raise ValueError(path)
            info = zipfile.ZipInfo.from_file(path, f'{TOP}/{name}')
            z.writestr(info, payload, compress_type=zipfile.ZIP_DEFLATED, compresslevel=6)
            hashes.append(f'{hashlib.sha256(payload).hexdigest()}  {name}\n')
        z.writestr(f'{TOP}/{manifest}', ''.join(hashes))
    print(output, len(files), 'files')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cad', action='store_true', help='Only package STEP and PCB designs')
    parser.add_argument('output', type=Path, help='New ZIP file to create')
    args = parser.parse_args()
    main(args.output, args.cad)

