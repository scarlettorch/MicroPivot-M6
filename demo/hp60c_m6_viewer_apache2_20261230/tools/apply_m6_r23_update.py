#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Apply an r23 host update to an existing board installation; no MCU writes."""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--app-dir',type=Path,default=Path(__file__).resolve().parents[1])
    parser.add_argument('--config',type=Path,default=Path('/etc/hp60c-m6/config.json'))
    parser.add_argument('--start',action='store_true',help='Start application after update; default leaves it stopped')
    parser.add_argument('--real-device',action='store_true',help='Replace virtual PTY selection with real M6 if02 discovery')
    args=parser.parse_args()
    source=Path(__file__).resolve().parents[1]
    manifest_path=source/'r23_update_manifest.json'
    if os.geteuid()!=0:parser.error('run as root on the RK3576 board')
    if not manifest_path.is_file():parser.error('use this installer from the unpacked r23 update bundle')
    manifest=json.loads(manifest_path.read_text())
    for name,digest in manifest['files'].items():
        p=source/name
        if Path(name).is_absolute() or not p.resolve().is_relative_to(source):
            raise ValueError('invalid update path')
        if hashlib.sha256(p.read_bytes()).hexdigest()!=digest:
            raise ValueError('update checksum mismatch: '+name)
    if not (args.app_dir/'hp60c_live_view.py').is_file() or not args.config.is_file():
        parser.error('existing viewer deployment and runtime config are required')
    if args.app_dir.resolve()==source:parser.error('unpack update outside the installed application')
    cfg=json.loads(args.config.read_text())
    subprocess.run(['systemctl','stop','hp60c-m6.service'],check=True)
    backup=args.app_dir.parent/('before_r23_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.tar.gz')
    paths=[args.app_dir.resolve(),args.config.resolve()]
    service=Path('/etc/systemd/system/hp60c-m6.service')
    if service.exists():paths.append(service)
    subprocess.run(['tar','-czf',str(backup),'-C','/',*[str(p).lstrip('/') for p in paths]],check=True)
    ownership=args.app_dir.stat()
    for name in manifest['files']:
        target=args.app_dir/name;target.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(source/name,target)
        os.chown(target,ownership.st_uid,ownership.st_gid)
    cfg['home_source']='mcu'
    cfg['home_q_deg']=None
    if args.real_device:
        cfg['serial'].update(device=None,interface='if02',protocol='desk-v1')
    temporary=args.config.with_name(args.config.name+'.r23-new')
    temporary.write_text(json.dumps(cfg,ensure_ascii=False,indent=2)+'\n')
    original=args.config.stat()
    os.chmod(temporary,original.st_mode&0o777)
    os.chown(temporary,original.st_uid,original.st_gid)
    temporary.replace(args.config)
    os.sync()
    print('Previous deployment backup:',backup)
    print('Updated host code; MCU Flash home/limits/tools were not written.')
    print('Current serial device:',cfg['serial'].get('device') or 'real M6 if02 discovery')
    if args.start:
        subprocess.run(['systemctl','start','hp60c-m6.service'],check=True)
        print('hp60c-m6.service started')
    else:
        print('hp60c-m6.service left stopped; start explicitly when ready')


if __name__=='__main__':
    main()
