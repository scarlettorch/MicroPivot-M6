#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Check capture processes plus HP60C V4L2 and USB file handles, without opening it."""
import glob,json,os
from pathlib import Path
camera_usb=[];nodes=[]
for dev in Path('/sys/bus/usb/devices').glob('*'):
    try:
        if (dev/'idVendor').read_text().strip()=='3482' and (dev/'idProduct').read_text().strip()=='6723':
            camera_usb.append(dev.resolve());nodes.append('/dev/bus/usb/%03d/%03d'%(int((dev/'busnum').read_text()),int((dev/'devnum').read_text())))
    except (OSError,ValueError):pass
for v in Path('/sys/class/video4linux').glob('*'):
    target=(v/'device').resolve()
    if any(usb in target.parents or usb==target for usb in camera_usb):nodes.append('/dev/'+v.name)
owners=[];programs=[];errors=[]
for proc in Path('/proc').glob('[0-9]*'):
    try:
        command=(proc/'cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace')
        if int(proc.name) not in (os.getpid(),os.getppid()) and any(x in command for x in
                ('hp60c_live_view.py','hp60c_sdk_bridge','hp60c_dataset_recorder.py','midas_inference.py --worker','hp60c_efficienttam_worker.py','yolo11_rknn_worker --model')):
            # Shell command text may contain a probe invocation; inspect argv[0].
            argv0=command.split(' ',1)[0]
            if not argv0.endswith(('bash','sh','adb','timeout')):programs.append(dict(pid=int(proc.name),command=command))
        for fd in (proc/'fd').iterdir():
            try:
                target=os.readlink(fd)
                if target in nodes:owners.append(dict(pid=int(proc.name),node=target,command=command))
            except FileNotFoundError:pass
    except FileNotFoundError:pass
    except PermissionError:errors.append(proc.name)
report=dict(camera_present=bool(camera_usb),nodes=nodes,device_owners=owners,capture_programs=programs,unreadable_processes=errors,
    closed=not owners and not programs and not errors)
print(json.dumps(report,indent=2))
raise SystemExit(0 if report['closed'] else 1)
