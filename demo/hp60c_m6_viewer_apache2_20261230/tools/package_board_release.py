#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Create a relocatable ARM64 source/model/offline-wheel release (no PC venvs)."""
import argparse,hashlib,io,os,tarfile
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--wheels',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
p.add_argument('--release-name',help='archive root; default is output name without .tar.gz')
a=p.parse_args();a.root=a.root.resolve();a.output=a.output.resolve();a.output.parent.mkdir(parents=True,exist_ok=True)
release=a.release_name or a.output.name.removesuffix('.tar.gz')
if release in ('','.','..') or Path(release).name!=release:raise ValueError('invalid release directory name')
entries=[]
sources=[(a.root/'hp60c_viewer',Path('hp60c_viewer')),
    (a.root/'efficienttam_runtime/EfficientTAM',Path('efficienttam_runtime/EfficientTAM')),
    (a.root/'efficienttam_runtime/efficienttam_ti_512x512.pt',Path('efficienttam_runtime/efficienttam_ti_512x512.pt')),
    (a.root/'midas_runtime/model-small.onnx',Path('midas_runtime/model-small.onnx')),
    (a.root/'midas_runtime/LICENSE',Path('midas_runtime/LICENSE')),
    (a.root/'HP60C_RK3576全功能NPU迁移复现.md',Path('HP60C_RK3576全功能NPU迁移复现.md')),
    (a.wheels.resolve(),Path('board_runtime_wheels'))]
camera_report=a.root/'HP60C_20261105相机实拍验收.md'
if camera_report.is_file():sources.append((camera_report,Path(camera_report.name)))
for src,dest in sources:
    if not src.exists():raise FileNotFoundError(src)
    if src.is_file():entries.append((src,dest));continue
    for base,dirs,files in os.walk(src):
        dirs[:]=[d for d in dirs if d not in ('venv','.work','.git','__pycache__','.pytest_cache')]
        for name in sorted(files):
            path=Path(base)/name;relative=dest/path.relative_to(src)
            if name in ('hp60c_sdk_bridge','yolo11_rknn_worker') or (str(relative).startswith('hp60c_viewer/model/npu_aux/') and name.endswith('.onnx')):continue
            if path.is_file() and not path.is_symlink():entries.append((path,relative))
manifest=[]
with tarfile.open(a.output,'w:gz') as tar:
    for src,dest in sorted(entries,key=lambda x:str(x[1])):
        manifest.append(hashlib.sha256(src.read_bytes()).hexdigest()+'  '+str(dest))
        tar.add(src,arcname=str(Path(release)/dest),recursive=False)
    data=('\n'.join(manifest)+'\n').encode();info=tarfile.TarInfo(release+'/SHA256SUMS');info.size=len(data);tar.addfile(info,io.BytesIO(data))
sha=hashlib.sha256(a.output.read_bytes()).hexdigest();a.output.with_suffix(a.output.suffix+'.sha256').write_text(sha+'  '+a.output.name+'\n')
print(a.output,a.output.stat().st_size,'files',len(manifest),'SHA256',sha)
