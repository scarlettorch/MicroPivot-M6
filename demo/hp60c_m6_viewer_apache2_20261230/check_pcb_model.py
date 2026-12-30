#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Verify the packaged PCB model and exact class order without RKNN installed."""
import hashlib
import argparse
import json
from pathlib import Path


def main():
    root = Path(__file__).resolve().parent / "model"
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest',type=Path,default=root/'pcb_model.json')
    args=parser.parse_args()
    root=args.manifest.resolve().parent
    manifest = json.loads(args.manifest.read_text())
    model = root / manifest["model"]
    labels = (root / manifest["labels"]).read_text().splitlines()
    if labels != manifest["classes"]:
        raise SystemExit("PCB labels/order differ from the trained model manifest")
    if hashlib.sha256(model.read_bytes()).hexdigest() != manifest["sha256"]:
        raise SystemExit("PCB model checksum mismatch; copy model and labels from one artifact")
    print(f"PCB model: PASS ({manifest['target']}, {len(labels)} classes, SHA256 verified)")


if __name__ == "__main__":
    main()
