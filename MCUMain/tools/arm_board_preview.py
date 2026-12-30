"""只读核对 40 mm、40° 往返的目标。主板每次按当前静止姿态求解，不执行运动。"""

import argparse
from contextlib import closing
from datetime import datetime
import json
import math
from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from arm_review import ReadOnly, reach_bound, sample
from commission import WRIST_DEVICE, require
from j6_panel import Workcell
from m6 import ROOT, USB
from tools.trip_compare import goals
from verify_arm import _plan, _span
from wrist_trace import terminal


def read(port, cell):
    ro = ReadOnly(port)
    info, result = terminal(ro)
    require(result["reason"] == "complete" and result["disabled"] is True,
            "主控没有可复核的正常停机结果")
    seed = sample(ro, cell)
    state = seed["state"]
    evidence, plans = [], {}
    for key, target in goals(state["tcp"]).items():
        cell.check()
        # Each board query starts at the static real arm. Only the endpoint IK
        # is compared with subsequent legs of the separate chained simulation.
        offset = target[2] - state["tcp"][2]
        row = _plan(ro, state, offset, evidence, cell.checker, cell.config,
                    rpy_deg=target[3:], xy_mm=target[:2])
        row.update(reach=reach_bound(target), goal=target)
        plans[key] = row
    after = sample(ro, cell)
    _span([state["q_deg"], after["state"]["q_deg"]])
    _span([[math.degrees(a["pm_rad"]) for a in scan["axes"]] for scan in (seed, after)])
    cell.check()
    require(terminal(ro) == (info, result) and not port.port.in_waiting, "主控阶段改变")
    return dict(actuation=False, motion_permitted=False, info=info, result=result,
                zone_revision=cell.config["revision"], scans=[seed, after],
                independent_previews=plans, evidence=evidence)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    cell = Workcell()
    usb = USB(str(WRIST_DEVICE))
    with closing(usb.port):
        report = read(usb, cell)
    dest = ROOT / "build/readings" / datetime.now().strftime("arm-preview-%Y%m%d-%H%M%S-%f.json")
    with dest.open("x", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, allow_nan=False, indent=2)
    print(dest)
    for name, row in report["independent_previews"].items():
        print(name, row["solutions"], row["error"], row["zone_check"], row["reach"])
    print("仅验证独立目标，前后复读六轴均失能。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
