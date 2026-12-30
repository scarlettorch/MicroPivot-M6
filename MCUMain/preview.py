"""Capture the local read-only mirror, then rehearse a 5 mm lift offline."""

import json
import math
from pathlib import Path
import time
from urllib.request import urlopen

import numpy as np

from m6 import Twin


def capture():
    # Fixed read-only route. No USB, shell command or serial forwarding.
    samples = []
    for _ in range(12):
        with urlopen("http://127.0.0.1:8766/state", timeout=4) as reply:
            s = json.load(reply)
        if not s.get("ok") or s.get("source") != "can_readonly" or s["drive_state"] != [0] * 6:
            raise ValueError("Expected all six drives disabled")
        if samples and any(s.get(k) != samples[0].get(k) for k in ("tool", "tool_mm")):
            raise ValueError("Tool changed during capture")
        samples.append(s)
        time.sleep(0.05)
    if max(np.ptp([s["q_deg"] for s in samples], axis=0)) > 0.15:
        raise ValueError("Pose changed during capture")
    return samples[-1]


def rehearse(snapshot):
    # Initial conditions are assigned before the first feedback tick.
    sim = Twin(initial=snapshot)
    start = sim.command("state")
    if math.dist(start["tcp"][:3], snapshot["tcp"][:3]) > 0.01:
        raise ValueError("Snapshot does not match the local model")
    goal = list(start["tcp"][:3])
    goal[2] += 5
    plan = sim.command("movel " + " ".join(map(str, goal)) + " 3")
    if not plan["ok"]:
        raise ValueError(plan)
    history = []
    for tick in range(1100):
        sim.tick()
        state = sim.command("state")
        if state["mode"] == "fault":
            raise ValueError(state)
        history.append(
            dict(t=(tick + 1) / 200, tcp=state["tcp"], q_deg=state["q_deg"], contacts=sim.data.ncon)
        )
        if state["mode"] == "idle":
            break
    else:
        raise ValueError("Did not settle")
    return dict(
        source="offline_mujoco",
        tool_mm=start["tool_mm"],
        tool=start["tool"],
        start=start["tcp"],
        goal_mm=goal,
        end=state["tcp"],
        end_error_mm=math.dist(goal, state["tcp"][:3]),
        max_lateral_mm=max(math.dist(goal[:2], f["tcp"][:2]) for f in history),
        max_contacts=max(f["contacts"] for f in history),
        samples=history,
    )


if __name__ == "__main__":
    out = Path(__file__).parent / "build/readings"
    out.mkdir(parents=True, exist_ok=True)
    snapshot = capture()
    result = rehearse(snapshot)
    (out / "supported.json").write_text(json.dumps(snapshot, indent=2))
    (out / "lift.json").write_text(json.dumps(result, indent=2))
    print(json.dumps({k: v for k, v in result.items() if k != "samples"}, indent=2))
