"""One-way handoff from local panel to observer. No serial or control path."""

import json
import math
import os
from pathlib import Path
import tempfile
import threading
import time


def decode(frame, trial, previous_ms):
    keys = ("us", "xout_udeg", "target_udeg", "torque_unm")
    if not isinstance(frame, dict) or any(type(frame.get(k)) is not int for k in keys):
        raise ValueError("实测快照格式无效")
    us, xout, target, torque = [frame[k] for k in keys]
    if (not 0 < us < {"hold": 300000, "jog": 800000}[trial]
            or us / 1000 <= previous_ms
            or abs(xout) > 300001 or abs(torque) > 120001
            or not -12000 <= target <= (162000 if trial == "jog" else 12000)):
        raise ValueError("实测快照时间或数值异常")
    return dict(ms=us / 1000, xout_deg=xout / 1e6,
                target_deg=target / 1e6, torque_nm=torque / 1e6)


def full_trace(report, trial, result, measured):
    """Only replace decimated samples with a matching, verified USB readback."""
    terminal = report["wrist_result"]
    if (not measured or terminal.get("trial") != trial
            or terminal.get("disabled") is not True
            or any(terminal.get(k) != v for k, v in result.items())):
        raise ValueError("试验与复读结果不一致")
    rows = []
    for i, r in enumerate(report["trace"]):
        if r["index"] != i or r["trial"] != trial or not i * 5000 <= r["t_us"] < (i+1)*5000:
            raise ValueError("试验记录不连续")
        rows.append(dict(ms=r["t_us"] / 1000, torque_nm=r["torque_nm"],
                         xout_deg=math.degrees(r["xout_rad"] - r["xout0_rad"]),
                         target_deg=math.degrees(r["target_code"] * 25 / 65535 - 12.5 - r["pm0_rad"])))
    if len(rows) != {"hold": 60, "jog": 160}[trial]:
        raise ValueError("试验记录不完整")
    by_time = {r["ms"]: r for r in rows}
    for s in measured:
        match = by_time.get(s["ms"])
        if not match or any(not abs(match[k] - s[k]) <= eps for k, eps in (
            ("xout_deg", 0.000003), ("target_deg", 0.00015), ("torque_nm", 0.000002)
        )):
            raise ValueError("逐帧记录与实测快照不一致")
    return rows


class Feed:
    """The panel only replaces an in-memory snapshot. The writer owns all I/O."""

    def __init__(self, path):
        self.path = Path(path)
        self.latest = None
        self.error = None
        self.wake = threading.Event()
        self.closing = False
        self.thread = threading.Thread(target=self.write_loop, daemon=True)
        self.thread.start()

    def update(self, trial, phase, rows, result=None, *, complete_trace=False):
        self.latest = dict(schema=1, source="wrist_trace" if complete_trace else "panel",
                           timestamp=time.time(),
                           trial=trial, phase=phase, active=phase == "active",
                           samples=tuple(rows), result=result)
        self.wake.set()

    def write_loop(self):
        last = None
        while True:
            self.wake.wait()
            self.wake.clear()
            closing = self.closing
            pending = self.latest
            if pending is not None and pending is not last:
                try:
                    self.write(pending)
                    last = pending
                except (ValueError, TypeError, OSError) as exc:
                    self.error = str(exc)
            if closing:
                break

    def write(self, data):
        self.path.parent.mkdir(exist_ok=True, parents=True)
        with tempfile.NamedTemporaryFile(mode="w", dir=self.path.parent, delete=False) as f:
            try:
                json.dump(data, f, allow_nan=False, separators=(",", ":"))
                f.close()
                os.replace(f.name, self.path)
            finally:
                Path(f.name).unlink(missing_ok=True)

    def close(self):
        self.closing = True
        self.wake.set()
        self.thread.join(timeout=1)
        if self.thread.is_alive():
            self.error = "观测快照写入超时"
