#!/usr/bin/env python3
"""Save the current disabled pose as the desk home reference (native protocol).

The current arm is treated as a fresh reference only when the controller is
locked, all six drives are disabled, the output encoders are continuously
quiet and the live pose stays within 0.1 degrees.  The previous home file is
backed up beside ``config/home.json`` before the atomic replacement.
"""

import argparse
import json
from datetime import datetime
from pathlib import Path
import statistics
import time

from jog import require
from model.generate import LIMIT_DEG

import desk_run


def wait_quiet(client, timeout_s=15.0):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        state = client.state()
        require(
            not state["enabled"]
            and state["mode"] == "LOCKED"
            and state["fault"] is None
            and state["drive_state"] == [0] * 6
            and not state["aux"]
            and not state["aux_latched"]
            and not state["desk_inhibit"]
            and state["watchdog_ok_mask"] == 63
            and state["timeout_ticks"] == [2000] * 6
            and all(abs(v) <= 0.05 for v in state["velocity_rad_s"]),
            state,
        )
        if state["stop_state"] == "observed_still" and state["quiet_ms"] >= 3000:
            return state
        time.sleep(0.1)
    raise TimeoutError("主控未在限定时间内确认连续停稳")


def save_home(client, path=None):
    path = desk_run.HOME if path is None else Path(path)
    wait_quiet(client)
    samples = []
    for index in range(13):
        if index:
            time.sleep(0.035)
        state = client.state()
        require(
            not state["enabled"]
            and state["drive_state"] == [0] * 6
            and state["fault"] is None
            and not state["aux_latched"]
            and state["stop_state"] == "observed_still"
            and state["quiet_ms"] >= 3000
            and all(abs(v) <= 0.05 for v in state["velocity_rad_s"]),
            state,
        )
        samples.append([float(v) for v in state["q_deg"]])
    span = [round(max(v) - min(v), 5) for v in zip(*samples)]
    require(max(span) < 0.1, f"采样期间角度变化超过 0.1°: {span}")
    record = {
        "schema": 1,
        "serial": "30313939303551100018000F",
        "captured_at": datetime.now().astimezone().isoformat(),
        "zone_revision": client.profile["station"],
        "q_deg": [statistics.median(v) for v in zip(*samples)],
        "span_deg": span,
        "samples": len(samples),
        "source": "signed_xout",
        "limit_deg": list(LIMIT_DEG),
    }
    previous = None
    if path.exists():
        previous = path.with_name(f"home-{time.time_ns()}.json")
        with previous.open("xb") as backup:
            backup.write(path.read_bytes())
    temporary = path.with_name(f".home-{time.time_ns()}.json")
    temporary.write_text(
        json.dumps(record, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    temporary.replace(path)
    return {"saved": str(path), "backup": str(previous) if previous else None,
            "q_deg": record["q_deg"], "span_deg": span}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--path", type=Path, help="目标 home.json，默认 config/home.json")
    args = parser.parse_args()
    client = desk_run.connect()
    try:
        require(getattr(client, "native", False) is True, "需要 if02 原生控制协议")
        client.hello()
        result = save_home(client, args.path)
        print(json.dumps(result, ensure_ascii=False, indent=2))
    finally:
        client.port.close()


if __name__ == "__main__":
    main()
