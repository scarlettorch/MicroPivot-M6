"""Read and review a locked, disabled M6 via the local read-only mirror."""

import argparse
import datetime as dt
import gzip
import json
from pathlib import Path
import time
from urllib.request import urlopen

import numpy as np


def check(s):
    if (
        s.get("ok") is not True
        or s.get("source") != "can_readonly"
        or s.get("mode") != "readonly"
        or s.get("estop") is not True
        or s.get("drive_state") != [0] * 6
    ):
        raise ValueError("Expected locked MCU and six disabled drives")
    if [a["id"] for a in s["axes"]] != list(range(1, 7)):
        raise ValueError("Incorrect drive IDs")
    for k in ("q_deg", "velocity_rad_s", "effort_nm", "tcp"):
        x = np.asarray(s[k], dtype=float)
        if x.shape != (6,) or not np.isfinite(x).all():
            raise ValueError(f"Invalid {k}")


def record(path, count):
    """Save each response before checking it, including the first failed sample."""
    with path.open("x") as out:
        for i in range(count):
            start = time.monotonic()
            ts = dt.datetime.now().astimezone().isoformat(timespec="milliseconds")
            try:
                with urlopen("http://127.0.0.1:8766/state", timeout=3) as response:
                    s = json.load(response)
            except (OSError, ValueError) as exc:
                s = {"ok": False, "error": str(exc)}
            elapsed = round(1000 * (time.monotonic() - start), 2)
            row = dict(n=i + 1, ts=ts, elapsed_ms=elapsed, state=s)
            print(json.dumps(row, separators=(",", ":")), file=out, flush=True)
            check(s)
            time.sleep(max(0, 0.125 - (time.monotonic() - start)))


def review(rows):
    if len(rows) < 2:
        raise ValueError("At least two samples are required")
    states = [r["state"] for r in rows]
    for n, (s, row) in enumerate(zip(states, rows), 1):
        check(s)
        if row["n"] != n:
            raise ValueError("Missing sample")
        if s["tool_mm"] != states[0]["tool_mm"] or s.get("tool") != states[0].get("tool"):
            raise ValueError("Tool length changed")
        for key in ("mode_id", "master", "timeout_ticks", "ratio"):
            if [a[key] for a in s["axes"]] != [a[key] for a in states[0]["axes"]]:
                raise ValueError(f"Drive configuration changed: {key}")
    q = np.array([s["q_deg"] for s in states])
    xyz = np.array([s["tcp"][:3] for s in states])
    ms = [r["elapsed_ms"] for r in rows]
    axes = states[0]["axes"]
    return dict(
        source="can_readonly",
        first=rows[0]["ts"],
        last=rows[-1]["ts"],
        samples=len(rows),
        all_disabled=True,
        all_locked=True,
        mode_id=[a["mode_id"] for a in axes],
        timeout_ticks=[a["timeout_ticks"] for a in axes],
        gear_ratio=[a["ratio"] for a in axes],
        tool_mm=states[0]["tool_mm"],
        q_mean_deg=q.mean(axis=0).round(5).tolist(),
        q_span_deg=np.ptp(q, axis=0).round(5).tolist(),
        xyz_mean_mm=xyz.mean(axis=0).round(5).tolist(),
        xyz_span_mm=np.ptp(xyz, axis=0).round(5).tolist(),
        peak_abs_nm=np.max(np.abs([s["effort_nm"] for s in states]), axis=0).tolist(),
        max_motor_c=np.max([[a["motor_c"] for a in s["axes"]] for s in states], axis=0).tolist(),
        max_mos_c=np.max([[a["mos_c"] for a in s["axes"]] for s in states], axis=0).tolist(),
        max_fk_error_mm=max(s["fk_error_mm"] for s in states),
        http_ms_p50_p95_max=np.percentile(ms, [50, 95, 100]).round(3).tolist(),
    )


def read_log(path):
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt", encoding="utf-8") as stream:
        return [json.loads(line) for line in stream]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--review", type=Path, help="only analyze a saved JSONL file, never query hardware")
    args = parser.parse_args()
    path = args.review
    if path is None:
        directory = Path(__file__).parent / "build/readings"
        directory.mkdir(parents=True, exist_ok=True)
        path = directory / dt.datetime.now().strftime("static-%Y%m%d-%H%M%S.jsonl")
        print(path, flush=True)
        record(path, 240)
    report = review(read_log(path))
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
