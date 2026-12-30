"""Offline review of two fixed J6 captures. No device API or frame export."""

import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / "docs"
CAPTURES = {
    "j6-held-20261223-retest.json": "e6672523aa5914d0ce4848cbaddc88001de3aa5c4c4bc7c466c134474eedc79a",
    "j6-unresolved-20261223.json": "c537bd56e26642408c572c672870139b2390809d242d531478442d3c7100f615",
}
STEP = math.degrees(25 / 65535)
HARNESS = r"""
#include "wrist_guard.h"
#include <stdio.h>

int main(void) {
    struct m6_dm_axis a = m6_dm_reference[WRIST_J6];
    a.mapping = (struct dm_limits){12.5f, 30, 10};
    a.mode = DM_MIT;
    a.timeout_ticks = 2000;
    if (WRIST_MAX_DEG != 0.15f || WRIST_JOG_MS != 800) return 1;
    const float samples[] = {PM_SAMPLES};
    for (unsigned i = 0; i < 6; ++i) {
        uint8_t data[8];
        if (!wrist_pack(&a, samples[i], false, 0, data)) return 2;
        int base = (data[0] << 8) | data[1], prev = base, peak = base;
        for (unsigned ms = 0; ms < WRIST_JOG_MS; ms += 5) {
            if (!wrist_pack(&a, samples[i], true, ms, data)) return 3;
            int code = (data[0] << 8) | data[1];
            int advance = ms <= WRIST_JOG_MS / 2 ? code - prev : prev - code;
            if (advance < 0 || advance > 1 || (!ms && code != base)) return 4;
            if (code > peak) peak = code;
            prev = code;
        }
        printf("%d %d\n", peak - base, prev - base);
    }
}
"""


def main():
    if len(sys.argv) != 1:
        raise SystemExit("This review accepts no arguments.")
    trials, samples = [], []
    for name, digest in CAPTURES.items():
        raw = (DOCS / name).read_bytes()
        if hashlib.sha256(raw).hexdigest() != digest:
            raise SystemExit(f"Unexpected capture contents: {name}")
        capture = json.loads(raw)
        panel = capture["panel"]
        trials.append({"file": name, "trial": panel["trial"], **panel["result"]})
        for i, row in enumerate(capture["after"], 1):
            axis = row["axes"][5]
            samples.append({"after": panel["trial"], "index": i, "pm_rad": axis["pm_rad"]})

    values = ", ".join(f"{s['pm_rad']}f" for s in samples)
    with tempfile.TemporaryDirectory() as folder:
        exe = Path(folder) / "review"
        subprocess.run(
            [
                "cc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                "-Imotor", "-I../../VectorSpin/src", "motor/wrist_guard.c",
                "motor/dm.c", "../../VectorSpin/src/damiao_protocol.c",
                "-x", "c", "-", "-lm", "-o", exe,
            ],
            input=HARNESS.replace("PM_SAMPLES", values), cwd=ROOT, text=True,
            check=True, timeout=15,
        )
        lines = subprocess.check_output([exe], stdin=subprocess.DEVNULL, text=True, timeout=3)
    for sample, line in zip(samples, lines.splitlines(), strict=True):
        span, last = map(int, line.split())
        sample.update(span_codes=span, distinct_codes=span + 1,
                      span_deg=round(span * STEP, 8), last_offset_codes=last)

    review = {
        "scope": "离线近似。实际点动起始 PM 未记录，以下六个起点均取自试验结束后的读数。",
        "trials": trials,
        "feedback": "peak_deg 是 XOUT 正向峰值。点动未达 0.06° 判据，两轮峰值转矩读数相同。",
        "method": "wrist_pack + VectorSpin dm_pack_setpoint，逐个起点对比保持码与点动轨迹。",
        "requested_peak_deg": 0.15,
        "period_ms": 5,
        "samples_per_curve": 160,
        "mit_position_step_deg": round(STEP, 10),
        "estimates": samples,
        "any_curve_with_only_one_code": any(s["span_codes"] == 0 for s in samples),
        "limit": "MIT 指令位置步距不代表 XOUT 分辨率。本复算不能确认实际收发、机械运动或未通过原因。",
    }
    path = DOCS / "j6-response-review-20261223.json"
    path.write_text(json.dumps(review, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
