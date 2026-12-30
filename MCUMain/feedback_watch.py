"""Bounded, read-only capture for intermittent v13 feedback errors."""

from contextlib import closing
from datetime import datetime
import json
import math
import time

from commission import WRIST_DEVICE, require
from drive_timeout import BenchFeedbackError, inspect_or_apply
from m6 import ROOT, USB
from twin_workspace import atomic_json
from verify_arm import _BenchReads, _span

WINDOWS = 10
MAX_SECONDS = 20


class DiagnosticReads(_BenchReads):
    def command(self, cmd):
        reply = super().command(cmd)
        if cmd == "info":
            require(reply.get("bench_feedback_detail") is True, "需要反馈诊断更新")
        return reply


def capture(usb, path):
    """Stop on the first failure. A new firmware baseline must not mask drift."""
    report = dict(started_at=datetime.now().astimezone().isoformat(), ok=False,
                  actuation=False, motion_permitted=False, windows=[], completed=0)
    q, pm = [], []
    start = time.monotonic()
    try:
        for _ in range(WINDOWS):
            require(time.monotonic() - start < MAX_SECONDS, "失能采样时间超限")
            window = dict(log=[])
            report["windows"].append(window)
            inspect_or_apply(DiagnosticReads(usb), window, apply=False, bench=True, wrist=True)
            axes = []
            for entry in window["log"]:
                if entry["command"].startswith("axis "):
                    axes.append(entry["reply"])
                elif entry["command"] == "state":
                    require(len(axes) == 6, "逐轴采样缺失")
                    q.extend((entry["reply"]["q_deg"], [a["q_deg"] for a in axes]))
                    pm.append([math.degrees(a["pm_rad"]) for a in axes])
                    axes = []
            report["span_deg"] = _span(q)
            report["pm_span_deg"] = _span(pm)
            report["completed"] += 1
            require(time.monotonic() - start < MAX_SECONDS, "失能采样时间超限")
            atomic_json(path, report)
        report["max_elapsed_us"] = max(w["bench"]["max_elapsed_us"] for w in report["windows"])
        report["cycles"] = sum(w["bench"]["cycles"] for w in report["windows"])
        report["ok"] = True
    except (OSError, ValueError, TypeError, KeyError, OverflowError, AttributeError) as exc:
        report["error"] = str(exc)[:240]
        if isinstance(exc, BenchFeedbackError):
            report["feedback"] = exc.detail
    finally:
        report["ended_at"] = datetime.now().astimezone().isoformat()
        atomic_json(path, report)
    return report


def main():
    require(WRIST_DEVICE.is_char_device(), "未找到已登记的 v13 主控")
    stamp = datetime.now().astimezone().strftime("%Y%m%d-%H%M%S-%f")
    path = ROOT / "build" / "readings" / f"feedback-{stamp}.json"
    usb = USB(str(WRIST_DEVICE))
    with closing(usb.port):
        result = capture(usb, path)
    print(path)
    print(json.dumps({k: v for k, v in result.items() if k != "windows"}, ensure_ascii=False))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
