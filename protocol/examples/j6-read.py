#!/usr/bin/env python3
"""只从本机 J6 面板读取一次。不访问串口，不跟随重定向。"""
import argparse
import http.client
import json
import math
import time


def read(archive=False):
    client = http.client.HTTPConnection("127.0.0.1", 8768, timeout=1)
    try:
        client.request("GET", "/api/trial" if archive else "/api/live")
        response = client.getresponse()
        if response.status == 204 and not archive:
            return {"mode": "waiting"}
        if response.status != 200:
            raise ValueError("HTTP " + str(response.status))
        data = json.loads(response.read(1000000))
        source = data["source"]
        if data["schema"] != 1 or source not in (("archive",) if archive else ("panel", "wrist_trace")):
            raise ValueError("快照来源不符")
        result = data["result"]
        mode = "archive" if archive else "terminal" if result is not None else "waiting"
        if not archive and result is None:
            age = time.time() - data["timestamp"]
            if not math.isfinite(age) or not -.25 <= age <= 1:
                return {"mode": "stale"}
            if data["active"] is True and data["phase"] == "active":
                mode = "live"
        frames = data["samples"]
        return dict(mode=mode, source=source, trial=data["trial"], phase=data["phase"],
                    timestamp=data["timestamp"], count=len(frames),
                    last=frames[-1] if frames else None, result=result)
    finally:
        client.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", action="store_true")
    args = parser.parse_args()
    try:
        print(json.dumps(read(args.archive), allow_nan=False, indent=2))
    except (OSError, http.client.HTTPException, KeyError, ValueError, TypeError, OverflowError) as exc:
        parser.exit(1, "观测中断，状态未知。" + str(exc) + "\n")
