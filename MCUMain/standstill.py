"""重放 M6 静态 JSONL，或仅通过本机只读镜像的 GET /state 采样。"""

import argparse
from datetime import datetime
import gzip
from http.client import HTTPConnection, HTTPException
import json
from pathlib import Path
import re
import time
import zlib

from commission import check_axis, check_fk, feedback, require, vector
from m6 import Controller, ROOT
from model.generate import LIMIT_DEG
from twin_workspace import BARE, live_tool, strict_loads

MAX_ROW = 65536


def read_state():
    """Fixed loopback endpoint, with no redirect handling or command transport."""
    conn = HTTPConnection("127.0.0.1", 8766, timeout=2)
    try:
        conn.request("GET", "/state")
        response = conn.getresponse()
        require(response.status == 200, f"HTTP {response.status}")
        raw = response.read(MAX_ROW + 1)
        require(len(raw) <= MAX_ROW, "镜像响应过长")
        state = strict_loads(raw)
        require(isinstance(state, dict), "镜像响应无效")
        state["checked_at"] = (
            datetime.now().astimezone().isoformat(timespec="milliseconds")
        )
        return state
    finally:
        conn.close()


def validate(state, model):
    require(isinstance(state, dict), "状态应为对象")
    json.dumps(state, allow_nan=False)
    require(
        type(state.get("api")) is int and live_tool(state) == BARE, "仅支持 v9 裸座"
    )
    require(state["estop"] is True and state["tool_mm"] == 0, "主控未锁定或工具不符")
    require(state["zone_config_ok"] is True, "工作区配置异常")
    rev = state["zone_revision"]
    require(rev is None or re.fullmatch("[0-9a-f]{32}", rev), "工作区版本异常")
    axes = state["axes"]
    require(isinstance(axes, list) and len(axes) == 6, "需完整六轴配置")
    for row in [state, *axes]:
        require(
            isinstance(row, dict)
            and row.get("ok") is True
            and row.get("source") == "can_readonly"
            and row.get("actuation", False) is False
            and not row.get("fault")
            and not row.get("error"),
            "来源或故障标记异常",
        )
    q = vector(state, "q_deg")
    speed = vector(state, "velocity_rad_s")
    effort = vector(state, "effort_nm")
    for i, a in enumerate(axes):
        check_axis(a, i + 1, 9)
        feedback(i + 1, state["drive_state"][i], speed[i], effort[i])
        ticks = a["timeout_ticks"]
        require(type(ticks) is int and 0 <= ticks <= 0xFFFFFFFF, "TIMEOUT 数据异常")
        require(max(abs(q[i]), abs(a["q_deg"])) <= LIMIT_DEG[i], "角度越界")
    check_fk(model, q, vector(state, "tcp"))
    at = datetime.fromisoformat(state["checked_at"])
    require(at.tzinfo is not None, "采样时间缺少时区")
    return at


def review(rows, *, snapshot=False):
    model = Controller()  # Local C forward kinematics only.
    previous = None
    axes = []
    count = 0
    for count, row in enumerate(rows, 1):
        try:
            at = validate(row, model)
            if previous is None:
                first = row
                for q in row["q_deg"]:
                    axes.append(
                        dict(low=q, high=q, ticks=set(), speed=0.0, effort=0.0, total=0.0)
                    )
            else:
                require(at > previous, "采样时间未递增")
                require(
                    row["zone_revision"] == first["zone_revision"], "工作区版本变化"
                )
            previous = at
            for i, axis in enumerate(axes):
                q = row["q_deg"][i]
                axis["total"] += q
                axis["low"] = min(axis["low"], q)
                axis["high"] = max(axis["high"], q)
                axis["ticks"].add(row["axes"][i]["timeout_ticks"])
                axis["speed"] = max(axis["speed"], abs(row["velocity_rad_s"][i]))
                axis["effort"] = max(axis["effort"], abs(row["effort_nm"][i]))
                require(
                    axis["high"] - axis["low"] <= 0.15, f"J{i + 1} 角度极差超过 0.15°"
                )
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"第 {count} 条记录无效，{exc}") from exc
    require(count >= 2, "至少需要两条记录")
    if snapshot:
        # The small joint span check above also rejects wraps at ±180°.
        # Run FK on the mean joints, avoiding an average across RPY wraps.
        q = [round(a["total"] / count, 8) for a in axes]
        fk = model.command("fk " + " ".join(map(str, q)))
        require(fk["ok"] is True, "均值姿态正解失败")
        return dict(
            source="offline_snapshot",
            actuation=False,
            calibrated=False,
            clearance_confirmed=False,
            samples=count,
            from_time=first["checked_at"],
            to_time=row["checked_at"],
            q_deg=q,
            range_deg=[round(a["high"] - a["low"], 6) for a in axes],
            tcp=vector(fk, "tcp"),
            tool_mm=0,
            tool=row["tool"],
            timeout_ticks=[sorted(a["ticks"]) for a in axes],
            note="v9 只读记录的关节角均值，TCP 由本地模型正解。仅用于离线孪生初始姿态，未标定零偏或现场净空。",
        )
    return dict(
        source="can_readonly",
        api=9,
        samples=count,
        from_time=first["checked_at"],
        to_time=row["checked_at"],
        estop=True,
        drive_state=[0] * 6,
        zone_revision=row["zone_revision"],
        actuation=False,
        tool=row["tool"],
        tcp=row["tcp"],
        axes=[
            dict(
                id=i,
                mode_ids=[1],
                timeout_ticks=sorted(a["ticks"]),
                range_deg=round(a["high"] - a["low"], 6),
                peak_speed_rad_s=a["speed"],
                peak_effort_nm=a["effort"],
            )
            for i, a in enumerate(axes, 1)
        ],
        note="时间为上位机接收时间。轴配置可能缓存约 5 秒，TIMEOUT 为观察值。仅汇总采样点，无法确认硬件隔离、连续静止或运动许可。",
    )


def replay(path, *, snapshot=False):
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rb") as stream:

        def rows():
            while raw := stream.readline(MAX_ROW + 1):
                require(len(raw) <= MAX_ROW, "记录过长")
                yield strict_loads(raw)

        return review(rows(), snapshot=snapshot)


def sample(directory, count=121):
    require(type(count) is int and count >= 2, "采样次数至少为 2")
    directory.mkdir(parents=True, exist_ok=True)
    base = directory / datetime.now().strftime("still-%Y%m%d-%H%M%S")
    with base.with_suffix(".jsonl").open("x", encoding="utf-8") as out:

        def rows():
            for i in range(count):
                started = time.monotonic()
                row = read_state()
                print(json.dumps(row, allow_nan=False), file=out, flush=True)
                yield row
                if i + 1 < count:
                    time.sleep(max(0, 0.1 - (time.monotonic() - started)))

        report = review(rows())
    with base.with_suffix(".json").open("x", encoding="utf-8") as out:
        print(
            json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2), file=out
        )
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument(
        "--replay", type=Path, help="仅分析已保存的 JSONL 或 JSONL.GZ 文件"
    )
    action.add_argument(
        "--snapshot-from", type=Path, help="从合格的裸座静态记录生成离线孪生姿态 JSON"
    )
    action.add_argument(
        "--sample",
        action="store_true",
        help="仅向本机只读镜像采样 121 次，记录至 build/readings",
    )
    args = parser.parse_args()
    try:
        if args.snapshot_from:
            report = replay(args.snapshot_from, snapshot=True)
        elif args.replay:
            report = replay(args.replay)
        else:
            report = sample(ROOT / "build/readings")
    except (
        OSError,
        HTTPException,
        ValueError,
        RecursionError,
        EOFError,
        zlib.error,
    ) as exc:
        parser.error(str(exc))
    print(json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2))


if __name__ == "__main__":
    main()
