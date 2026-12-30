#!/usr/bin/env python3
"""上位机联调。默认离线核对报文，--port 仅检查指定 v13 样机，不控制电机。"""

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import sys
import time

SERIAL = "30313939303551100018000F"
PRODUCT = "MicroPivot-M6 Wrist"
FIXTURE = Path(__file__).with_suffix(".json")
BARE = dict(id=0, tcp=[0] * 6, mass_g=None)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def decode(raw):
    def unique(pairs):
        d = dict(pairs)
        require(len(d) == len(pairs), "重复字段")
        return d

    obj = json.loads(raw, object_pairs_hook=unique)
    json.dumps(obj, allow_nan=False)
    return obj


def packet(cmd):
    # The only parameterised requests contain six finite numeric fields.
    if cmd not in {
        "info",
        "wrist-result",
        "state",
        "tool-info",
        *(f"axis {i}" for i in range(1, 7)),
    }:
        fields = cmd.split(" ")
        require(
            len(fields) == 7
            and fields[0] in ("solutions", "plan-line")
            and cmd.isascii()
            and cmd.isprintable()
            and all(
                f"{float(v):.5f}" == v and abs(float(v)) <= 10000 for v in fields[1:]
            ),
            "拒绝非查询或预演命令",
        )
    wire = ("m6 " + cmd + "\r").encode("ascii")
    require(len(wire) <= 255, "命令过长")
    return wire


def transact(port, cmd):
    tx = packet(cmd)
    require(not port.in_waiting, "串口有未请求回包")
    require(port.write(tx) == len(tx), "串口短写")
    for _ in range(3):
        line = port.read_until(b"\n", 1024)
        if line not in (b"\n", b"\r\n"):
            break
    require(line.endswith(b"\n") and line not in (b"\n", b"\r\n"), "超时或截断")
    return decode(line)


def vector(v):
    require(
        isinstance(v, list)
        and len(v) == 6
        and all(type(t) in (float, int) and math.isfinite(t) for t in v),
        "六轴字段无效",
    )
    return v


def equal_fields(obj, **expected):
    require(
        type(obj) is dict
        and all(
            k in obj and type(obj[k]) is type(v) and obj[k] == v
            for k, v in expected.items()
        ),
        "回包字段与预期不符，检查 " + "、".join(expected),
    )


def inspect(exchange):
    log = []

    def ask(cmd):
        start = time.monotonic()
        request = packet(cmd).decode()
        r = exchange(cmd)
        if type(r) is dict and r.get("ok") is False:
            raise ValueError(f"{cmd} 主控拒绝 {r.get('error', 'unknown')}")
        equal_fields(
            r, ok=True, source="wrist" if cmd == "wrist-result" else "can_readonly"
        )
        require(not r.get("fault") and not r.get("error"), f"{cmd} 返回异常")
        if cmd != "info":
            require(r.get("actuation", False) is False, "意外执行标志")
        log.append(
            dict(
                request=request,
                reply=r,
                elapsed_ms=round(1000 * (time.monotonic() - start), 3),
            )
        )
        return r

    def header():
        info = ask("info")
        equal_fields(
            info,
            api=9,
            firmware="wrist-v13",
            estop=True,
            bus_error=0,
            actuation=True,
            wrist_axis=6,
            bitrate=1000000,
            wrist_trace=True,
        )
        phase = info.get("wrist_phase")
        require(phase in ("locked", "held", "done", "fault"), "试验中或固件不符，停止")
        result = None
        if phase != "locked":
            result = ask("wrist-result")
            equal_fields(
                result,
                disabled=True,
                phase=phase,
                seq=0,
                reason="response_unresolved" if phase == "fault" else "complete",
                trial="hold" if phase == "held" else "jog",
            )
        return info, result

    def state():
        r = ask("state")
        equal_fields(
            r,
            mode="readonly",
            estop=True,
            current_a=None,
            current_source="none",
            tool=BARE,
        )
        require(
            all(type(x) is int and x == 0 for x in vector(r["drive_state"])),
            "驱动未全部失能",
        )
        require(max(map(abs, vector(r["velocity_rad_s"]))) <= 0.05, "速度异常")
        for key in ("q_deg", "tcp", "effort_nm"):
            vector(r[key])
        return r

    info, result = header()
    s = state()

    def near(q):
        require(
            max(abs(u - v) for u, v in zip(vector(q), s["q_deg"])) <= 0.15,
            "关节起点已变",
        )

    axes = []
    for i in range(1, 7):
        a = ask(f"axis {i}")
        equal_fields(
            a,
            id=i,
            master=0,
            mode_id=1,
            sign=-1 if i == 5 else 1,
            drive_state=0,
            timeout_ticks=2000,
            current_a=None,
        )
        require(
            type(a["velocity_rad_s"]) in (int, float)
            and abs(a["velocity_rad_s"]) <= 0.05,
            "单轴速度异常",
        )
        axes.append(a)
    near([a["q_deg"] for a in axes])
    equal_fields(ask("tool-info"), tool=BARE, tool_um=0)
    goal = s["tcp"].copy()
    goal[2] = round(goal[2] + 1.0, 5)
    target = " ".join(f"{v:.5f}" for v in goal)
    ik = ask("solutions " + target)
    equal_fields(ik, actuation=False)
    near(ik["start_deg"])
    candidates = ik["solutions_deg"]
    require(type(candidates) is list and 1 <= len(candidates) <= 8, "候选数异常")
    for row in candidates:
        vector(row)
    plan = ask("plan-line " + target)
    equal_fields(plan, actuation=False)
    near(plan["start_deg"])
    end = vector(plan["end_tcp"])
    vector(plan["end_deg"])
    vector(plan["start_tcp"])
    require(
        math.dist(end[:3], goal[:3]) < 0.011
        and max(abs(math.remainder(a - b, 360)) for a, b in zip(end[3:], goal[3:]))
        < 0.1
        and type(plan["segments"]) is int
        and plan["segments"] > 0
        and type(plan["duration_s"]) in (int, float)
        and 0 < plan["duration_s"] <= 120,
        "规划终点、姿态或时长异常",
    )
    near(state()["q_deg"])
    require(header() == (info, result), "检查过程中状态已变化")
    return dict(
        usb_check_ok=True,
        actuation=False,
        motion_permitted=False,
        phase=info["wrist_phase"],
        reason=result["reason"] if result else None,
        q_deg=s["q_deg"],
        tcp=s["tcp"],
        goal=goal,
        solutions=len(candidates),
        segments=plan["segments"],
        duration_s=plan["duration_s"],
        exchanges=log,
    )


def live(name):
    import serial
    from serial.tools.list_ports import comports

    require(sys.platform.startswith("linux"), "实机示例仅用于 Linux")
    matches = [
        d
        for d in comports()
        if (d.vid, d.pid, d.serial_number, d.product)
        == (0x2FE3, 0x000D, SERIAL, PRODUCT)
    ]
    require(
        len(matches) == 1 and Path(name).resolve() == Path(matches[0].device).resolve(),
        "未检测到指定的 M6 Wrist，不能使用 J-Link 串口",
    )
    with serial.Serial(
        matches[0].device, 115200, timeout=3, write_timeout=1, exclusive=True
    ) as port:
        report = inspect(lambda cmd: transact(port, cmd))
    return dict(
        mode="usb_readonly",
        captured_at=datetime.now().astimezone().isoformat(),
        **report,
    )


def replay(saved):
    equal_fields(saved, mode="usb_readonly", actuation=False, motion_permitted=False)
    rows = iter(saved["exchanges"])

    def answer(cmd):
        pair = next(rows, None)
        require(
            pair is not None and pair["request"] == packet(cmd).decode(),
            "请求顺序或内容不符",
        )
        return pair["reply"]

    result = inspect(answer)
    require(next(rows, None) is None, "多余记录")
    for k, v in result.items():
        if k != "exchanges":
            require(type(saved[k]) is type(v) and saved[k] == v, f"记录摘要不符 {k}")
    return {**saved, "mode": "offline_replay"}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--port", help="指定样机系统串口，如 /dev/ttyACM0。省略则离线。"
    )
    args = parser.parse_args()
    try:
        result = (
            live(args.port)
            if args.port is not None
            else replay(decode(FIXTURE.read_bytes()))
        )
        print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    except (
        OSError,
        ValueError,
        KeyError,
        TypeError,
        OverflowError,
        ImportError,
    ) as exc:
        print(
            json.dumps(
                dict(usb_check_ok=False, motion_permitted=False, error=str(exc)),
                ensure_ascii=False,
            ),
            file=sys.stderr,
        )
        sys.exit(1)
