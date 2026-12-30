"""M6 实机只读复测。请独占指定串口，保持 J6 支撑。本程序不解锁、不写参数、不使能。"""

import argparse
from contextlib import closing
from datetime import datetime
import json
import math
from pathlib import Path
import time

import numpy as np

from m6 import Controller, F6, USB
from planning import rotation, tool_command


# Match the reference wiring, observed mapping registers and the limits used
# by preview.capture and the MCU benchmark. No measured zero is assumed.
SIGNS = (1, 1, 1, 1, -1, 1)
SAMPLES = 12
BENCH = {"bench-fast": 6, "bench-full": 12}
QUERIES = {"info", "state", "lift-plan", *BENCH, *(f"axis {i}" for i in range(1, 7))}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def vector(row, key, size=6):
    v = row.get(key)
    require(isinstance(v, list) and len(v) == size and all(map(number, v)), f"{key} 数据缺失或异常")
    return v


WRIST_DEVICE = Path("/dev/serial/by-id/usb-MCU_Main_MicroPivot-M6_Wrist_30313939303551100018000F-if00")


def wrist_info(info):
    """Only this precise, idle firmware identity may use the diagnostic client."""
    return (
        info.get("ok") is True and info.get("source") == "can_readonly"
        and type(info.get("api")) is int and info["api"] == 9
        and info.get("firmware") == "wrist-v13" and info.get("actuation") is True
        and type(info.get("wrist_axis")) is int and info["wrist_axis"] == 6
        and info.get("wrist_phase") in ("locked", "held", "done")
        and info.get("bench_cycle19") is True and info.get("timeout_setup") is True
        and info.get("heartbeat_ms") == 750 and info.get("bitrate") == 1000000
        and type(info.get("bus_error")) is int and info["bus_error"] == 0
        and type(info.get("estop")) is bool
        and not info.get("fault") and not info.get("error")
    )


def diagnostic_response(cmd, reply):
    if cmd == "info" and (reply.get("firmware") == "wrist-v13" or "wrist_axis" in reply):
        return wrist_info(reply)
    return reply.get("actuation", False) is False


def check_info(info):
    require(info.get("estop") is True, "主控未确认锁定")
    require(type(info.get("bus_error")) is int and info["bus_error"] == 0, "CAN 总线异常")
    require(info.get("bitrate") == 1000000 and info.get("heartbeat_ms") == 750, "只读固件参数不符")
    if wrist_info(info):
        return 9
    # The v8 info packet lacks a version or capability indicator. Do not
    # infer support for lift-plan, or claim to know its exact firmware version.
    if "api" not in info and "actuation" not in info:
        return None
    require(
        type(info.get("api")) is int and info["api"] == 9 and info.get("actuation") is False,
        "不支持的 API 或未确认只读能力",
    )
    return info["api"]


def feedback(i, state, speed, effort):
    require(type(state) is int and state == 0, f"J{i} 未确认失能或有故障，状态 {state}")
    require(number(speed) and abs(speed) <= 0.05, f"J{i} 速度异常 {speed} rad/s")
    require(number(effort) and abs(effort) <= (28 if i <= 3 else 10), f"J{i} 力矩反馈异常")


def check_axis(a, i, api):
    feedback(i, a["drive_state"], a["velocity_rad_s"], a["effort_nm"])
    for field, expected in (("id", i), ("master", 0), ("mode_id", 1)):
        require(type(a[field]) is int and a[field] == expected, f"J{i} {field} 应为 {expected}")
    require(a["ratio"] == (40 if i <= 3 else 10), f"J{i} 减速比不符")
    limits = [12.5, 10, 28] if i <= 3 else [12.5, 30, 10]
    require(vector(a, "pvt_max", 3) == limits, f"J{i} PMAX/VMAX/TMAX 不符")
    require(number(a["pm_rad"]) and abs(a["pm_rad"]) < limits[0], f"J{i} pm 超出量程")
    sign = SIGNS[i - 1]
    if api == 9 or "sign" in a:
        require(type(a["sign"]) is int and a["sign"] == sign, f"J{i} sign 不符")
    require(number(a["xout_rad"]) and number(a["q_deg"]), f"J{i} 角度数据错误")
    expected = sign * math.degrees(math.remainder(a["xout_rad"], math.tau))
    require(abs(expected - a["q_deg"]) <= 0.001, f"J{i} xout 与关节方向换算不符")
    for key in ("mos_c", "motor_c"):
        require(type(a[key]) is int and 0 <= a[key] <= 255, f"J{i} {key} 数据错误")


def local_tool_command(s, api):
    mm = s["tool_mm"]
    require(number(mm), "工具长度异常")
    if api is None:
        require("tool" not in s, "工具信息与固件接口不符")
        return tool_command({"length_mm": mm})
    tool = s["tool"]
    require(isinstance(tool, dict) and "mass_g" in tool and "tcp" in tool, "工具信息不全")
    command = tool_command(tool)
    require(abs(math.hypot(*tool["tcp"][:3]) - mm) < 0.001, "工具长度与 TCP 偏移不符")
    return command


def check_pose(actual, expected, tolerance_mm=0.01, tolerance_rotation=0.0005):
    error = math.dist(actual[:3], expected[:3])
    require(error <= tolerance_mm, f"TCP 位置不符，偏差 {error:.4f} mm")
    delta = rotation(actual[3:]) - rotation(expected[3:])
    require(np.linalg.norm(delta) <= tolerance_rotation, "TCP 朝向不符")
    return error


def check_fk(model, q, tcp):
    calculated = model.command("fk " + " ".join(map(str, q)))
    require(calculated["ok"], f"本地正解失败 {calculated.get('error')}")
    return check_pose(tcp, vector(calculated, "tcp"))


def check_plan(model, plan):
    require(
        plan["ok"] is True and plan.get("actuation") is False and plan["duration_s"] == 3,
        f"只读规划失败或返回错误 {plan.get('error', '')}",
    )
    for key in ("start", "end"):
        check_fk(model, vector(plan, key + "_deg"), vector(plan, key + "_tcp"))
    target = plan["start_tcp"].copy()
    target[2] += 5
    check_pose(plan["end_tcp"], target, 0.011)


def check_bench(run, reads, tcp):
    require(
        run["reads_per_cycle"] == reads and run["cycles"] == 120 and run["budget_us"] == 5000,
        "计时轮数或模式错误",
    )
    require(
        all(type(run[k]) is int for k in ("min_us", "mean_us", "max_us", "overruns"))
        and 0 < run["min_us"] <= run["mean_us"] <= run["max_us"] < 5000
        and run["overruns"] == 0,
        "计时异常或超出 5 ms 预算",
    )
    delta = run["max_delta_deg"]
    require(number(delta) and 0 <= delta <= 0.20, "计时期间关节角变化超限")
    measured = vector(run, "measured_tcp")
    virtual = vector(run, "virtual_tcp")
    check_pose(measured, tcp, 1, 0.03)
    # Firmware reports measured_tcp on the last cycle, not the exact seed.
    target = measured.copy()
    target[2] += 5
    check_pose(virtual, target, 0.3, 0.03)


def measure(usb, report, bench):
    start = last = time.monotonic()

    def read(cmd):
        nonlocal last
        require(cmd in QUERIES, "拒绝非只读查询")
        before = time.monotonic()
        first = not report["log"]
        if not first:
            require(before - last < 0.25 and not usb.port.in_waiting, "采样中断或有未请求的回包")
        entry = dict(command=cmd, at_ms=round(1000 * (before - start), 2))
        report["log"].append(entry)
        reply = usb.command(cmd)
        last = time.monotonic()
        entry["elapsed_ms"] = round(1000 * (last - before), 2)
        json.dumps(reply, allow_nan=False)  # Reject non-JSON NaN/Infinity even in extra fields.
        entry["reply"] = reply
        limit = 3 if first else 2 if cmd in BENCH else 0.25
        require(last - before <= limit, "响应过迟，数据已弃用")
        require(isinstance(reply, dict) and reply.get("ok") is True, f"查询失败 {reply}")
        require(
            reply.get("source") == "can_readonly" and diagnostic_response(cmd, reply),
            "未确认实机只读来源 can_readonly",
        )
        require(not reply.get("fault") and not reply.get("error"), "主控报告故障")
        return reply

    report["info"] = read("info")
    api = check_info(report["info"])
    if api is None:
        report["interface"] = "兼容 v8 的只读接口，固件未报告版本"
    poses = []

    def track(q):
        poses.append(q)
        spans = [max(axis) - min(axis) for axis in zip(*poses)]
        report["q_span_deg"] = [round(d, 5) for d in spans]
        require(max(spans) <= 0.15, f"J{spans.index(max(spans)) + 1} 角度极差超过 0.15°")

    def registers():
        # State can cache configuration. Always force six independent reads.
        axes = []
        for i in range(1, 7):
            a = read(f"axis {i}")
            check_axis(a, i, api)
            axes.append(a)
        # Retain a complete sweep even after power loss (all timeouts zero).
        # The six sequential reads are distinct from a state/FK sample.
        report["last_axis_sweep"] = {
            key: [a[key] for a in axes]
            for key in ("q_deg", "velocity_rad_s", "effort_nm", "drive_state", "mos_c", "motor_c")
        }
        report["timeout_ticks"] = ticks = [a["timeout_ticks"] for a in axes]
        bad = [f"J{i}={t}" for i, t in enumerate(ticks, 1) if type(t) is not int or t != 2000]
        require(not bad, "TIMEOUT 未达到本次要求的 2000 计数（100 ms），" + "，".join(bad))
        track([a["q_deg"] for a in axes])

    registers()
    model = Controller()

    def snapshot():
        s = read("state")
        require(s.get("mode") == "readonly" and s.get("estop") is True, "未确认主控锁定和只读模式")
        readings = zip(vector(s, "drive_state"), vector(s, "velocity_rad_s"), vector(s, "effort_nm"))
        for i, values in enumerate(readings, 1):
            feedback(i, *values)
        command = local_tool_command(s, api)
        previous = report.get("last_valid_state")
        if previous is None:
            # Only the host C library receives tool configuration.
            require(model.command(command)["ok"], "本地工具模型加载失败")
        else:
            require(
                previous["tool_mm"] == s["tool_mm"] and previous.get("tool") == s.get("tool"),
                "采样期间工具参数改变",
            )
        track(vector(s, "q_deg"))
        error = check_fk(model, s["q_deg"], vector(s, "tcp"))
        report["max_fk_error_mm"] = max(error, report.get("max_fk_error_mm", 0))
        report["last_valid_state"] = s
        report["sample_received_ms"] = round(1000 * (last - start), 2)
        report["samples"] += 1
        return s

    first = snapshot()
    changed = False
    for _ in range(SAMPLES - 1):
        time.sleep(0.05)
        state = snapshot()
        changed |= any(first[key] != state[key] for key in ("q_deg", "velocity_rad_s", "effort_nm"))
    if not changed:
        report["warning"] = "连续采样数值完全相同，无法确认反馈更新"
    registers()
    state = snapshot()
    if api == 9:
        plan = read("lift-plan")
    else:
        # Seed only the local controller. No host motion command and no USB
        # fallback to an unsupported subcommand on older images.
        q = F6(*map(math.radians, state["q_deg"]))
        model.lib.m6_step(0.005, q, None, None, None)
        plan = model.command("lift-plan")
    check_plan(model, plan)
    track(plan["start_deg"])
    report["plan_origin"] = "主控只读规划" if api == 9 else "本机离线规划"
    report["plan"] = plan
    if bench:
        report["bench"] = {}
        for cmd, reads in BENCH.items():
            run = read(cmd)
            check_bench(run, reads, report["last_valid_state"]["tcp"])
            report["bench"][cmd] = run
            snapshot()
    registers()
    snapshot()
    after = read("info")
    require(check_info(after) == api and after.get("firmware") == report["info"].get("firmware"),
            "固件接口发生变化")


def run(device, bench=False):
    report = dict(
        device=device,
        started=datetime.now().astimezone().isoformat(),
        samples=0,
        note="仅作只读诊断。每次上电须复读临时超时值。TCP 高度不代表净空。"
        "回包无序号，计时反映主机查询耗时，无法证明反馈时效。"
        "未验证机械方向、支撑、急停或制动，不授权运动。",
        log=[],
        blockers=[],
    )
    try:
        usb = USB(device)
        with closing(usb.port):
            measure(usb, report, bench)
    except (OSError, ValueError, KeyError, TypeError, OverflowError, ImportError) as exc:
        cmd = report["log"][-1]["command"] if report["log"] else "连接"
        report["blockers"].append(f"{cmd} 阶段中止，{exc}")
    report["finished"] = datetime.now().astimezone().isoformat()
    report["diagnostics_complete"] = not report["blockers"]
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", required=True, help="实机 USB 串口路径，不自动搜索")
    parser.add_argument(
        "--bench", action="store_true", help="额外执行一次 bench-fast 和一次 bench-full"
    )
    parser.add_argument("--report", type=Path, help="另存完整 JSON 回包和主机计时，不覆盖已有文件")
    args = parser.parse_args(argv)
    try:
        if args.report:
            args.report.parent.mkdir(parents=True, exist_ok=True)
            with args.report.open("x", encoding="utf-8") as stream:
                report = run(args.device, args.bench)
                json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False)
        else:
            report = run(args.device, args.bench)
    except OSError as exc:
        parser.error(f"无法写入报告 {exc}")
    report.pop("log")
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
    return 0 if report["diagnostics_complete"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
