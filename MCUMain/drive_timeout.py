"""M6 v12 / v13 失能诊断。默认只读，--apply-100ms 仅设置失能驱动的运行内存。"""

import argparse
from contextlib import closing
from datetime import datetime
import json
from pathlib import Path
import time

from commission import WRIST_DEVICE, check_axis, check_info, diagnostic_response, require, wrist_info
from m6 import ROOT, USB
from twin_workspace import live_tool

DEVICE = Path("/dev/serial/by-id/usb-MCU_Main_MicroPivot-M6_Commission_30313939303551100018000F-if00")
TICKS = 2000


class BenchFeedbackError(ValueError):
    """Expose only the v13 diagnostic fields. Keep the original in the local log."""

    def __init__(self, reply):
        self.detail = {}
        super().__init__(feedback_error(reply, self.detail))


def feedback_error(reply, detail=None):
    """Explain the first failed check, including the zero-based query coordinates."""
    axis, cycle = reply.get("id"), reply.get("cycle")
    if (type(axis) is not int or not 1 <= axis <= 6 or type(cycle) is not int
            or not 0 <= cycle <= 120 or type(reply.get("rc")) is not int or reply["rc"] != -5):
        return "bench-cycle19 反馈异常，诊断字段不完整"
    if detail is not None:
        detail.update(id=axis, cycle=cycle, rc=-5)
    prefix = f"J{axis} 反馈检查失败（cycle={cycle}）"
    reason = reply.get("reason")
    names = {
        "lock": "软件锁", "bus": "总线状态", "not_ready": "轴就绪状态",
        "timeout": "TIMEOUT 计数", "mode": "驱动模式", "drive_state": "驱动状态",
        "mos_c": "MOS 温度 °C", "motor_c": "电机温度 °C",
        "velocity_rad_s": "角速度 rad/s", "position_rad": "反馈角 rad",
        "effort_nm": "转矩 N·m", "pm_delta_deg": "反馈 PM 偏移 °",
        "q_delta_deg": "输出角偏移 °", "pm_register_delta_deg": "寄存器 PM 偏移 °",
    }
    if not isinstance(reason, str) or reason not in names:
        return prefix + "，固件未报告具体触发项，无法确定原因"
    reg, step = reply.get("reg"), reply.get("step")
    if type(step) is not int or not -1 <= step < 19:
        return prefix + "，采样位置不明"
    if step == -1:
        valid = reg == "FULL" and cycle in (0, 120)
        where = "前扫" if cycle == 0 else "后扫"
    else:
        if step == 0:
            expected = (cycle % 6 + 1, "TIMEOUT")
        elif step <= 12:
            expected = ((step + 1) // 2, "XOUT" if step % 2 else "STATUS")
        else:
            expected = (step - 12, "STATUS")
        valid = cycle < 120 and (axis, reg) == expected
        where = f"第 {cycle+1} 轮第 {step+1} 笔"
    if not valid:
        return prefix + "，采样位置不明"

    elapsed = reply.get("elapsed_us")
    fields = ("value", "limit", "q0_rad", "pm0_rad")
    if (detail is not None and type(elapsed) is int and 0 <= elapsed <= 0xFFFFFFFF
            and (step != -1 or elapsed == 0)
            and all(k in reply and (reply[k] is None or
                    (type(reply[k]) in (int, float) and abs(reply[k]) < 1e39)) for k in fields)):
        detail.update(step=step, reg=reg, reason=reason, elapsed_us=elapsed)
        detail.update({k: reply[k] for k in fields})

    def number(key):
        value = reply.get(key)
        return f"{value:.8g}" if type(value) in (int, float) and abs(value) < 1e39 else "无有效值"

    return (f"{prefix}，{where} {reg}，{names[reason]} 读数 {number('value')}，"
            f"判定基准 {number('limit')}")


def inspect_or_apply(usb, report, *, apply=False, bench=False, wrist=False):
    def query(cmd, source, limit=0.45):
        require(not usb.port.in_waiting, "串口有未请求的数据")
        entry = dict(command=cmd)
        report["log"].append(entry)
        then = time.monotonic()
        r = usb.command(cmd)
        elapsed = time.monotonic() - then
        entry.update(elapsed_ms=round(elapsed * 1000, 2))
        json.dumps(r, allow_nan=False)
        entry["reply"] = r
        require(elapsed < limit, "回复迟到，结果未知，请重新只读检查")
        if (cmd == "bench-cycle19" and isinstance(r, dict) and r.get("ok") is False
                and r.get("source") == source and r.get("actuation") is False
                and r.get("error") == "feedback"):
            raise BenchFeedbackError(r)
        require(
            isinstance(r, dict)
            and r.get("ok") is True
            and r.get("source") == source
            and diagnostic_response(cmd, r)
            and not r.get("fault")
            and not r.get("error"),
            f"{cmd} 返回异常 {r}",
        )
        return r

    def verify_info():
        r = query("info", "can_readonly")
        require(
            check_info(r) == 9 and (
                (wrist_info(r) and r["wrist_phase"] == "locked") if wrist else
                (r.get("firmware") == "commission-v12" and r.get("actuation") is False)
            ) and r.get("timeout_setup") is True
            and r.get("bench_six") is True,
            "固件与指定联调版本不符，或未处于初始锁定阶段",
        )

    def status(write=False):
        cmd = "set-timeout-100ms" if write else "timeout-status"
        r = query(cmd, "commission", 1.2)
        ticks = r["timeout_ticks"]
        require(
            r["estop"] is True and r["actuation"] is False and r["saved"] is False
            and r["operation"] == ("ram" if write else "check")
            and isinstance(ticks, list) and len(ticks) == 6
            and all(type(t) is int and 0 <= t <= 0xFFFFFFFF for t in ticks)
            and r["verified_100ms"] is (ticks == [TICKS] * 6)
            and type(r["conflict_mask"]) is int and not r["conflict_mask"],
            "存在不同的超时设置或回包不符",
        )
        return ticks

    def sweep():
        verify_info()
        ticks = status()
        angles = []
        for i in range(1, 7):
            a = query(f"axis {i}", "can_readonly")
            check_axis(a, i, 9)
            require(a["timeout_ticks"] == ticks[i - 1], f"J{i} 超时值变化")
            require(max(a["mos_c"], a["motor_c"]) < 55, f"J{i} 温度高")
            angles.append(a["q_deg"])
        s = query("state", "can_readonly")
        live_tool(dict(s, api=9))
        require(s["estop"] is True, "工具设置未锁定")
        require(max(abs(a-b) for a,b in zip(angles, s["q_deg"])) <= 0.15, "关节角变化")
        return ticks

    report["before"] = before = sweep()
    require(all(v in (0, TICKS) for v in before), "保留其他非零超时值")
    if apply and 0 in before:
        require(status(True) == [TICKS] * 6, "写入结果未确认")
    report["after"] = after = sweep()
    require(after == ([TICKS] * 6 if apply else before), "两轮寄存器读数不符")
    report["verified_100ms"] = after == [TICKS] * 6
    if bench:
        require(report["verified_100ms"], "计时前需逐轴读回 100 ms")
        r = query("bench-cycle19" if wrist else "bench-six", "can_readonly", 2.0)
        require(
            r["actuation"] is False and r["status_only_proxy"] is True
            and r["reads_per_cycle"] == (19 if wrist else 18) and r["cycles"] == 120 and r["overruns"] == 0
            and 0 < r["min_us"] <= r["mean_us"] <= r["max_us"] < r["budget_us"] == 5000
            and 0 <= r["max_delta_deg"] <= 0.15
            and all(type(r[k]) is int for k in (
                "min_us", "mean_us", "max_us", "budget_us", "cycles", "overruns", "reads_per_cycle"
            ))
            and type(r["max_delta_deg"]) in (int, float)
            and (not wrist or (
                type(r["max_elapsed_us"]) is int and r["max_us"] <= r["max_elapsed_us"] < 5000
                and all(type(r[k]) is int and 0 <= r[k] <= 500
                        for k in ("max_start_late_us", "max_period_jitter_us"))
            )),
            "六轴总线计时异常",
        )
        report["bench"] = r
        require(sweep() == after, "计时后配置变化")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--apply-100ms", action="store_true", help="明确请求 RAM 设置，禁止自动重试")
    parser.add_argument("--bench", action="store_true", help="在读回 100 ms 后测 120 轮查询")
    parser.add_argument("--wrist", action="store_true", help="仅连接 v13 腕部试验版，在初始锁定状态下诊断")
    args = parser.parse_args()
    now = datetime.now().astimezone()
    out = ROOT / "build/readings" / now.strftime("timeout-%Y%m%d-%H%M%S-%f.json")
    out.parent.mkdir(parents=True, exist_ok=True)
    report = dict(started=now.isoformat(), log=[], actuation=False, ok=False)
    with out.open("x", encoding="utf-8") as f:
        try:
            device = WRIST_DEVICE if args.wrist else DEVICE
            require(device.is_char_device(), "未找到已登记的对应联调主控")
            usb = USB(str(device))
            with closing(usb.port):
                inspect_or_apply(usb, report, apply=args.apply_100ms, bench=args.bench, wrist=args.wrist)
            report["ok"] = True
        except (OSError, ValueError, TypeError, KeyError, OverflowError) as exc:
            report["error"] = str(exc)
        finally:
            print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False), file=f)
    print(out)
    print({k:v for k,v in report.items() if k != "log"})
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
