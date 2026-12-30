"""试验结束并释放串口后，独占登记的 J6 主控，只读导出最近一轮记录。"""

import argparse
from contextlib import closing
from datetime import datetime
import json
import math
import sys

from commission import WRIST_DEVICE, number, require
from m6 import ROOT, USB


LIMIT = {"hold": 60, "jog": 160}
RESPONSE_ENCODING = "nearest-p-pd24-v1"
QUERIES = {"info", "wrist-result", *(f"wrist-trace {i}" for i in range(max(LIMIT.values())))}
# Unlike commission.wrist_info, this reader must be able to inspect a fault.
# The only subsequent queries are for the latched result and its RAM samples.
IDENTITY = {
    "ok": True,
    "source": "can_readonly",
    "api": 9,
    "firmware": "wrist-v13",
    "actuation": True,
    "wrist_axis": 6,
    "bench_cycle19": True,
    "timeout_setup": True,
    "heartbeat_ms": 750,
    "bitrate": 1000000,
    "bus_error": 0,
    "estop": True,
    "wrist_trace": True,
}


def query(usb, command):
    require(command in QUERIES, "拒绝非记录查询")
    require(not usb.port.in_waiting, "串口存在未请求的回包")
    reply = usb.command(command)
    json.dumps(reply, allow_nan=False)
    return reply


def check_terminal_info(info):
    require(
        isinstance(info, dict)
        and all(type(info.get(k)) is type(v) and info[k] == v for k, v in IDENTITY.items())
        and info.get("wrist_phase") in ("held", "done", "fault")
        and not info.get("fault")
        and not info.get("error"),
        "主控身份、记录能力、锁定状态或试验终态不符",
    )


def check_terminal_result(info, result):
    require(
        isinstance(result, dict)
        and result.get("ok") is True
        and result.get("source") == "wrist"
        and result.get("phase") == info["wrist_phase"]
        and result.get("trial") in ("hold", "jog")
        and type(result.get("seq")) is int
        and result["seq"] == 0
        and result.get("disabled") is True
        and all(number(result.get(k)) for k in ("peak_deg", "last_deg", "peak_nm"))
        and result["peak_nm"] >= 0,
        "试验结果异常或未确认失能",
    )
    phase, trial, reason = result["phase"], result["trial"], result.get("reason")
    if phase == "fault":
        require(
            reason
            in (
                "preflight",
                "prime",
                "enable",
                "deadline",
                "timeout",
                "target",
                "feedback",
                "not_returned",
                "postcheck",
                "cancelled",
            )
            or (trial == "jog" and reason == "response_unresolved")
            or (trial == "hold" and reason == "drift"),
            "故障原因与轮次不符",
        )
    else:
        require(
            phase == ("held" if trial == "hold" else "done") and reason == "complete",
            "试验轮次与终态不符",
        )


def terminal(usb):
    info = query(usb, "info")
    check_terminal_info(info)
    result = query(usb, "wrist-result")
    check_terminal_result(info, result)
    return info, result


def read_sample(usb, result, records, *, require_pm=False):
    index = len(records)
    row = query(usb, f"wrist-trace {index}")
    trial = result["trial"]
    require(
        isinstance(row, dict)
        and row.get("ok") is True
        and row.get("source") == "wrist_trace"
        and row.get("actuation") is False
        and row.get("trial") == trial
        and all(type(row.get(k)) is int for k in ("count", "index", "t_us", "target_code"))
        and row["index"] == index
        and index < row["count"] <= LIMIT[trial]
        # These outcomes are computed only after the entire control loop.
        and (result["reason"] not in ("complete", "response_unresolved", "not_returned", "postcheck")
             or row["count"] == LIMIT[trial])
        and 0 <= row["target_code"] <= 65535
        and 0 <= row["t_us"] <= 0xFFFFFFFF
        and all(
            number(row.get(k)) for k in ("pm0_rad", "xout0_rad", "mit_rad", "xout_rad", "torque_nm")
        ),
        f"样本 {index} 不可用或格式异常",
    )
    if require_pm or "pm_rad" in row:
        require(
            number(row.get("pm_rad"))
            and abs(math.degrees(row["pm_rad"] - row["mit_rad"])) <= 0.051
            and abs(math.degrees(row["pm_rad"] - row["pm0_rad"])) <= 0.301,
            f"样本 {index} 的 PM 寄存器缺失或与反馈不符",
        )
    if records:
        require(
            all(row[k] == records[0][k] for k in ("count", "pm0_rad", "xout0_rad"))
            and row["t_us"] > records[-1]["t_us"],
            f"样本 {index} 的总数、基准或时间异常",
        )
    return row


def signed_peaks(records):
    # MIT position uses the registered J6 range [-12.5, 12.5] rad. XOUT has
    # a different origin. Include the zero displacement at each origin.
    pm0, xout0 = records[0]["pm0_rad"], records[0]["xout0_rad"]

    def peaks(values):
        degrees = [0.0, *map(math.degrees, values)]
        return {"negative": min(degrees), "positive": max(degrees)}

    result = {
        "target_from_pm0": peaks(r["target_code"] * 25 / 65535 - 12.5 - pm0 for r in records),
        "mit_from_pm0": peaks(r["mit_rad"] - pm0 for r in records),
        "xout_from_xout0": peaks(r["xout_rad"] - xout0 for r in records),
    }
    if "pm_rad" in records[0]:
        result["pm_from_pm0"] = peaks(r["pm_rad"] - pm0 for r in records)
    return result


def read_records(usb, info, result):
    """On the same exclusive port as terminal(), check both ends of the read."""
    require_pm = info.get("wrist_encoding") == RESPONSE_ENCODING
    records = [read_sample(usb, result, [], require_pm=require_pm)]
    for _ in range(1, records[0]["count"]):
        records.append(read_sample(usb, result, records, require_pm=require_pm))
    require(terminal(usb) == (info, result), "导出期间主控状态或结果发生变化")
    require(not usb.port.in_waiting, "串口存在额外回包")
    return records


def export():
    usb = USB(str(WRIST_DEVICE))
    with closing(usb.port):
        info, result = terminal(usb)
        records = read_records(usb, info, result)

    now = datetime.now().astimezone()
    report = dict(
        exported_at=now.isoformat(),
        device=str(WRIST_DEVICE),
        actuation=False,
        motion_permitted=False,
        note="仅作诊断，导出成功不代表试验通过。t_us 为本轮起始至 MIT 回包的微秒数，XOUT 随后读取。",
        info=info,
        result=result,
        peaks_deg=signed_peaks(records),
        samples=records,
    )
    data = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)
    path = ROOT / "build/readings" / now.strftime("wrist-trace-%Y%m%d-%H%M%S-%f.json")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as stream:
        stream.write(data + "\n")
    return path


def main(argv=None):
    argparse.ArgumentParser(description=__doc__).parse_args(argv)
    try:
        path = export()
    except (OSError, ValueError, OverflowError, ImportError) as exc:
        print(f"记录导出中止，{exc}", file=sys.stderr)
        return 1
    print(f"仅保存诊断记录，未判定试验通过或授权运动。\n{path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
