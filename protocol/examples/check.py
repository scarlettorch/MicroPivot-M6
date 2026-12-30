#!/usr/bin/env python3
"""M6 联调包的离线自检。默认只需要 Python 3.10+ 标准库。"""

import argparse
import json
import math
from pathlib import Path
import re
import runpy

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
codec = runpy.run_path(str(HERE / "frame-codec.py"))


def require(condition, message):
    if not condition:
        raise ValueError(message)


def load(path):
    return codec["parse_payload"](path.read_text(encoding="utf-8"))[0]


def verify_axis_debug():
    example = load(HERE / "axis-debug.json")
    live = example["live"]
    require(live["control"] == live["mode"] == "readonly"
            and live["source"] == "can_readonly", "实机只读")
    require([a["id"] for a in live["axes"]] == list(range(1, 7)), "轴号")
    require(all(a["drive_state"] == 0 and a["timeout_ticks"] == 2000
                for a in live["axes"]), "实测失能与超时记录")
    last = None
    modes = []
    for item in example["simulation"]:
        req, reply = item["request"], item["response"]
        require(reply["ok"] is True and reply["actuation"] is False
                and reply["motion_permitted"] is False and reply["source"] == "mujoco"
                and reply["control"] == "simulation", "单轴仿真范围")
        if last is not None:
            require(req["axis"] == 2 and req["revision"] == last["revision"], "单轴版本")
            require(all(a["q_deg"] == b["q_deg"] for a, b in zip(last["axes"], reply["axes"])
                        if a["id"] != 2), "其余关节保持固定")
        modes.append(reply["mode"])
        last = reply
    require(modes == ["disabled", "hold", "jog", "jog", "hold", "disabled"], "单轴流程")
    require(all(a["drive_state"] == 0 and a["effort_nm"] == 0 for a in last["axes"]),
            "仿真输出未撤销")
    print("实机只读样例和独立单轴仿真操作通过")


def verify_commissioning():
    data = load(HERE / "commission-v12.json")
    info = data["info"]
    require(info["api"] == 9 and info["firmware"] == "commission-v12", "联调版身份")
    require(info["timeout_setup"] is True and info["bench_six"] is True, "能力标记")
    for name in ("info", "before", "ram_ack", "after", "timing"):
        reply = data[name]
        require(reply["ok"] is True and reply["actuation"] is False, name)
        if name in ("before", "ram_ack", "after"):
            require(reply["source"] == "commission" and reply["saved"] is False, name)
            require(reply["operation"] == ("ram" if name == "ram_ack" else "check"), name)
            require(reply["timeout_ticks"] == [0 if name == "before" else 2000] * 6, name)
            require(reply["verified_100ms"] is (name != "before"), name)
    timing = data["timing"]
    require(timing["status_only_proxy"] is True and timing["reads_per_cycle"] == 18, "查询计时")
    require(timing["max_us"] < timing["budget_us"] and timing["overruns"] == 0, "周期超限")
    print("v12 联调版应答通过，已检查超时设置前后与查询计时")


def verify_arm():
    r = load(HERE / "verify-arm.json")
    require(r["ok"] is True and r["actuation"] is False, "实机诊断")
    require(r["motion_permitted"] is False and r["drive_state"] == [0]*6, "失能自检")
    require(r["samples"] == 61 and r["timeout_ticks"] == [2000]*6, "反馈与超时")
    b = r["bench"]
    require(b["status_only_proxy"] is True and b["reads_per_cycle"] == 19, "查询类型")
    require(b["cycles"] == 120 and b["max_elapsed_us"] < 5000 and b["overruns"] == 0, "查询计时")
    one, five = r["plans"]
    require(one["dz_mm"] == 1 and one["line_ok"] is True, "1 mm 规划")
    require(five["dz_mm"] == 5 and five["line_ok"] is False and five["error"] == "line_failed", "5 mm 拒绝")
    print("实机自动验证、只读计时与分项规划结果通过")


def verify_lift():
    result = load(HERE / "lift-check.json")
    require(result["ok"] is True and result["actuation"] is False, "只读上抬")
    require(result["clearance_confirmed"] is False, "净空语义")
    audit = result["code_audit"]
    require(audit["samples"] == 601 and audit["combinations"] > 0, "新旧码组合")
    require(audit["above_start"] is (audit["min_mixed_dz_mm"] >= 0), "起点")
    require(audit["coupler_mixed_min_dz_mm"] <= audit["coupler_min_dz_mm"], "底缘")
    large, small = load(HERE / "upright-plans.json")["plans"]
    for row in (large, small):
        r = row["reply"]
        require(r["ok"] is True and r["actuation"] is False and r["solutions_deg"], "只读末点")
    require(large["reply"]["line"] == {"ok": False, "error": "line_failed"}, "直线失败")
    require(small["reply"]["line"]["ok"] is True, "直线通过")
    print("两种上抬位置编码、快换座网格及直线拒绝示例通过")


def verify_wrist():
    data = load(HERE / "wrist-v13.json")
    info, timing = data["info"], data["timing"]
    require(info["api"] == 9 and info["firmware"] == "wrist-v13", "腕部版身份")
    require(info["actuation"] is True and info["wrist_axis"] == 6, "能力标记")
    require(info["wrist_phase"] == "locked" and info["estop"] is True, "上电锁定")
    require(data["off"]["disabled"] is True and data["off"]["drive_state"] == [0]*6, "失能")
    require(data["rejected"]["ok"] is False and data["rejected"]["error"] == "low_tcp", "低位")
    require(data["initial"]["phase"] == "locked" and data["initial"]["seq"] == 0, "未启动")
    require(timing["status_only_proxy"] is True and timing["reads_per_cycle"] == 19, "计时")
    require(timing["max_us"] <= timing["max_elapsed_us"] < timing["budget_us"], "周期")
    print("v13 能力、失能测试、低位拒绝和 19 笔计时应答通过")


def verify_trace_boot():
    data = load(HERE / "wrist-trace-boot.json")
    info = data["info"]
    require(info == data["info_after"] and info["ok"] is True, "记录查询前后主控状态")
    require(info["api"] == 9 and info["firmware"] == "wrist-v13" and
            info["wrist_trace"] is True and info["wrist_axis"] == 6, "逐周期记录能力")
    require(info["wrist_phase"] == "locked" and info["estop"] is True and
            info["bus_error"] == 0, "启动状态")
    result = data["wrist_result"]
    require(result["phase"] == "locked" and result["seq"] == 0 and
            result["reason"] == "none" and result["disabled"] is False, "尚无试验结果")
    empty = data["trace_index_0"]
    require(empty["source"] == "wrist" and empty["ok"] is False and
            empty["error"] == "trace_unavailable", "空记录拒绝")
    print("v13 逐周期记录版启动锁定及空记录应答通过")


def verify_feedback():
    data = load(HERE / "wrist-feedback.json")
    info, old = data["info"], data["legacy"]
    require(info["firmware"] == "wrist-v13" and info["api"] == 9, "诊断固件身份")
    require(info["bench_feedback_detail"] is True and info["wrist_phase"] == "locked",
            "诊断更新未识别")
    require("reason" not in old and old["error"] == "feedback" and old["rc"] == -5,
            "旧版故障应保留未知触发项")
    expected = [(1, "XOUT", "q_delta_deg"), (2, "STATUS", "pm_delta_deg"),
                (13, "STATUS", "velocity_rad_s")]
    require(len(data["synthetic"]) == len(expected), "缺少离线测试用例")
    for row, check in zip(data["synthetic"], expected):
        require(all(row[k] == v for k, v in old.items()), "反馈异常基础字段")
        require((row["step"], row["reg"], row["reason"]) == check, "反馈异常位置")
        require(0 < row["elapsed_us"] < 5000 and abs(row["value"]) > row["limit"],
                "触发读数或时间不符")
        require(math.isfinite(row["pm0_rad"]) and math.isfinite(row["q0_rad"]), "角度基准")
    print("v13 反馈异常、旧版兼容及 3 组离线注入应答通过")


def verify_text(profile):
    dataset = load(HERE / (profile + ".json"))
    seen = set()
    for row in dataset["cases"]:
        line = row["request"]
        require(re.fullmatch(r"m6 [ -~]+\r", line) and len(line) <= 255, line)
        op = line.split()[1]
        seen.add(op)
        reply = row["reply"]
        require(type(reply.get("ok")) is bool, line)
        if not reply["ok"]:
            require(type(reply["error"]) is str, line)
            continue
        if profile == "usb-v9":
            require(reply["source"] == "can_readonly", line)
            require(reply.get("actuation", False) is False, line)
            require(row["origin"] in dataset["origins"], line)
            if op == "info":
                require(reply["api"] == 9 and reply["actuation"] is False, line)
            if op == "state":
                require(
                    reply["current_a"] is None and reply["current_source"] == "none",
                    line,
                )
                require(reply["mode"] == "readonly" and "axes" not in reply, line)
            if op == "axis":
                require(reply["id"] == int(line.split()[2]), line)
            if op in ("tool", "tool-info"):
                length = math.hypot(*reply["tool"]["tcp"][:3])
                require(abs(length * 1000 - reply["tool_um"]) <= 0.51, line)
        for key in [
            "q_deg",
            "tcp",
            "drive_state",
            "velocity_rad_s",
            "effort_nm",
            "target_deg",
            "start_deg",
            "end_deg",
            "start_tcp",
            "end_tcp",
        ]:
            if op != "axis" and reply.get(key) is not None:
                require(len(reply[key]) == 6, (line, key))
        if op == "solutions":
            require(1 <= len(reply["solutions_deg"]) <= 8, line)
            require(all(len(q) == 6 for q in reply["solutions_deg"]), line)
    if profile == "usb-v9":
        expected = "info axis state tool-info tool reset-estop heartbeat estop solutions plan-line lift-plan bench-fast bench-full"
        require(seen == set(expected.split()), "v9 命令覆盖不全")
    print(f"{profile} 通过，共 {len(dataset['cases'])} 条报文样例")


def semantic_error(request):
    args = request["args"]
    if request["op"] == "SET_TOOL":
        tool = args["tool"]
        center, tcp = tool["center_mm"], tool["tcp"]
        if (
            abs(center[2] - tool["height_mm"]) > 0.001
            or any(abs(a - b) > 0.001 for a, b in zip(center, tcp[:3]))
            or math.hypot(*center) > 80
            or (math.hypot(*center) > 0 and tool["radius_mm"] <= 0)
            or (tool["type"] == "bare" and (
                any(center) or tool["height_mm"] or tool["radius_mm"] or any(tcp[3:])
            ))
        ):
            return "tool_invalid"
    if request["op"] == "SET_ZONE":
        spec = args["spec"]
        names = {"bounds"}
        for i, box in enumerate([spec["bounds"], *spec["keepouts"]]):
            if any(a >= b for a, b in zip(box["min"], box["max"])):
                return "zone_invalid"
            if i:
                name = box["name"].strip()
                if not name or not box["name"].isprintable() or name in names:
                    return "zone_invalid"
                names.add(name)
    return None


def verify_tool_catalog(with_schema):
    data = load(ROOT / "tool-catalog.json")
    validator = None
    if with_schema:
        from jsonschema import Draft202012Validator

        validator = Draft202012Validator(load(ROOT / "control-v1.schema.json"))
    for index, row in enumerate(data["tools"], 1):
        request = {
            "v": 1,
            "id": index,
            "op": "SET_TOOL",
            "session": "catalog",
            "args": {"tool": row["tool"], "expected_rev": 0},
        }
        require(semantic_error(request) is None, row["tool"]["type"])
        if validator:
            validator.validate(request)
    require(
        {row["tool"]["type"] for row in data["tools"]}
        == {"bare", "suction", "probe"},
        "工具目录类型",
    )
    print("工具目录通过：裸座、吸盘顶部小孔中心、探针端面中心")


def verify_frame(message, from_mcu=False):
    addresses = dict(src=0x55667788, dst=0x11223344, device_type=2) if from_mcu else {}
    raw = codec["pack"](json.dumps(message, ensure_ascii=False), **addresses)
    require(codec["unpack"](raw)["payload"] == message, message)


def verify_virtual(with_schema):
    """Verify the archived simulator stream, including all interleaved events."""
    log = load(HERE / "control-v1-virtual.json")
    require(log["actuation"] is False and log["source"] == "simulator", "虚拟来源")
    require(log["profile"] == "m6-v1-virtual", "测试配置")
    validator = None
    if with_schema:
        from jsonschema import Draft202012Validator

        validator = Draft202012Validator(load(ROOT / "control-v1.schema.json"))
    session = pending = plan_id = None
    seq = count = refused = 0
    kinds, tasks = [], {}
    for m in log["messages"]:
        require(m["v"] == 1, m)
        verify_frame(m, "ok" in m or m["id"] == 0)
        if m["id"] == 0:
            seq += 1
            require(m["session"] == session and m["seq"] == seq, m)
            data = m["data"]
            require(m["at_ms"] == data["at_ms"], m)
            if m["event"] == "TASK":
                task_id = data["task_id"]
                require(task_id in tasks and data["execute_id"] == tasks[task_id]["id"], m)
                tasks[task_id]["events"].append(data)
            else:
                require(m["event"] == "STATE" and data["current_source"] == "none", m)
            continue
        if "ok" not in m:
            count += 1
            require(pending is None and m["id"] == count, m)
            require(m.get("session") == session, m)
            if validator:
                validator.validate(m)
            if m["op"] == "EXECUTE":
                require(plan_id and m["args"]["plan_id"] == plan_id, m)
                plan_id = None
            pending = m
            continue
        require(pending and pending["id"] == m["id"] and pending["op"] == m["op"], m)
        if count == 1:
            session = m["session"]
            require(session and m["op"] == "HELLO", m)
            caps = m["data"]
            require(all(caps[k] == log[k] for k in ("source", "profile", "actuation")), caps)
        require(m["session"] == session, m)
        if not m["ok"]:
            require(m["op"] == "PLAN" and m["error"] == "line_failed", m)
            refused += 1
        elif m["op"] == "PLAN":
            plan_id = m["data"]["plan_id"]
            kinds.append(pending["args"]["kind"])
        elif m["op"] == "EXECUTE":
            task_id = m["data"]["task_id"]
            require(task_id not in tasks and m["data"]["status"] == "ACCEPTED", m)
            tasks[task_id] = dict(id=count, events=[])
        elif m["op"] == "TASK":
            task = tasks[m["data"]["task_id"]]
            require(pending["args"]["execute_id"] == task["id"], m)
            require(task["events"][-1] == m["data"], m)
        pending = None
    require(not pending and not plan_id and refused == 1 and len(tasks) == 3, "未对账")
    require(kinds == ["MOVEL", "MOVEP", "MOVEJ"], kinds)
    for task in tasks.values():
        require([e["status"] for e in task["events"]] ==
                ["ACCEPTED", "RUNNING", "SETTLING", "DONE"], task)
    require(m["op"] == "STATE" and m["data"]["locked"] and not m["data"]["enabled"], m)
    require((count, seq) == (352, 335), "记录不完整")
    print(f"虚拟执行记录通过，{count} 组请求应答，{seq} 个连续事件，3 个任务均已完成")


def verify_draft(with_schema):
    draft = load(HERE / "control-v1.json")
    schema = load(ROOT / "control-v1.schema.json")
    valid = draft["valid_requests"].copy()
    previous = 0
    for row in draft["cases"]:
        request, reply = row["request"], row["reply"]
        require(request["id"] > previous, request)
        previous = request["id"]
        require(all(request[k] == reply[k] for k in ["id", "op", "v"]), reply)
        require(reply["session"] == request.get("session", "s1"), reply)
        require(
            ("error" not in reply and "data" in reply)
            if reply["ok"]
            else ("error" in reply and "data" not in reply),
            reply,
        )
        valid.append(request)
        verify_frame(reply, True)
    event = draft["event_after_9"]
    require(event["id"] == 0 and event["event"] == "STATE", event)
    verify_frame(event, True)
    ops = {item["properties"]["op"]["const"] for item in schema["oneOf"]}
    require({req["op"] for req in valid} == ops, "草案操作覆盖不全")
    for req in valid:
        verify_frame(req)
        require(semantic_error(req) is None, req)
    for case in draft["semantic_rejections"]:
        require(semantic_error(case["request"]) == case["error"], case)
    print(f"v1 草案封包与解包通过，覆盖 {len(ops)} 种操作和工具、区域语义反例")
    if not with_schema:
        return
    try:
        from jsonschema import Draft202012Validator
    except ImportError as exc:
        raise SystemExit("--schema 需要支持 Draft 2020-12 的 jsonschema 包") from exc
    Draft202012Validator.check_schema(schema)
    validator = Draft202012Validator(schema)
    for req in valid + [row["request"] for row in draft["semantic_rejections"]]:
        validator.validate(req)
    for row in draft["invalid_requests"]:
        require(not validator.is_valid(row["request"]), row)
    print(f"Schema 通过，已拒绝 {len(draft['invalid_requests'])} 条格式错误的请求")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--schema", action="store_true", help="额外验证请求结构，需安装 jsonschema"
    )
    args = parser.parse_args()
    verify_text("usb-v9")
    verify_commissioning()
    verify_wrist()
    verify_feedback()
    verify_trace_boot()
    verify_axis_debug()
    verify_lift()
    verify_arm()
    verify_text("loopback")
    codec["self_test"]()
    verify_draft(args.schema)
    verify_tool_catalog(args.schema)
    runpy.run_path(str(HERE / "check-desk.py"))["verify_desk"](args.schema)
    verify_virtual(args.schema)
