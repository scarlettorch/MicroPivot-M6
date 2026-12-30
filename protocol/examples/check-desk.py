#!/usr/bin/env python3
"""离线验证桌面版回环、主机帧与会话。不会打开串口或发送指令。"""
import argparse
import json
import math
from pathlib import Path
import runpy
import zlib

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
codec = runpy.run_path(str(HERE / "frame-codec.py"))


def load(path):
    return codec["parse_payload"](path.read_text(encoding="utf-8"))[0]


def check(condition, context):
    if not condition:
        raise ValueError(context)


def verify_enum(packet, src, dst, request):
    raw = bytes.fromhex(packet)
    check(len(raw) == 34 and raw[:2] == b"\x00\x20", "枚举长度")
    head = codec["HEADER"].unpack(raw[2:30])
    check(head[:8] == (b"MC", 2, 3 if request else 4, int(request), 32, 0, 0,
                       0 if request else 2), "枚举头")
    check(head[8:10] == (src, dst), "枚举地址")
    check(int.from_bytes(raw[30:], "big") == zlib.crc32(raw[2:30]), "枚举 CRC")


def verify_desk(with_schema=False):
    record = load(HERE / "desk-v1.json")
    check(record["offline_only"] is True, "离线标识")
    rows = record["cases"]
    host, board = (int(record[k], 16) for k in ("host_id", "device_id"))
    verify_enum(record["enum_request_hex"], host, 0xFFFFFFFF, True)
    verify_enum(record["enum_response_hex"], board, host, False)
    spec = load(ROOT / "desk-v1.schema.json")
    ops = {op["properties"]["op"]["const"] for op in spec["oneOf"]}
    kinds = {k["properties"]["kind"]["const"] for k in spec["$defs"]["plan"]["oneOf"]}
    catalog = {row["tool"]["type"]: row["tool"] for row in load(ROOT / "tool-catalog.json")["tools"]}
    validator = None
    if with_schema:
        try:
            from jsonschema import Draft202012Validator
        except ImportError:
            raise SystemExit("--schema 需要支持 Draft 2020-12 的 jsonschema") from None
        Draft202012Validator.check_schema(spec)
        validator = Draft202012Validator(spec)

    hello = rows[0]["reply"]
    session, caps = hello["session"], hello["data"]
    check(hello["op"] == "HELLO" and session and caps["device"] == "MicroPivot-M6"
          and caps["source"] == "hardware" and caps["profile"] == "desk-posvel"
          and caps["fixed_target"] and caps["tool_contract"] == "descriptor-v1", "桌面握手")
    # Keep the original r18 frame capture intact. The four Flash requests
    # are separate examples because the r18 device did not advertise them.
    config = load(HERE / "joint-config-v1.json")
    requests = [config[k] for k in ("get", "set_home", "set_limit", "clear_limit")]
    extra = {r["op"] for r in requests}
    check(extra == {"GET_JOINT_CONFIG", "SET_HOME", "SET_JOINT_LIMIT", "CLEAR_JOINT_LIMIT"}, "关节配置操作")
    preview = load(HERE / "solve-tool-r25.json")
    check(preview["desk_rev"] == 25 and len(preview["cases"]) == 4, "r25 临时末端用例")
    for case in preview["cases"]:
        req, result = case["request"], case["reply_data"]
        if validator:
            validator.validate(req)
        args = req["args"]
        check(req["op"] == "SOLVE_TOOL" and result["preview_only"] is True
              and "plan_id" not in result and result["tool_id"] == args["tool"]["id"]
              and args["zone_rev"] == result["zone_rev"]
              and len(result["end_deg"]) == len(result["start_deg"]) == 6
              and result["min_s"] > 0, "临时末端没有执行权限")
        check(math.dist(args["xyz_mm"], result["end_tcp"][:3]) < .02
              and math.dist(args["rpy_deg"], result["end_tcp"][3:]) < .01, "临时末端解算")
    extra.add("SOLVE_TOOL")
    check(set(caps["ops"]) == ops - extra and len(ops) == 23 and caps["desk_rev"] == 18, "操作集")
    if validator:
        for req in requests:
            validator.validate(req)
    bounds = config["set_limit"]["args"]
    cfg = config["reply_data"]
    check(bounds["axis"] == 6 and cfg["limit_valid"][5] and
          cfg["j6_limits_deg"] == cfg["limits_deg"][5] == [bounds["min_deg"], bounds["max_deg"]], "J6 限位回读")
    check(config["set_home"]["args"]["q_deg"] == cfg["home_deg"], "复位角回读")
    for valid, home, (lo, hi), (a, b) in zip(
        cfg["limit_valid"], cfg["home_deg"], cfg["limits_deg"], cfg["target_limits_deg"], strict=True
    ):
        check(lo <= a <= home <= b <= hi, "复位目标范围")
        check((lo == a and hi == b) if valid else (lo < a and b < hi), "Flash 和默认范围")
    near = load(HERE / "desk-reach-r22.json")
    if validator:
        validator.validate(near["request"])
    reach, args = near["data"], near["request"]["args"]
    check(not reach["reachable"] and reach["reason"] == "joint_limit" and reach["axis"] == 4, "J4 不可达")
    check(args["policy"] == "KEEP_POSITION" and 1 <= len(reach["candidates"]) <= args["max_candidates"], "候选数量")
    last = 0
    for row, end in zip(reach["candidates"], near["candidate_plan_end_tcp"], strict=True):
        check(math.dist(row["xyz_mm"], args["xyz_mm"]) < .0001 and row["position_error_mm"] == 0, "固定位置")
        check(last < row["orientation_error_deg"] <= args["orientation_tolerance_deg"], "角度偏差排序")
        last = row["orientation_error_deg"]
        check(math.dist(row["xyz_mm"], end[:3]) < .01 and math.dist(row["rpy_deg"], end[3:]) < .01, "候选复查")
    check(set(caps["kinds"]) == kinds == {"MOVEJ", "MOVEP"}, "规划能力")
    check((caps["max_payload"], caps["heartbeat_ms"], caps["lease_ms"],
           caps["request_timeout_ms"]) == (1024, 250, 2000, 3000), "时序与载荷")
    check(len(rows) == 37 and {r["request"]["op"] for r in rows} == ops - extra, "用例覆盖")
    check({r["request"]["args"]["kind"] for r in rows if r["request"]["op"] == "PLAN"}
          == kinds, "规划覆盖")
    expected_errors = {24: "plan_expired", 28: "stale_config", 29: "stale_config"}
    rev, zone, tool = caps["tool_rev"], caps["zone_rev"], catalog["bare"]
    check((rev, zone) == (1, 1), "初始版本")
    plan = task = execute_id = state = None
    for i, row in enumerate(rows, 1):
        req, res = row["request"], row["reply"]
        op, args = req["op"], req["args"]
        check(req["id"] == res["id"] == i and req["v"] == res["v"] == 1
              and res["op"] == op and res["session"] == session, (i, "请求响应配对"))
        check(req.get("session") == (None if i == 1 else session), (i, "会话"))
        if validator:
            validator.validate(req)
        for reply, message in enumerate((req, res)):
            src, dst = (board, host) if reply else (host, board)
            packet = codec["pack"](json.dumps(message, ensure_ascii=False), src=src, dst=dst,
                                   master=not reply, device_type=2 if reply else 0,
                                   seq=i+1, timestamp_ms=0)
            check(len(packet) <= 34 + caps["max_payload"], (i, "超长"))
            parsed = codec["unpack"](packet)
            check(parsed["payload"] == message and parsed["master"] == (not reply), (i, "编解码"))
            if i == 1 and not reply:
                check(parsed["crc32"] == "0x81B9464B", "桌面 HELLO CRC")
        if i in expected_errors:
            check(res["ok"] is False and res["error"] == expected_errors[i], (i, "预期拒绝"))
            if i == 24:
                check(plan is None and args["plan_id"] == rows[21]["reply"]["data"]["plan_id"],
                      "换头后仍引用已失效的计划")
            else:
                check(res["detail"]["tool_rev"] == rev
                      and args.get("tool_rev", args.get("expected_rev")) != rev, "旧版本")
            continue
        check(res["ok"] is True and "data" in res, (i, "成功回包"))
        data = res["data"]
        if op == "SET_TOOL":
            check(args["expected_rev"] == rev and state["drive_state"] == [0]*6
                  and not state["enabled"] and not state["task_id"], (i, "换头条件"))
            rev += 1
            tool = args["tool"]
            check(tool == catalog[tool["type"]], (i, "目录不符"))
            plan = None
        if op in ("GET_TOOL", "SET_TOOL"):
            check(data == {"tool_rev": rev, "tool": tool}, (i, "工具回读"))
        if op == "GET_ZONE":
            check(data["zone_rev"] == zone and "spec" in data, "工位")
        if op == "STATE":
            state = data
            check(state["aux_state"] == "closed" and not state["aux_latched"], (i, "辅助停止"))
            check(state["tool_rev"] == rev and state["tool_type"] == tool["type"]
                  and state["zone_rev"] == zone, (i, "状态版本"))
            check(all(len(state[k]) == 6 for k in (
                "q_deg", "drive_state", "tcp", "velocity_rad_s", "effort_nm",
                "pm_rad", "timeout_ticks")), (i, "六轴状态"))
        if op == "REACHABILITY":
            check("plan_id" not in data and data["execution_supported"] and not data["truncated"]
                  and data["zone_rev"] == args["zone_rev"] == zone, (i, "只读可达性"))
            candidates = data["candidates"]
            if i == 36:
                check(data["reachable"] and data["reason"] is None and data["axis"] == 0
                      and len(candidates) == 1, (i, "精确解"))
            else:
                check(not data["reachable"] and data["reason"] == "joint_limit"
                      and data["axis"] == 3 and len(candidates) == 3, (i, "候选解"))
            for c in candidates:
                dist = math.dist(c["xyz_mm"], args["xyz_mm"])
                angle = sum(abs((a-b+180) % 360-180)
                            for a, b in zip(c["rpy_deg"], args["rpy_deg"], strict=True))
                check(len(c["q_deg"]) == 6 and abs(c["position_error_mm"] - dist) < .0001
                      and abs(c["orientation_error_deg"] - angle) < .0001
                      and dist <= args.get("position_tolerance_mm", 0) + .0001
                      and angle <= args.get("orientation_tolerance_deg", 0) + .0001, (i, "容差"))
        if op == "PLAN":
            check(data["preview_only"] == (tool["type"] != "bare"), (i, "执行能力"))
        if op in ("FK", "IK", "PLAN", "REACHABILITY"):
            check(args["tool_rev"] == data["tool_rev"] == rev, (i, "规划版本"))
        if op == "FK":
            check(args["q_deg"] == state["q_deg"] and data["tcp"] == state["tcp"], (i, "工作点"))
        if op == "IK":
            check(1 <= len(data["solutions_deg"]) <= 8
                  and all(len(q) == 6 for q in data["solutions_deg"]), (i, "逆解"))
        if op == "PLAN":
            plan = data["plan_id"]
            check(data["segments"] == 1 and args["zone_rev"] == data["zone_rev"] == zone,
                  (i, "规划"))
            if args["kind"] == "MOVEP":
                check(math.dist(data["end_tcp"][:3], args["xyz_mm"]) < .02, "MOVEP 工作点")
        if op == "ENABLE":
            check(plan and data["mode"] == "READY" and not data["locked"], "执行许可")
        if op == "EXECUTE":
            check(tool == catalog["bare"] and args["plan_id"] == plan
                  and data["status"] == "ACCEPTED", "执行受理")
            task, execute_id, plan = data["task_id"], i, None
        if op == "TASK":
            check(data["task_id"] == task and data["execute_id"] == execute_id
                  and args in ({"task_id": task}, {"execute_id": execute_id}), "任务对账")
    check(rows[12]["reply"]["data"]["status"] == "DONE", "任务终态")
    hold = rows[13]["reply"]["data"]
    check(hold["enabled"] and hold["phase"] == 5 and hold["drive_state"] == [1]*6, "保持")
    check(rev == 4 and not state["enabled"] and state["locked"], "结束状态")
    if validator:
        stale = rows[16]["request"]
        old_tool = {k: catalog["suction"][k] for k in ("id", "tcp", "mass_g")}
        check(not validator.is_valid(dict(stale, args=dict(tool=old_tool, expected_rev=1))),
              "不应接受 r15 三字段工具")
        for op, args in (("SUBSCRIBE", {"period_ms": 50}),
                         ("SET_ZONE", {"expected_rev": 1, "spec": rows[4]["reply"]["data"]["spec"]}),
                         ("PLAN", dict(rows[21]["request"]["args"], kind="MOVEL"))):
            check(not validator.is_valid(dict(stale, op=op, args=args)), op)
    print("桌面上位机离线验收通过，23 个操作，37 组历史报文、4 个临时末端和 4 个关节配置示例，2 种规划，3 个预期拒绝")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--schema", action="store_true", help="同时校验桌面请求 Schema")
    verify_desk(parser.parse_args().schema)
