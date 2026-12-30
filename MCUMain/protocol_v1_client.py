"""Native M6 control-v1 over the second USB CDC function (Linux if02)."""

import argparse
import json
import math
from pathlib import Path
import re
import time

from protocol_v1_wire import FrameDecoder, decode_request, dumps, encode_frame, _unique
from tool_profiles import catalog_tool, normalize_tool, same_tool

HOST_ID = 0x11223344
BROADCAST_ID = 0xFFFFFFFF


def protocol_device_path(shell_path):
    path = str(shell_path)
    return path.removesuffix("-if00") + "-if02" if path.endswith("-if00") else path


class Rejected(RuntimeError):
    def __init__(self, response):
        self.code = response["error"]
        self.detail = response.get("detail", {})
        super().__init__(
            f"{response['op']} 被主控拒绝 {self.code} {response.get('detail', '')}"
        )


class NativeProtocolClient:
    """One outstanding request. Never retry an EXECUTE after a lost response."""

    native = True

    def __init__(self, port, *, host_id=HOST_ID, timeout=3.0):
        import serial

        self.port = serial.Serial(
            protocol_device_path(port),
            115200,
            timeout=0.04,
            write_timeout=1,
            exclusive=True,
        )
        self.timeout = timeout
        self.host_id = host_id
        self.device_id = None
        self.sequence = self.request_id = 0
        self.session = None
        self.profile = {}
        try:
            self.port.reset_input_buffer()
            self._discover()
        except BaseException:
            self.close()
            raise

    def close(self):
        self.port.close()

    def _send(self, payload, destination, kind=1):
        self.sequence = (self.sequence + 1) & 0xFFFFFFFF
        frame = encode_frame(
            payload,
            self.sequence,
            source=self.host_id,
            destination=destination,
            master=True,
            frame_type=kind,
        )
        if self.port.write(frame) != len(frame):
            raise OSError("USB 帧写入不完整")

    def _read(self):
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            chunk = self.port.read(min(self.port.in_waiting or 1, 4096))
            if chunk:
                yield from self.decoder.feed_frames(chunk)

    def _discover(self):
        # Fresh USB CDC enumeration can swallow the first empty discovery frame.
        # Retry only this read-only broadcast, never a control-v1 request.
        for attempt in range(2):
            try:
                return self._discover_once()
            except TimeoutError:
                if attempt:
                    raise

    def _discover_once(self):
        self.decoder = FrameDecoder(
            reply=True, destination=self.host_id, frame_type=4, device_type=2
        )
        self._send(b"", BROADCAST_ID, 3)
        for _, source, _ in self._read():
            if source not in (0, BROADCAST_ID, self.host_id):
                self.device_id = source
                self.decoder = FrameDecoder(
                    reply=True, source=source, destination=self.host_id, device_type=2
                )
                return
        raise TimeoutError("未收到主控的 mcu_comm 枚举响应")

    def request(self, op, args=None):
        if op != "HELLO":
            if self.session is None:
                self.hello()
            if op not in self.profile["ops"]:
                raise RuntimeError(f"主控未声明 {op}")
        if (
            op in ("STATE", "AXIS", "GET_TOOL", "GET_ZONE")
            and self.session
            and time.monotonic() - self.last_reply > 25
        ):
            self.hello()
        self.request_id += 1
        req = dict(v=1, id=self.request_id, op=op, args={} if args is None else args)
        if op != "HELLO":
            req["session"] = self.session
        payload = dumps(req)
        decode_request(payload)
        if len(payload) > self.profile.get("max_payload", 1024):
            raise ValueError("请求超出主控载荷限制")
        self._send(payload, self.device_id)
        for raw, _, _ in self._read():
            try:
                reply = json.loads(raw.decode(), object_pairs_hook=_unique)
                dumps(reply)
            except (ValueError, RecursionError):
                continue
            if not isinstance(reply, dict) or not (
                type(reply.get("v")) is int
                and reply["v"] == 1
                and type(reply.get("id")) is int
                and reply["id"] == self.request_id
                and reply.get("op") == op
            ):
                continue
            if op != "HELLO" and reply.get("session") != self.session:
                if reply.get("session") is None and reply.get("error") == "session":
                    self.session = None
                    raise Rejected(reply)
                continue
            if reply.get("ok") is False and isinstance(reply.get("error"), str):
                raise Rejected(reply)
            self.last_reply = time.monotonic()
            data = reply.get("data")
            if reply.get("ok") is not True or not isinstance(data, dict):
                raise RuntimeError(f"{op} 回复无效")
            if op == "HELLO":
                session = reply.get("session")
                if not (
                    isinstance(session, str)
                    and re.fullmatch(r"[\w-]{1,64}", session, re.ASCII)
                    and data.get("device") == "MicroPivot-M6"
                    and data.get("source") == "hardware"
                    and isinstance(data.get("ops"), list)
                    and "STATE" in data["ops"]
                    and type(data.get("max_payload")) is int
                    and 0 < data["max_payload"] <= 2048
                ):
                    raise RuntimeError("主控身份或能力不匹配")
                self.session, self.profile = session, data
            return data
        raise TimeoutError(f"{op} id={self.request_id} 回执超时，结果未知，未重发")

    def hello(self):
        return self.request("HELLO")

    def state(self):
        s = self.request("STATE")
        for field in (
            "q_deg",
            "velocity_rad_s",
            "drive_state",
            "effort_nm",
            "tcp",
            "target_deg",
        ):
            values = s.get(field)
            if field == "target_deg" and values is None and s.get("enabled") is False:
                continue
            if not (
                isinstance(values, list)
                and len(values) == 6
                and all(type(x) in (int, float) and math.isfinite(x) for x in values)
            ):
                raise RuntimeError(f"主控 {field} 反馈无效")
        return s

    def axis(self, axis):
        return self.request("AXIS", {"axis": axis})

    def get_tool(self):
        reply = self.request("GET_TOOL")
        if type(reply.get("tool_rev")) is not int or not 0 < reply["tool_rev"] <= 0xFFFFFFFF:
            raise RuntimeError("主控工具版本无效")
        try:
            reply["tool"] = normalize_tool(reply.get("tool"))
        except ValueError:
            raise RuntimeError("主控返回的末端描述无效") from None
        return reply

    def set_tool(self, tool, *, expected_rev=None):
        """Atomically replace the MCU's current tool and advance its revision."""
        if self.session is None:
            self.hello()
        try:
            value = normalize_tool(tool)
        except ValueError as exc:
            raise ValueError("tool_invalid") from exc
        if expected_rev is None:
            expected_rev = self.get_tool()["tool_rev"]
        if type(expected_rev) is not int or not 0 <= expected_rev <= 0xFFFFFFFF:
            raise ValueError("arguments")
        reply = self.request("SET_TOOL", dict(tool=value, expected_rev=expected_rev))
        if type(reply.get("tool_rev")) is not int:
            raise RuntimeError("主控工具版本无效")
        reply["tool"] = normalize_tool(reply.get("tool"))
        if not same_tool(reply["tool"], value, position_tol_mm=0.0001, angle_tol_deg=0.0001):
            raise RuntimeError("主控工具回读不一致")
        self.profile["tool_rev"] = reply["tool_rev"]
        return reply

    def get_zone(self):
        return self.request("GET_ZONE")

    def get_joint_config(self):
        """Read the home angles and per-axis limits stored by the MCU."""
        reply = self.request("GET_JOINT_CONFIG")
        if not (isinstance(reply.get("home_deg"), list) and len(reply["home_deg"]) == 6):
            raise RuntimeError("主控复位角配置无效")
        if not (isinstance(reply.get("limits_deg"), list) and len(reply["limits_deg"]) == 6):
            raise RuntimeError("主控关节限位配置无效")
        return reply

    def set_home(self, q_deg):
        values = [float(value) for value in q_deg]
        if len(values) != 6:
            raise ValueError("需要六个复位角")
        return self.request("SET_HOME", {"q_deg": values})

    def set_joint_limit(self, axis, minimum_deg, maximum_deg):
        axis = int(axis)
        if not 1 <= axis <= 6:
            raise ValueError("关节编号无效")
        return self.request("SET_JOINT_LIMIT", {
            "axis": axis, "min_deg": float(minimum_deg), "max_deg": float(maximum_deg)
        })

    def clear_joint_limit(self, axis):
        axis = int(axis)
        if not 1 <= axis <= 6:
            raise ValueError("关节编号无效")
        return self.request("CLEAR_JOINT_LIMIT", {"axis": axis})

    def solve_tool(self, tool, xyz_mm, rpy_deg):
        """Preview a hypothetical TCP without changing the installed tool or plan."""
        value = normalize_tool(tool)
        if self.session is None:
            self.hello()
        result = self.request("SOLVE_TOOL", dict(
            tool=value, zone_rev=self.profile["zone_rev"],
            xyz_mm=list(xyz_mm), rpy_deg=list(rpy_deg),
        ))
        if (result.get("preview_only") is not True or "plan_id" in result
                or result.get("tool_id") != value["id"]
                or result.get("zone_rev") != self.profile["zone_rev"]):
            raise RuntimeError("主控返回的临时末端解算结果无效")
        return result

    def reachability(self, xyz_mm, rpy_deg, *, policy="BEST_EFFORT",
                     position_tolerance_mm=0, orientation_tolerance_deg=0,
                     max_candidates=3):
        """Inspect the current pose and nearby alternatives, without issuing a plan."""
        if self.session is None:
            self.hello()
        return self.request("REACHABILITY", dict(
            xyz_mm=list(xyz_mm), rpy_deg=list(rpy_deg), policy=policy,
            position_tolerance_mm=position_tolerance_mm,
            orientation_tolerance_deg=orientation_tolerance_deg,
            max_candidates=max_candidates, tool_rev=self.profile["tool_rev"],
            zone_rev=self.profile["zone_rev"],
        ))

    def plan_movej(self, q_deg, duration_s=None):
        if self.session is None:
            self.hello()
        args = dict(
            kind="MOVEJ",
            q_deg=list(map(float, q_deg)),
            tool_rev=self.profile["tool_rev"],
            zone_rev=self.profile["zone_rev"],
        )
        if duration_s is not None:
            args["duration_s"] = duration_s
        return self.request("PLAN", args)

    def plan_movep(self, xyz_mm, rpy_deg, duration_s=None):
        if self.session is None:
            self.hello()
        if len(xyz_mm) != 3 or len(rpy_deg) != 3:
            raise ValueError("arguments")
        args = dict(
            kind="MOVEP",
            xyz_mm=[float(value) for value in xyz_mm],
            rpy_deg=[float(value) for value in rpy_deg],
            tool_rev=self.profile["tool_rev"],
            zone_rev=self.profile["zone_rev"],
        )
        if duration_s is not None:
            args["duration_s"] = duration_s
        return self.request("PLAN", args)

    def execute(self, plan_id):
        return self.request("EXECUTE", {"plan_id": plan_id})

    def task(self, task_id):
        return self.request("TASK", {"task_id": task_id})

    def _prepare_move(self, current, ms, planner, *, expected_end=None, expected_tool=None):
        from desk_run import ROOT, check_cancel
        from jog import require

        if self.session is None:
            self.hello()
        cfg = json.loads((ROOT / "config/workcell.json").read_text())
        tool_state = self.get_tool()
        zone_state = self.get_zone()
        if self.profile.get("tool_rev") != tool_state["tool_rev"]:
            self.profile["tool_rev"] = tool_state["tool_rev"]
        if self.profile.get("zone_rev") != zone_state["zone_rev"]:
            self.profile["zone_rev"] = zone_state["zone_rev"]
        require(
            self.profile.get("actuation") is True
            and self.profile.get("profile") == "desk-posvel"
            and self.profile.get("station") == cfg["revision"]
            and zone_state["spec"] == cfg["spec"],
            "主控版本、工具或工位与电脑不一致",
        )
        if expected_tool is not None:
            try:
                expected = normalize_tool(expected_tool)
            except ValueError as exc:
                raise ValueError("tool_invalid") from exc
            require(same_tool(tool_state["tool"], expected), "主控当前末端与上位机不一致")
        # Recompute the time floor from the MCU's second sample if a few
        # encoder counts crossed a 20 ms boundary. PLAN has no motion effect.
        try:
            plan = planner(ms / 1000)
        except Rejected as exc:
            if exc.code != "duration" or "min_s" not in exc.detail:
                raise
            minimum = math.ceil((exc.detail["min_s"] * 1000 - 1e-6) / 20) * 20
            require(ms < minimum <= min(ms + 100, 120000), "主控最短时长与预览不符")
            ms = minimum
            plan = planner(ms / 1000)
        require(
            max(abs(x - y) for x, y in zip(plan["start_deg"], current, strict=True))
            <= 0.1
            and abs(plan["duration_s"] * 1000 - ms) < 0.1
            and plan["tool_rev"] == self.profile["tool_rev"]
            and plan["zone_rev"] == self.profile["zone_rev"],
            "主控规划与预览不符",
        )
        if expected_end is not None:
            require(
                max(abs(x - y) for x, y in zip(plan["end_deg"], expected_end, strict=True))
                < 0.001,
                "主控规划终点与预览不符",
            )
        return plan, ms

    def _follow_plan(self, plan, ms):
        from desk_run import check_cancel
        from jog import require

        if plan.get("preview_only"):
            raise RuntimeError("tool_unsupported · 当前工具仅允许规划预览")
        check_cancel(self)
        ready = self.request("ENABLE")
        require(ready["mode"] == "READY" and ready["locked"] is False, "主控未就绪")
        state = self.state()
        require(
            state["mode"] == "READY" and not state["locked"] and not state["fault"]
            and not state["task_id"] and not state["aux"] and not state["aux_latched"]
            and not state["desk_inhibit"] and state["watchdog_ok_mask"] == 63
            and state["tool_rev"] == plan["tool_rev"] and state["zone_rev"] == plan["zone_rev"]
            and state["drive_state"] == [int(state["enabled"])] * 6,
            "ENABLE 后复查未就绪，未发送 EXECUTE",
        )
        check_cancel(self)
        accepted = self.execute(plan["plan_id"])
        execute_id = self.request_id
        require(accepted.get("status") == "ACCEPTED", "未确认主控受理")
        task_id = accepted["task_id"]
        deadline = time.monotonic() + ms / 1000 + 40
        heartbeat = time.monotonic()
        while time.monotonic() < deadline:
            check_cancel(self)
            task = self.task(task_id)
            require(
                task["task_id"] == task_id and task["execute_id"] == execute_id,
                "主控任务编号不符",
            )
            if task["status"] == "DONE":
                return task
            require(task["status"] in ("ACCEPTED", "RUNNING", "SETTLING"), task)
            if time.monotonic() >= heartbeat:
                try:
                    self.request("HEARTBEAT")
                except Rejected as exc:
                    # A target can finish between TASK and HEARTBEAT.
                    if exc.code != "locked":
                        raise
                    final = self.task(task_id)
                    require(
                        final["status"] == "DONE"
                        and final["execute_id"] == execute_id
                        and final["task_id"] == task_id,
                        final,
                    )
                    return final
                heartbeat = time.monotonic() + self.profile["heartbeat_ms"] / 1000
            time.sleep(0.06)
        raise TimeoutError(f"任务 {task_id} 未确认完成，未重发")

    def move(self, current, angles, ms, *, tool=None):
        from jog import require

        angles = [float(value) for value in angles]
        require(len(angles) == 6, "需要 6 个关节角")
        plan, ms = self._prepare_move(
            current,
            ms,
            lambda duration: self.plan_movej(angles, duration),
            expected_end=angles,
            expected_tool=tool,
        )
        return self._follow_plan(plan, ms)

    def move_pose(self, current, xyz_mm, rpy_deg, ms, *, tool=None):
        plan, ms = self._prepare_move(
            current,
            ms,
            lambda duration: self.plan_movep(xyz_mm, rpy_deg, duration),
            expected_tool=tool,
        )
        return self._follow_plan(plan, ms)

    def command(self, name):
        """Local adapter for existing desk widgets. Only typed v1 calls go on USB."""
        writes = {
            "desk-release": "DISABLE",
            "desk-stop": "STOP",
            "ack-fault": "CLEAR_FAULT",
            "desk-clear": "CLEAR_FAULT",
        }
        if name in writes:
            return dict(self.request(writes[name]), ok=True)
        if name == "joint-config":
            return dict(self.get_joint_config(), ok=True)
        if name not in ("info", "inspect", "desk-status", "desk-telemetry"):
            raise ValueError(f"原生端点不支持 {name}")
        s = self.state()
        enabled = s["enabled"]
        disabled = sum(1 << i for i, value in enumerate(s["drive_state"]) if value == 0)
        return dict(
            s,
            ok=True,
            firmware="joint-program",
            usb_motion=self.profile["actuation"],
            state="running" if enabled else "monitor",
            power=enabled,
            started=enabled and s["phase"] in (4, 5),
            speed_rad_s=s["velocity_rad_s"],
            reply_state=s["drive_state"],
            observed_disabled_mask=disabled,
            reason=s["fault"],
            fault=int(bool(s["fault"])),
            aux_pin="disabled" if s.get("aux_state") == "disabled" else "H1.7/PE2",
            aux_contact=("disabled" if s.get("aux_state") == "disabled" else
                         {0: "closed", 1: "open"}.get(s["aux"], "error")),
        )

    def wait_disabled(self, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                s = self.command("desk-status")
                if s["power"] is False and s["observed_disabled_mask"] == 63:
                    return s
            except Rejected as exc:
                if exc.code != "feedback":
                    raise
            time.sleep(0.1)
        raise TimeoutError("未确认六轴失能")


def _main():
    from desk_run import DEVICE

    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--port", default=str(DEVICE))
    subs = cli.add_subparsers(dest="command", required=True)
    for name in (
        "hello",
        "state",
        "get-zone",
        "get-tool",
        "clear-fault",
        "stop",
        "disable",
    ):
        subs.add_parser(name)
    subs.add_parser("axis").add_argument("axis", type=int, choices=range(1, 7))
    catalog = subs.add_parser("set-tool-catalog")
    catalog.add_argument("kind", choices=("bare", "suction", "probe"))
    tool_json = subs.add_parser("set-tool-json")
    tool_json.add_argument("path", type=Path)
    solve = subs.add_parser("solve-tool", help="只读试算临时末端，不更换已安装末端")
    solve.add_argument("tool", help="bare / probe / suction 或末端描述 JSON 文件")
    solve.add_argument("xyz", type=float, nargs=3)
    solve.add_argument("rpy", type=float, nargs=3)
    plan = subs.add_parser("plan-movej")
    plan.add_argument("angles", type=float, nargs=6)
    plan.add_argument("--duration", type=float)
    pose = subs.add_parser("plan-movep")
    pose.add_argument("xyz", type=float, nargs=3)
    pose.add_argument("rpy", type=float, nargs=3)
    pose.add_argument("--duration", type=float)
    reach = subs.add_parser("reachability", help="只读检查位姿和附近候选，不执行")
    reach.add_argument("xyz", type=float, nargs=3)
    reach.add_argument("rpy", type=float, nargs=3)
    reach.add_argument("--policy", default="BEST_EFFORT",
                       choices=("STRICT","KEEP_POSITION","KEEP_ORIENTATION","BEST_EFFORT"))
    reach.add_argument("--mm", type=float, default=0)
    reach.add_argument("--deg", type=float, default=0)
    reach.add_argument("--count", type=int, default=3)
    args = cli.parse_args()
    client = NativeProtocolClient(args.port)
    try:
        if args.command == "axis":
            result = client.axis(args.axis)
        elif args.command == "set-tool-catalog":
            result = client.set_tool(catalog_tool(args.kind))
        elif args.command == "set-tool-json":
            result = client.set_tool(json.loads(args.path.read_text(encoding="utf-8")))
        elif args.command == "solve-tool":
            tool = (catalog_tool(args.tool) if args.tool in ("bare", "probe", "suction")
                    else json.loads(Path(args.tool).read_text(encoding="utf-8")))
            result = client.solve_tool(tool, args.xyz, args.rpy)
        elif args.command == "reachability":
            result = client.reachability(
                args.xyz, args.rpy, policy=args.policy, position_tolerance_mm=args.mm,
                orientation_tolerance_deg=args.deg, max_candidates=args.count)
        elif args.command == "plan-movej":
            result = client.plan_movej(args.angles, args.duration)
        elif args.command == "plan-movep":
            result = client.plan_movep(args.xyz, args.rpy, args.duration)
        else:
            result = client.request(args.command.replace("-", "_").upper())
        print(json.dumps(result, ensure_ascii=False, indent=2))
    finally:
        client.close()


if __name__ == "__main__":
    _main()
