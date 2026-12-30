"""Protocol-v1 adapter for the M6 desk firmware.

The current board image exposes the desk controller through the existing
ASCII USB shell.  This module gives the desktop software the protocol-v1
request/response shape and translates supported operations to that shell.
It is intentionally an adapter, rather than a claim that the board already
has the native ``mcu_comm`` binary USB transport.

The adapter never emits a raw CAN or raw motor command.  Motion requests go
through :mod:`desk_run`, which performs the same live pose, cable, workcell,
timing, alignment and hold checks as the command-line tools.
"""

from __future__ import annotations

from dataclasses import dataclass
import argparse
import json
import math
import secrets
import sys
import time

import numpy as np

import desk_run
from jog import require
from m6 import Controller
from protocol_v1_wire import dumps
from tool_profiles import catalog_tool


TOOL_REV = 1
ZONE_REV = 1
PROFILE = "m6-desk-ascii-bridge"
SUPPORTED_OPS = (
    "HELLO",
    "STATE",
    "GET_TOOL",
    "GET_ZONE",
    "ENABLE",
    "STOP",
    "DISABLE",
    "CLEAR_FAULT",
    "AXIS",
    "FK",
    "IK",
    "PLAN",
    "EXECUTE",
    "TASK",
)


class ProtocolBridgeError(RuntimeError):
    """A protocol-level rejection with a stable machine-readable code."""

    def __init__(self, code, detail=None):
        super().__init__(code)
        self.code = code
        self.detail = detail or {}


@dataclass
class _Plan:
    plan_id: str
    start_deg: list[float]
    end_deg: list[float]
    duration_ms: int
    end_tcp: list[float]
    kind: str
    created_ms: int


class DeskProtocolBridge:
    """Translate the supported control-v1 operations to desk shell calls.

    ``USB`` can be injected by tests.  The normal desktop path leaves it as
    ``None`` and opens the same serial device used by ``desk_run``.  A bridge
    instance owns one session and one serial connection, so callers should
    close it when the debug window closes.
    """

    def __init__(self, usb=None, *, device=None):
        self.usb = usb
        self.device = device or str(desk_run.DEVICE)
        # control-v1 tokens are ASCII letters, digits, '_' and '-' only.
        self.session = secrets.token_hex(18)
        self._plans: dict[str, _Plan] = {}
        self._tasks: dict[str, dict] = {}
        self._ready = False
        self._controller = None

    def _open(self):
        if self.usb is None:
            self.usb = desk_run.USB(self.device)
        return self.usb

    def close(self):
        if self.usb is not None and getattr(self.usb, "port", None) is not None:
            self.usb.port.close()
        self.usb = None

    def _command(self, line):
        try:
            return desk_run.ask(self._open(), line)
        except (OSError, TimeoutError, ValueError, RuntimeError, KeyError) as exc:
            raise ProtocolBridgeError("transport", {"message": str(exc)[:160]}) from exc

    @staticmethod
    def _now_ms():
        return int(time.monotonic() * 1000)

    def hello(self):
        return {
            "v": 1,
            "device": "MicroPivot-M6",
            "source": "hardware",
            "profile": PROFILE,
            "actuation": True,
            "transport": "ascii-shell-bridge",
            "native_binary": False,
            "axes": 6,
            "control_mode": "pos_vel",
            "ops": list(SUPPORTED_OPS),
            "tool_rev": TOOL_REV,
            "zone_rev": ZONE_REV,
            "request_timeout_ms": 3000,
            # The ASCII desk interface has no application lease.  Do not
            # pretend a heartbeat is a safety function here.
            "heartbeat_ms": 0,
            "lease_ms": 0,
            "max_payload": 2048,
        }

    def _raw_state(self):
        usb = self._open()
        status = self._command("desk-status")
        if status.get("state") == "running":
            telemetry = self._command("desk-telemetry")
            q = [float(v) for v in telemetry["q_deg"]]
            target = [float(v) for v in telemetry["target_deg"]]
            velocity = [float(v) for v in telemetry.get("velocity_rad_s", [0] * 6)]
            effort = [float(v) for v in telemetry.get("effort_nm", [0] * 6)]
            phase = int(status.get("phase", -1))
            mode = "READY" if phase == 5 else "RUNNING"
            return status, telemetry, q, target, velocity, effort, mode
        info = self._command("info")
        inspect = None
        if info.get("state") == "monitor":
            try:
                inspect = self._command("inspect")
            except (ProtocolBridgeError, RuntimeError):
                inspect = None
        if inspect is not None:
            q = [float(v) for v in inspect["q_deg"]]
            target = q[:]
            velocity = [float(v) for v in inspect.get("speed_rad_s", [0] * 6)]
        else:
            q = [float(v) for v in info.get("q_deg", [0] * 6)]
            target = q[:]
            velocity = [0.0] * 6
        mode = "FAULT" if info.get("fault", 0) else "LOCKED"
        return info, inspect, q, target, velocity, [0.0] * 6, mode

    @staticmethod
    def _tcp(q):
        # FK is local and read-only.  Cache the shared C library instance so a
        # status refresh does not reinitialize the controller repeatedly.
        # ``_tcp`` is kept static for callers that only need FK, while state()
        # uses the instance cache below.
        return [float(v) for v in Controller().command(
            "fk " + " ".join(f"{value:.7f}" for value in q)
        )["tcp"]]

    def _fk(self, q):
        if self._controller is None:
            self._controller = Controller()
        return [float(v) for v in self._controller.command(
            "fk " + " ".join(f"{value:.7f}" for value in q)
        )["tcp"]]

    def state(self):
        source, detail, q, target, velocity, effort, mode = self._raw_state()
        fault = int(source.get("fault", source.get("last_fault", 0)) or 0)
        if fault < 0:
            fault = 0
        return {
            "mode": mode,
            "enabled": bool(source.get("power", False)),
            "locked": mode in ("LOCKED", "FAULT"),
            "fault": fault,
            "fault_axis": int(source.get("axis", source.get("lift_axis", 0)) or 0),
            "q_deg": q,
            "target_deg": target,
            "tcp": self._fk(q),
            "drive_state": [
                int(v) for v in (detail or {}).get("reply_state", [0] * 6)
            ],
            "velocity_rad_s": velocity,
            "effort_nm": effort,
            "tool_rev": TOOL_REV,
            "zone_rev": ZONE_REV,
            "at_ms": self._now_ms(),
            "source": "hardware",
        }

    def axis(self, axis):
        if type(axis) is not int or not 1 <= axis <= 6:
            raise ProtocolBridgeError("arguments")
        state = self.state()
        i = axis - 1
        return {
            "axis": axis,
            "mode_id": 2,  # current desk image uses POS_VEL
            "q_deg": state["q_deg"][i],
            "target_deg": state["target_deg"][i],
            "velocity_rad_s": state["velocity_rad_s"][i],
            "effort_nm": state["effort_nm"][i],
            "drive_state": state["drive_state"][i],
            "mos_c": None,
            "motor_c": None,
            "current_a": None,
            "timeout_ticks": 2000,
            "source": "desk-telemetry",
        }

    def _versions(self, args):
        if args.get("tool_rev") != TOOL_REV or args.get("zone_rev") != ZONE_REV:
            raise ProtocolBridgeError(
                "stale_config", {"tool_rev": TOOL_REV, "zone_rev": ZONE_REV}
            )

    def _check_path(self, start, target):
        start = np.asarray(start, dtype=float)
        target = np.asarray(target, dtype=float)
        if start.shape != (6,) or target.shape != (6,) or not np.isfinite(target).all():
            raise ProtocolBridgeError("arguments")
        try:
            clearance = desk_run.DeskCheck().path(start, target)
        except (ValueError, RuntimeError, KeyError) as exc:
            raise ProtocolBridgeError("path", {"message": str(exc)[:160]}) from exc
        return [float(v) for v in target], float(clearance)

    def plan(self, args):
        self._versions(args)
        source, _, start, _, _, _, _ = self._raw_state()
        kind = args["kind"]
        if kind == "MOVEJ":
            target = [float(v) for v in args["q_deg"]]
            end_tcp = self._fk(target)
        elif kind == "MOVEP":
            target, end_tcp = desk_run.pose_plan_near(
                args["xyz_mm"], args["rpy_deg"], start, max_joint_delta=180.0
            )
            target = [float(v) for v in target]
        else:
            raise ProtocolBridgeError(
                "unsupported", {"kind": kind, "detail": "MOVEL 需走原生 planner"}
            )
        target, _ = self._check_path(start, target)
        requested = args.get("duration_s", 8.0)
        duration_ms = desk_run.minimum_duration_ms(start, target, int(float(requested) * 1000))
        duration_ms = max(1000, min(120000, ((duration_ms + 7) // 8) * 8))
        plan_id = f"p{secrets.token_hex(8)}"
        self._plans[plan_id] = _Plan(
            plan_id, [float(v) for v in start], target, duration_ms,
            [float(v) for v in end_tcp], kind, self._now_ms()
        )
        return {
            "plan_id": plan_id,
            "tool_rev": TOOL_REV,
            "zone_rev": ZONE_REV,
            "kind": kind,
            "start_deg": [float(v) for v in start],
            "end_deg": target,
            "end_tcp": [float(v) for v in end_tcp],
            "duration_s": duration_ms / 1000.0,
            "segments": 1,
            "clearance_mm": None,
            "expires_ms": self._now_ms() + 120000,
        }

    def execute(self, plan_id):
        plan = self._plans.pop(plan_id, None)
        if plan is None:
            raise ProtocolBridgeError("plan_missing")
        current = self.state()["q_deg"]
        # Revalidate against the live pose.  This avoids executing a plan made
        # before a manual adjustment or a completed hold.
        target, _ = self._check_path(current, plan.end_deg)
        task_id = f"t{secrets.token_hex(8)}"
        try:
            usb = self._open()
            status = self._command("desk-status")
            if (
                status.get("state") == "running"
                and status.get("phase") == 5
                and status.get("power")
            ):
                report = desk_run.next_target(usb, target, plan.duration_ms)
            else:
                report = desk_run.execute(usb, target, plan.duration_ms)
            task = {
                "task_id": task_id,
                "state": "DONE",
                "fault": 0,
                "target_deg": target,
                "report": report,
                "finished_ms": self._now_ms(),
            }
        except (OSError, TimeoutError, RuntimeError, ValueError, KeyError) as exc:
            task = {
                "task_id": task_id,
                "state": "FAILED",
                "fault": 1,
                "error": str(exc)[:200],
                "target_deg": target,
                "finished_ms": self._now_ms(),
            }
            self._tasks[task_id] = task
            raise ProtocolBridgeError("task_failed", task) from exc
        self._tasks[task_id] = task
        return {"task_id": task_id, "state": "DONE", "accepted": True}

    def task(self, task_id):
        task = self._tasks.get(task_id)
        if task is None:
            raise ProtocolBridgeError("task_missing")
        return dict(task)

    def request(self, op, args=None, *, session=None):
        """Process one validated v1 operation and return its result object."""
        args = {} if args is None else dict(args)
        if op == "HELLO":
            return self.hello()
        if session != self.session:
            raise ProtocolBridgeError("session")
        if op == "STATE":
            return self.state()
        if op == "GET_TOOL":
            return {"tool_rev": TOOL_REV, "tool": catalog_tool("bare")}
        if op == "GET_ZONE":
            return {"zone_rev": ZONE_REV, "source": "config/zones.json"}
        if op == "ENABLE":
            # The desk protocol performs physical enable atomically with a
            # submitted job.  ENABLE therefore only performs a live preflight.
            self._command("desk-status")
            self._ready = True
            return {"ready": True, "enabled": False, "physical_enable": "on_execute"}
        if op == "AXIS":
            return self.axis(args.get("axis"))
        if op == "FK":
            if args.get("tool_rev") != TOOL_REV:
                raise ProtocolBridgeError("stale_config")
            return {"tcp": self._fk(args["q_deg"]), "tool_rev": TOOL_REV}
        if op == "IK":
            if args.get("tool_rev") != TOOL_REV:
                raise ProtocolBridgeError("stale_config")
            current = self.state()["q_deg"]
            target, tcp = desk_run.pose_plan_near(
                args["xyz_mm"], args["rpy_deg"], current, max_joint_delta=180.0
            )
            return {"q_deg": target, "tcp": tcp, "tool_rev": TOOL_REV}
        if op == "PLAN":
            return self.plan(args)
        if op == "EXECUTE":
            return self.execute(args["plan_id"])
        if op == "TASK":
            return self.task(args["task_id"])
        if op == "STOP":
            return {"state": "STOPPED", "status": desk_run.stop(self._open())}
        if op == "DISABLE":
            return {"state": "DISABLED", "status": desk_run.release(self._open())}
        if op == "CLEAR_FAULT":
            return {"status": self._command("desk-clear")}
        raise ProtocolBridgeError("unsupported", {"op": op})

    def handle(self, request):
        """Return a protocol-v1 response envelope for a Python request dict.

        This is the boundary used by desktop integrations.  The caller can
        serialize the returned dict with :func:`protocol_v1_wire.dumps` or
        adapt it to another local transport.  It does not write binary bytes
        to the MCU because the current firmware image exposes only its ASCII
        CDC shell.
        """
        if not isinstance(request, dict):
            return {"v": 1, "id": 0, "op": "", "ok": False, "error": "arguments"}
        request_id = request.get("id", 0)
        op = request.get("op", "")
        header = {"v": 1, "id": request_id, "op": op, "session": self.session}
        try:
            # Reuse the published schema and duplicate-key checks when this
            # adapter is called from a JSON boundary.
            from protocol_v1_wire import decode_request

            checked = decode_request(dumps(request))
            data = self.request(
                checked["op"], checked["args"], session=checked.get("session")
            )
            return dict(header, ok=True, data=data)
        except ProtocolBridgeError as exc:
            return dict(header, ok=False, error=exc.code, detail=exc.detail)
        except (ValueError, TypeError, KeyError, RuntimeError) as exc:
            return dict(header, ok=False, error="arguments", detail={"message": str(exc)[:160]})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--json-lines",
        action="store_true",
        help="从 stdin 读取一行一个 control-v1 JSON 请求，并输出 JSON 回包",
    )
    args = parser.parse_args()
    if not args.json_lines:
        parser.error("当前桥接入口只接受 --json-lines")
    bridge = DeskProtocolBridge()
    try:
        for line in sys.stdin:
            if not line.strip():
                continue
            try:
                request = json.loads(line)
            except (TypeError, ValueError):
                reply = {"v": 1, "id": 0, "op": "", "ok": False, "error": "arguments"}
            else:
                reply = bridge.handle(request)
            print(json.dumps(reply, ensure_ascii=False, separators=(",", ":")), flush=True)
    finally:
        bridge.close()


if __name__ == "__main__":
    main()

