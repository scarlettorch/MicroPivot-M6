"""Read-only USB telemetry projected onto the MuJoCo model, without dynamics."""

from pathlib import Path
import errno
import math
import time

import mujoco as mj
import numpy as np

from m6 import USB, set_tool
from commission import diagnostic_response, wrist_info
from planning import preview, rotation, tool_command


def posture(model, data):
    """Read-only geometry aid. Never authorizes a trial or infers support."""
    jac = np.empty((6, 6))
    mj.mj_jacSite(model, data, jac[:3], jac[3:], model.site("tcp").id)
    # The position rows are in metres. Normalize by model reach before
    # comparing singular values of translational and angular rows.
    jac[:3] /= 0.42768
    singular = np.linalg.svd(jac, compute_uv=False)
    pitch = np.degrees(np.arccos(np.clip(data.xaxis[-1, 2], -1.0, 1.0)))
    return dict(
        j6_from_up_deg=round(float(pitch), 2),
        jacobian_rank=int(np.linalg.matrix_rank(jac)),
        near_singularity=bool(singular[-1] < 0.01 * singular[0]),
    )


class Live:
    def __init__(self, device):
        self.device = device
        self.mj = mj
        self.model = mj.MjModel.from_xml_path(
            str(Path(__file__).parent / "model/m6.xml")
        )
        self.data = mj.MjData(self.model)
        self.last = 0
        self.axes = []
        self.usb = None
        self.heartbeat_ms = None
        self.api = None
        self.firmware = None
        self.wrist_phase = None

    def close(self):
        if self.usb:
            self.usb.port.close()
            self.usb = None
        self.axes = []
        self.heartbeat_ms = None
        self.api = None
        self.firmware = None
        self.wrist_phase = None

    def read(self, cmd):
        reply = self.usb.command(cmd)
        if (
            isinstance(reply, dict)
            and reply.get("ok") is False
            and reply.get("error") == "can_read"
        ):
            raise ValueError("can_read")
        if cmd == "lift-plan" and reply == {"ok": False, "error": "line_failed"}:
            raise ValueError("line_failed")
        if (
            not isinstance(reply, dict)
            or reply.get("ok") is not True
            or reply.get("source") != "can_readonly"
            or not diagnostic_response(cmd, reply)
            or reply.get("fault")
            or reply.get("error")
        ):
            raise ValueError(f"Unexpected {cmd} reply: {reply}")
        return reply

    def connect(self):
        if self.usb is None:
            self.usb = USB(self.device)
            info = self.read("info")
            if not wrist_info(info) and ("api" in info or "actuation" in info) and (
                info.get("api") != 9 or info.get("actuation") is not False
            ):
                raise ValueError("unsupported_firmware")
            self.api = info.get("api", 8)
            self.firmware = info.get("firmware")
            self.wrist_phase = info.get("wrist_phase")
            self.heartbeat_ms = info.get("heartbeat_ms")

    def plan(self, request):
        state = self.snapshot()
        if not state.get("ok"):
            return state
        try:
            return preview(request, state, self.usb.command if self.api == 9 else None)
        except (OSError, KeyError, AttributeError, TypeError, ValueError) as exc:
            self.close()
            return {"ok": False, "error": str(exc)}

    def set_profile(self, profile):
        """Use an existing software lease, read back, and never replay a write."""
        command = tool_command(profile)
        state = self.snapshot()
        if not state.get("ok"):
            return state
        if state.get("estop") is not False or state.get("drive_state") != [0] * 6:
            return {"ok": False, "error": "estop"}
        try:
            if self.api == 8:
                if set(profile) != {"length_mm"}:
                    return {"ok": False, "error": "requires_v9"}
                length = profile["length_mm"]
                if round(length, 3) != length:
                    return {"ok": False, "error": "requires_v9"}
                ack = self.usb.command(f"tool {length:.3f}")
                if ack != {"ok": True, "tool_um": round(length * 1000)}:
                    raise ValueError("bad_tool_ack")
                actual = self.read("state")
                if abs(actual["tool_mm"] - length) > 0.0001:
                    raise ValueError("bad_tool_readback")
                return {
                    "ok": True,
                    "source": "can_readonly",
                    "tool_mm": actual["tool_mm"],
                }
            ack = self.read(command)
            actual = self.read("tool-info")["tool"]
            expect = (
                profile
                if "tcp" in profile
                else {"id": 0, "tcp": [0, 0, profile["length_mm"], 0, 0, 0]}
            )
            mass = expect.get("mass_g")
            if (
                ack["tool"] != actual
                or actual["id"] != expect["id"]
                or math.dist(actual["tcp"], expect["tcp"]) > 0.0001
                or (
                    actual["mass_g"] is not None
                    if mass is None
                    else not math.isclose(actual["mass_g"], mass, rel_tol=1e-6)
                )
            ):
                raise ValueError("bad_tool_readback")
            return {"ok": True, "source": "can_readonly", "tool": actual}
        except (OSError, KeyError, TypeError, ValueError):
            self.close()
            return {"ok": False, "error": "unconfirmed"}

    def heartbeat(self):
        """A heartbeat may extend an active MCU lease, never open a new one."""
        if self.usb is None or self.heartbeat_ms != 750:
            return {"ok": False, "error": "no_session"}
        try:
            reply = self.read("heartbeat")
            if reply.get("heartbeat_ms") != self.heartbeat_ms:
                raise ValueError("wrong heartbeat reply")
            return reply
        except (OSError, ValueError, TypeError):
            self.close()
            return {"ok": False, "error": "unconfirmed"}

    def interlock(self, cmd):
        """Only the MCU's software latch. Never forward arbitrary browser input."""
        if cmd not in ("estop", "reset-estop"):
            raise ValueError("unsupported interlock operation")
        try:
            self.connect()
            reply = self.read(cmd)
            # A delayed info/state response can also carry an estop flag.
            if set(reply) != {"ok", "source", "estop"} or reply["estop"] is not (
                cmd == "estop"
            ):
                raise ValueError("MCU latch not confirmed")
            return reply
        except (OSError, ValueError, TypeError):
            self.close()
            return {"ok": False, "error": "unconfirmed"}

    def snapshot(self, *, fixture=False, locked_wrist=False):
        try:
            started = time.monotonic()
            self.connect()
            if fixture or locked_wrist:
                # Recheck the board as well as the motors. A drive can have
                # power-cycled while the USB session stayed open.
                from commission import check_info

                info = self.read("info")
                if (self.api != 9 or check_info(info) != 9
                        or info.get("firmware") != self.firmware):
                    raise ValueError("live_required")
                self.wrist_phase = info.get("wrist_phase")
                if locked_wrist and (not wrist_info(info) or self.wrist_phase != "locked"):
                    raise ValueError("wrist_not_locked")
            if fixture or not self.axes or time.monotonic() - self.last > 5:
                axes = []
                for i in range(1, 7):
                    axis = self.read(f"axis {i}")
                    if type(axis.get("id")) is not int or axis["id"] != i:
                        raise ValueError(f"J{i} 轴回包序号不符")
                    axes.append(axis)
                self.axes = axes
                self.last = time.monotonic()
            state = self.read("state")
            self.data.qpos[:] = np.radians(state["q_deg"])
            set_tool(self.model, state["tool_mm"], state.get("tool"))
            mj.mj_forward(self.model, self.data)
            error = math.dist(state["tcp"][:3], self.data.site("tcp").xpos * 1000)
            if not math.isfinite(error) or error > 0.01:
                raise ValueError("MCU and MuJoCo TCP disagree")
            if not np.allclose(
                rotation(state["tcp"][3:]),
                self.data.site("tcp").xmat.reshape(3, 3),
                atol=2e-5,
            ):
                raise ValueError("MCU and MuJoCo orientations disagree")
            if fixture and time.monotonic() - started >= 0.25:
                raise ValueError("六轴复读时间过长，工装预检已失效")
            return dict(
                state,
                api=self.api,
                firmware=self.firmware,
                wrist_phase=self.wrist_phase,
                posture=posture(self.model, self.data),
                axes=self.axes,
                fk_error_mm=error,
                heartbeat_ms=self.heartbeat_ms,
            )
        except (OSError, ValueError, KeyError, TypeError, OverflowError, np.linalg.LinAlgError) as exc:
            self.close()
            if isinstance(exc, OSError) and exc.errno == errno.ENOENT:
                return {"ok": False, "error": "usb_missing"}
            return {"ok": False, "error": str(exc)}
