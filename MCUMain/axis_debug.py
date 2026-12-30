"""Axis-level telemetry and a separate, local-only MuJoCo maintenance fixture."""

import ctypes as ct
import math
import secrets
import time

import mujoco as mj
import numpy as np

from m6 import F6, FP, ROOT
from planning import vector

ACTIONS = ("hold", "jog", "stop", "disable", "refresh")
MODES = ("disabled", "hold", "jog")
REASONS = (None, "jog_limit", "joint_limit", "lease_expired", "disabled", "feedback_fault")
ERRORS = (None, "invalid_request", "stale_revision", "axis_busy", "hold_required", "feedback_fault")


def failure(reason):
    return dict(ok=False, actuation=False, motion_permitted=False, error=reason)


def joint_limits(model):
    return np.degrees(model.jnt_range).round(4).tolist()


def live_state(state, model):
    """Format fresh data. This adapter never receives a device handle."""
    if not state.get("ok"):
        return failure(state.get("error", "feedback_fault"))
    if (state.get("source") != "can_readonly" or state.get("mode") != "readonly"
            or state.get("actuation", False) is not False):
        return failure("feedback_fault")
    try:
        angles = vector(state["q_deg"], 6, 180)
        speed = vector(state["velocity_rad_s"], 6, 30)
        effort = vector(state["effort_nm"], 6, 28)
        states = state["drive_state"]
        if len(states) != 6 or len(state["axes"]) != 6:
            raise ValueError
        rows = []
        for i, row in enumerate(state["axes"]):
            if (row.get("ok") is not True or row.get("source") != "can_readonly"
                    or row.get("actuation", False) is not False or row.get("fault")
                    or row.get("error") or type(row["id"]) is not int or row["id"] != i + 1
                    or any(type(row[k]) is not int or row[k] < 0 for k in
                           ("drive_state", "mode_id", "timeout_ticks", "mos_c", "motor_c"))
                    or type(states[i]) is not int or row["drive_state"] != states[i]):
                raise ValueError
            rows.append(dict(id=i + 1, q_deg=angles[i], velocity_rad_s=speed[i],
                             effort_nm=effort[i], current_a=None, drive_state=states[i],
                             timeout_ticks=row["timeout_ticks"], mode_id=row["mode_id"],
                             mos_c=row["mos_c"], motor_c=row["motor_c"]))
        return dict(ok=True, source="can_readonly", actuation=False, motion_permitted=False,
                    control="readonly", axes=rows, selected=None, mode="readonly", target_deg=None,
                    revision=0, reason="live_readonly", limits_deg=joint_limits(model))
    except (ValueError, KeyError, TypeError, AttributeError, OverflowError):
        return failure("feedback_fault")


class _Session(ct.Structure):
    _fields_ = [
        ("last_us", ct.c_uint64), ("expires_us", ct.c_uint64), ("jog_us", ct.c_uint64),
        ("revision", ct.c_uint32), ("axis", ct.c_uint32), ("mode", ct.c_uint32),
        ("reason", ct.c_uint32), ("start_deg", ct.c_float), ("target_deg", ct.c_float),
        ("direction", ct.c_int32),
    ]


def _now_us():
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME) // 1000


class AxisFixture:
    """One active simulated motor, nonselected joints mechanically fixed.

    Masked actuators produce no servo torque. The simulated fixture constrains
    all six joints when disabled. This class has no hardware transport.
    """

    def __init__(self, initial=None, clock=_now_us):
        self.mj = mj
        self.clock = clock
        self.lib = ct.CDLL(str(ROOT / "build/libm6_axis_debug.so"))
        p, u = ct.POINTER(_Session), ct.c_uint32
        self.lib.m6_debug_init.argtypes = [p, u]
        self.lib.m6_debug_init.restype = None
        self.lib.m6_debug_tick.argtypes = [p, ct.c_uint64, FP]
        self.lib.m6_debug_tick.restype = None
        self.lib.m6_debug_event.argtypes = [p, ct.c_uint64, FP, u, u, u, ct.c_int]
        self.lib.m6_debug_event.restype = ct.c_int
        self.session = _Session()
        self.lib.m6_debug_init(ct.byref(self.session), secrets.randbits(30) + 1)
        m = self.model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
        self.data = d = mj.MjData(m)
        if (m.nq != 6 or m.nu != 6 or not math.isclose(m.opt.timestep, 0.001)
                or not np.array_equal(m.actuator_trnid[:, 0], np.arange(6))):
            raise ValueError("axis_model")
        m.actuator_group[:] = range(6)
        # An isolated fixture. A pose cannot establish contact with a table.
        m.opt.disableflags |= int(mj.mjtDisableBit.mjDSBL_CONTACT)
        self.limits = joint_limits(m)
        if initial is not None:
            q = vector(initial["q_deg"], 6, 180)
            if any(not lo <= v <= hi for v, (lo, hi) in zip(q, self.limits)):
                raise ValueError("joint_limit")
            d.qpos[:] = np.radians(q)
        self._mask()
        mj.mj_forward(m, d)

    def _mask(self):
        selected = self.session.axis
        self.model.opt.disableactuator = 63 ^ ((1 << (selected - 1)) if selected else 0)
        self.data.ctrl[:] = 0
        if selected:
            self.data.ctrl[selected - 1] = math.radians(self.session.target_deg)

    def _sync(self, now):
        self.lib.m6_debug_tick(ct.byref(self.session), now, F6(*np.degrees(self.data.qpos)))
        self._mask()
        if not self.session.axis:
            self.data.qvel[:] = 0

    def tick(self):
        self._sync(self.clock())
        m, d = self.model, self.data
        fixed = np.arange(1, 7) != self.session.axis
        anchor = d.qpos[fixed].copy()
        for _ in range(5):
            mj.mj_step(m, d)
            d.qpos[fixed] = anchor
            d.qvel[fixed] = 0
        mj.mj_forward(m, d)

    def snapshot(self):
        self._sync(self.clock())
        m, d, s = self.model, self.data, self.session
        mj.mj_forward(m, d)
        rows = [dict(id=i+1, q_deg=math.degrees(d.qpos[i]), velocity_rad_s=float(d.qvel[i]),
                     effort_nm=float(d.qfrc_actuator[i]), current_a=None,
                     drive_state=int(i+1 == s.axis), timeout_ticks=None, mode_id=None,
                     motor_c=None, mos_c=None) for i in range(6)]
        return dict(ok=True, source="mujoco", actuation=False, motion_permitted=False,
                    control="simulation", axes=rows, selected=s.axis or None,
                    mode=MODES[s.mode], target_deg=s.target_deg if s.axis else None,
                    revision=s.revision, reason=REASONS[s.reason], limits_deg=self.limits)

    def request(self, body):
        if not isinstance(body, dict):
            return failure("invalid_request")
        action = body.get("action")
        keys = {"action", "axis", "revision"}
        if action == "jog":
            keys.add("direction")
        direction = body.get("direction", 0)
        if (set(body) != keys or action not in ACTIONS or type(body["axis"]) is not int
                or not 1 <= body["axis"] <= 6 or type(body["revision"]) is not int
                or not 0 <= body["revision"] < 2**32 or type(direction) is not int
                or (action == "jog" and direction not in (-1, 1))):
            return failure("invalid_request")
        s = self.session
        rc = self.lib.m6_debug_event(ct.byref(s), self.clock(), F6(*np.degrees(self.data.qpos)),
                                     body["revision"], body["axis"], ACTIONS.index(action), direction)
        self._mask()
        if rc:
            # An automatic limit transition can happen between two requests.
            # Report the new hold without renewing with a stale revision.
            if (rc == 2 and s.mode == 1 and s.reason in (1, 2) and body["axis"] == s.axis
                    and body["revision"] + 1 == s.revision and action in ("refresh", "stop")):
                return self.snapshot()
            return failure(ERRORS[rc])
        return self.snapshot()

