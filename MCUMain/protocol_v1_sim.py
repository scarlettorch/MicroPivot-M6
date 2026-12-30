"""An isolated v1 device for testing hosts against the M6 model.

One in-memory stream, one model and one explicit virtual clock per instance.
There is no wall-clock worker or physical transport. In the default profile
the motion operations are absent, just as in the published no-power example.
"""

from collections import OrderedDict
import math
import secrets

import mujoco as mj
import numpy as np

from m6 import ROOT, set_tool
from model.generate import LIMIT_DEG
from planning import rpy, tool_command, vector
from protocol_v1_planner import PlanError, forward, inverse, plan
from protocol_v1_wire import (
    MAX_PAYLOAD,
    FrameDecoder,
    RequestError,
    decode_request,
    dumps,
    encode_frame,
)
from tool_profiles import normalize_tool
from trace_path import samples_rad
from zones import ZoneChecker, validate_zones

READ_PLAN = (
    "HELLO",
    "STATE",
    "FK",
    "IK",
    "GET_TOOL",
    "SET_TOOL",
    "GET_ZONE",
    "SET_ZONE",
    "PLAN",
    "SUBSCRIBE",
)
VIRTUAL_ONLY = (
    "ENABLE",
    "HEARTBEAT",
    "EXECUTE",
    "TASK",
    "STOP",
    "ESTOP",
    "DISABLE",
)
PERIOD = 5
HEARTBEAT = 50
LEASE = 250
PLAN_TTL = 10000


class Reject(ValueError):
    def __init__(self, code, **detail):
        super().__init__(code)
        self.code = code
        self.detail = detail


def _token():
    return secrets.token_hex(8)


def _keep_recent(mapping, key, value, *, limit=32):
    mapping[key] = value
    if len(mapping) > limit:
        mapping.popitem(last=False)


class VirtualM6:
    def __init__(self, q_deg, *, virtual_motion=False):
        vector(q_deg, 6, 180)
        if any(abs(q) > lim for q, lim in zip(q_deg, LIMIT_DEG)):
            raise ValueError("joint_limit")
        self.model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
        self.checker = ZoneChecker(self.model)
        self.data = mj.MjData(self.model)
        self.substeps = round(0.005 / self.model.opt.timestep)
        if not math.isclose(self.model.opt.timestep * self.substeps, 0.005):
            raise ValueError("model timestep")
        self.data.qpos[:] = self.data.ctrl[:] = np.radians(q_deg)
        mj.mj_forward(self.model, self.data)
        self.ops = READ_PLAN + (VIRTUAL_ONLY if virtual_motion is True else ())
        self.tool = self.spec = None
        self.tool_rev = self.zone_rev = 0
        self.now = self.tx_seq = self.invalid = 0
        self.rx = FrameDecoder()
        self.pending = []
        self.fault = None
        self.disconnect()

    def disconnect(self):
        """Discard unfinished input, tasks, setpoints and permissions on link loss."""
        self.rx.reset()
        self.session = self.plan = self.active = self.refs = None
        self.cache = OrderedDict()
        self.tasks = OrderedDict()
        self.high = self.event_seq = self.period = self.deadline = 0
        self.pending.clear()
        if self._valid_feedback():
            self._freeze()
        else:
            self.fault = "feedback"
        self.mode = "FAULT" if self.fault else "LOCKED"

    def _freeze(self):
        # Freezing virtual time/velocity is specific to this simulator. It
        # predicts neither brake distance nor the effect of removing power.
        self.data.ctrl[:] = self.data.qpos
        self.data.qvel[:] = 0
        mj.mj_forward(self.model, self.data)

    @property
    def enabled(self):
        return self.mode not in ("LOCKED", "FAULT")

    @property
    def q(self):
        q = np.rad2deg(self.data.qpos)
        if not np.all(np.isfinite(q)) or np.any(np.abs(q) > np.array(LIMIT_DEG) + 1e-5):
            raise Reject("feedback")
        return np.clip(q, -np.array(LIMIT_DEG), LIMIT_DEG).tolist()

    def _valid_feedback(self):
        d = self.data
        tip = d.site("tcp")
        return np.all(np.abs(d.qpos) <= self.model.jnt_range[:, 1] + 1e-7) and all(
            np.isfinite(values).all()
            for values in (d.qvel, d.ctrl, d.qfrc_actuator, tip.xpos, tip.xmat)
        )

    def _lost_feedback(self):
        self.fault = "feedback"
        self.plan = None
        self.mode = "FAULT"
        self.deadline = self.period = 0
        if self.active:
            self._transition("FAILED", error=self.fault)

    def state(self):
        if not self._valid_feedback():
            self._lost_feedback()
            raise Reject("feedback")
        d = self.data
        tip = d.site("tcp")
        return dict(
            at_ms=self.now,
            mode=self.mode,
            enabled=self.enabled,
            locked=not self.enabled,
            fault=self.fault,
            q_deg=self.q,
            target_deg=np.rad2deg(d.ctrl).tolist() if self.enabled else None,
            tcp=(tip.xpos * 1000).tolist() + rpy(tip.xmat.reshape(3, 3)),
            velocity_rad_s=d.qvel.tolist(),
            effort_nm=d.qfrc_actuator.tolist(),
            drive_state=[int(self.enabled)] * 6,
            current_a=None,
            current_source="none",
            tool_rev=self.tool_rev,
            zone_rev=self.zone_rev,
            task_id=self.active,
        )

    def _wire(self, payload):
        self.tx_seq = (self.tx_seq + 1) & 0xFFFFFFFF
        return encode_frame(
            payload, self.tx_seq, reply=True, timestamp_ms=self.now & 0xFFFFFFFF
        )

    def _event(self, event, data):
        self.event_seq += 1
        self.pending.append(
            dumps(
                dict(
                    v=1,
                    id=0,
                    session=self.session,
                    event=event,
                    seq=self.event_seq,
                    at_ms=self.now,
                    data=data,
                )
            )
        )

    def _drain(self):
        output = b"".join(self._wire(data) for data in self.pending)
        self.pending.clear()
        return output

    def feed(self, stream: bytes) -> bytes:
        """Run one or more transactions, including any events after each reply."""
        output = bytearray()
        for raw in self.rx.feed(stream):
            reply = self._request(raw)
            if reply is not None:
                output.extend(self._wire(reply))
            output.extend(self._drain())
        return bytes(output)

    def _request(self, raw):
        invalid = None
        try:
            req = decode_request(raw)
        except RequestError as exc:
            self.invalid += 1
            invalid, req = exc.code, exc.request or {}
        i, op = req.get("id"), req.get("op")
        if (
            type(i) is not int
            or not 0 < i <= 0xFFFFFFFF
            or not isinstance(op, str)
            or not op.isascii()
            or not 1 <= len(op) <= 64
        ):
            return None
        header = dict(v=1, id=i, op=op, session=None)

        def failure(code, **detail):
            return dumps(
                dict(
                    header,
                    ok=False,
                    error=code,
                    **({"detail": detail} if detail else {}),
                )
            )

        if op == "HELLO":
            if invalid:
                return failure(invalid)
            if not self.session:
                self.session = _token()
            elif self.cache.get(i, (None,))[0] != raw:
                return failure("busy")
        elif not self.session or req.get("session") != self.session:
            return failure("session")
        header["session"] = self.session
        if i in self.cache:
            old, reply = self.cache[i]
            return reply if raw == old else failure("id_conflict")
        if i <= self.high:
            return failure("id_expired")
        self.high = i
        try:
            if invalid:
                raise Reject(invalid)
            if op not in self.ops:
                raise Reject("unsupported")
            data = self._handle(op, req["args"], i)
            reply = dumps(dict(header, ok=True, data=data))
            if len(reply) > MAX_PAYLOAD:
                raise Reject("too_large")
        except (Reject, PlanError) as exc:
            reply = failure(exc.code, **exc.detail)
            if len(reply) > MAX_PAYLOAD:
                reply = failure("too_large")
        _keep_recent(self.cache, i, (raw, reply))
        return reply

    def _versions(self, args, need_zone=True):
        if not self.tool_rev:
            raise Reject("tool_invalid")
        if need_zone and not self.zone_rev:
            raise Reject("zone_invalid")
        if args["tool_rev"] != self.tool_rev or (
            need_zone and args["zone_rev"] != self.zone_rev
        ):
            raise Reject("stale_config", tool_rev=self.tool_rev, zone_rev=self.zone_rev)

    def _config(self, op, args):
        tool = op.endswith("TOOL")
        version = self.tool_rev if tool else self.zone_rev
        readback = (
            dict(tool_rev=version, tool=self.tool)
            if tool
            else dict(zone_rev=version, spec=self.spec)
        )
        if op.startswith("GET"):
            return readback
        if self.mode != "LOCKED":
            raise Reject("busy")
        if version != args["expected_rev"] or version == 0xFFFFFFFF:
            raise Reject(
                "stale_config",
                **({"tool_rev": version} if tool else {"zone_rev": version}),
            )
        try:
            if tool:
                value = normalize_tool(args["tool"])
                tool_command(value)
                result = dict(tool_rev=version + 1, tool=value)
            else:
                value = validate_zones(args["spec"])
                result = dict(zone_rev=version + 1, spec=value)
        except (ValueError, OverflowError):
            raise Reject("tool_invalid" if tool else "zone_invalid") from None
        # Check the largest possible readback before mutating any state.
        if (
            len(
                dumps(
                    dict(
                        v=1,
                        id=0xFFFFFFFF,
                        session=self.session,
                        op=op,
                        ok=True,
                        data=result,
                    )
                )
            )
            > MAX_PAYLOAD
        ):
            raise Reject("too_large")
        if tool:
            set_tool(self.model, 0, value)
            mj.mj_forward(self.model, self.data)
            self.tool, self.tool_rev = value, version + 1
        else:
            self.spec, self.zone_rev = value, version + 1
        self.plan = None
        return result

    def _handle(self, op, args, req_id):
        if op == "HELLO":
            virtual = "EXECUTE" in self.ops
            return dict(
                device="MicroPivot-M6",
                source="simulator",
                actuation=False,
                profile="m6-v1-virtual" if virtual else "m6-v1-draft",
                ops=self.ops,
                max_payload=MAX_PAYLOAD,
                request_timeout_ms=3000,
                heartbeat_ms=HEARTBEAT if virtual else 0,
                lease_ms=LEASE if virtual else 0,
            )
        if (
            op in ("ENABLE", "EXECUTE", "PLAN", "IK", "HEARTBEAT")
            and not self._valid_feedback()
        ):
            self._lost_feedback()
            raise Reject("feedback")
        if op == "STATE":
            return self.state()
        if op == "SUBSCRIBE":
            self.period = args["period_ms"]
            self.next_event = self.now + self.period
            return dict(period_ms=self.period)
        if op in ("GET_TOOL", "SET_TOOL", "GET_ZONE", "SET_ZONE"):
            return self._config(op, args)
        if op in ("FK", "IK"):
            self._versions(args, False)
            if op == "FK":
                return dict(
                    tcp=forward(args["q_deg"], self.tool), tool_rev=self.tool_rev
                )
            return dict(
                start_deg=self.q,
                solutions_deg=inverse(
                    self.q, self.tool, args["xyz_mm"] + args["rpy_deg"]
                ),
                tool_rev=self.tool_rev,
            )
        if op == "PLAN":
            if self.mode not in ("LOCKED", "READY"):
                raise Reject("busy")
            self._versions(args)
            self.plan = None
            if self.data.ncon:
                raise Reject("collision")
            outcome = plan(self.q, self.tool, self.spec, args, self.checker)
            try:
                refs = np.concatenate(
                    [samples_rad(x, self.tool) for x in outcome["legs"]]
                )
            except ValueError as exc:
                raise Reject(str(exc)) from None
            record = dict(
                plan_id=_token(),
                expires_ms=self.now + PLAN_TTL,
                start_deg=self.q,
                tool_rev=self.tool_rev,
                zone_rev=self.zone_rev,
                **{
                    k: outcome[k]
                    for k in ("end_deg", "end_tcp", "duration_s", "segments")
                },
            )
            self.plan = record, refs
            return record
        if op == "TASK":
            for task in reversed(self.tasks.values()):
                if all(task[k] == v for k, v in args.items()):
                    return task
            raise Reject("unknown_task")
        if op == "ENABLE":
            if self.mode != "LOCKED":
                raise Reject("busy" if self.enabled else "fault")
            self._versions(dict(tool_rev=self.tool_rev, zone_rev=self.zone_rev))
            if (
                self.data.ncon
                or not self.checker.check(self.spec, [self.q], self.tool)["ok"]
            ):
                raise Reject("collision")
            self.deadline = self.now + LEASE
            self.mode = "READY"
        elif op == "HEARTBEAT":
            if not self.enabled:
                raise Reject("locked")
            self.deadline = self.now + LEASE
            return dict(at_ms=self.now, lease_ms=LEASE)
        elif op == "EXECUTE":
            if self.mode != "READY":
                raise Reject("busy" if self.enabled else "locked")
            if not self.plan or self.plan[0]["plan_id"] != args["plan_id"]:
                raise Reject("plan_expired")
            record, refs = self.plan
            self.plan = None
            if self.now >= record["expires_ms"]:
                raise Reject("plan_expired")
            self._versions(record)
            if max(abs(a - b) for a, b in zip(record["start_deg"], self.q)) > 0.001:
                raise Reject("start_changed")
            self.active, self.refs, self.index = _token(), refs, 0
            self.mode = "RUNNING"
            self._transition("ACCEPTED", req_id)
            return dict(task_id=self.active, status="ACCEPTED")
        elif op in ("STOP", "ESTOP", "DISABLE"):
            self._stop(op)
            if op == "STOP":
                return dict(mode=self.mode)
            if op == "ESTOP":
                return dict(mode=self.mode, locked=not self.enabled)
        else:
            raise Reject("unsupported")
        return dict(mode=self.mode, enabled=self.enabled, locked=not self.enabled)

    def _transition(self, status, execute_id=None, error=None):
        if execute_id is None:
            execute_id = self.tasks[self.active]["execute_id"]
        task = dict(
            task_id=self.active,
            execute_id=execute_id,
            status=status,
            at_ms=self.now,
            error=error,
        )
        terminal = status in ("CANCELLED", "DONE", "FAILED")
        # Keep 32 *terminal* tasks even while another one is in flight.
        _keep_recent(self.tasks, self.active, task, limit=32 if terminal else 33)
        self._event("TASK", task)
        if terminal:
            self.active = self.refs = None

    def _stop(self, reason):
        self.plan = None
        if not self._valid_feedback():
            self._lost_feedback()
            return
        if self.active:
            self._transition(
                "CANCELLED" if reason in ("STOP", "ESTOP", "DISABLE") else "FAILED",
                error=reason.lower(),
            )
        if reason == "STOP" and self.enabled:
            # Hold the measured position, then wait until velocities settle.
            self.mode = "STOPPING"
            self.stable = self.elapsed = 0
            self.data.ctrl[:] = self.data.qpos
        else:
            self.deadline = 0
            self._freeze()
            self.mode = "FAULT" if self.fault else "LOCKED"

    def _tick(self):
        if not self.enabled:
            return
        if not self._valid_feedback():
            self._lost_feedback()
            return
        if self.now >= self.deadline:
            self._stop("lease_expired")
            return
        if self.mode == "READY":
            return
        d = self.data
        if self.mode == "RUNNING":
            if self.index == 0:
                self._transition("RUNNING")
            d.ctrl[:] = self.refs[self.index]
            self.index += 1
        mj.mj_step(self.model, d, nstep=self.substeps)
        mj.mj_forward(self.model, d)
        if not self._valid_feedback():
            self._lost_feedback()
            return
        if d.ncon:
            self.fault = "collision"
        if self.fault:
            self._stop(self.fault)
            return
        if self.mode == "RUNNING":
            if self.index == len(self.refs):
                self.mode = "SETTLING"
                self._transition("SETTLING")
                self.stable = self.elapsed = 0
            return
        self.elapsed += PERIOD
        settled = max(abs(d.qpos - d.ctrl)) < 0.0005 and max(abs(d.qvel)) < 0.001
        self.stable = self.stable + PERIOD if settled else 0
        if self.stable >= 50:
            if self.active:
                self._transition("DONE")
            self.mode = "READY"
        elif self.elapsed >= 2000:
            self.fault = "tracking"
            self._stop(self.fault)

    def advance(self, ms=PERIOD):
        """Advance the deterministic clock. The caller must supply heartbeats."""
        if type(ms) is not int or ms < 0 or ms % PERIOD or ms > 120000:
            raise ValueError("expected 0..120000 ms in 5 ms increments")
        for _ in range(ms // PERIOD):
            self.now += PERIOD
            self._tick()
            if self.period and self.now >= self.next_event:
                self.next_event += self.period
                try:
                    state = self.state()
                except Reject:
                    self.period = 0
                else:
                    self._event("STATE", state)
        return self._drain()
