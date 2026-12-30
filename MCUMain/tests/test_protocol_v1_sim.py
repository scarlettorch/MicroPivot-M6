"""Exercise only the in-memory v1 endpoint and its explicit simulation clock."""

import json
import math
from pathlib import Path
import unittest

from protocol_v1_sim import VirtualM6
from protocol_v1_wire import MAX_PAYLOAD, FrameDecoder, dumps, encode_frame
from tool_profiles import catalog_tool, make_tool


ROOT = Path(__file__).resolve().parents[1]
CAPTURE = json.loads((ROOT / "docs/verify-arm-20261223-0049.json").read_text())
Q = CAPTURE["q_deg"]
EXAMPLES = json.loads((ROOT.parent / "protocol/examples/control-v1.json").read_text())
WRITES = {
    row["request"]["op"]: row["request"]["args"]
    for row in EXAMPLES["cases"]
    if row["request"]["op"].startswith("SET_")
}
SPEC = WRITES["SET_ZONE"]["spec"]
MOVE = dict(
    kind="MOVEJ", q_deg=[Q[0] + 0.05, *Q[1:]], duration_s=0.5, tool_rev=1, zone_rev=1
)


class SimulatorTest(unittest.TestCase):
    def connect(self, *, virtual=True):
        self.sim = VirtualM6(Q, virtual_motion=virtual)
        self.hello()

    def hello(self):
        self.session = None
        self.serial = self.seq = 0
        self.capabilities = self.call("HELLO")
        self.assertRegex(self.session, r"^[a-zA-Z0-9_-]{1,64}$")
        self.assertIs(self.capabilities["actuation"], False)
        self.assertEqual(self.capabilities["source"], "simulator")
        self.assertEqual(self.capabilities["max_payload"], MAX_PAYLOAD)
        self.greeting = self.last

    def request(self, op, args=None, **override):
        r = dict(v=1, id=self.serial + 1, op=op, args={} if args is None else args)
        if op != "HELLO":
            r["session"] = self.session
        return dumps(r | override)

    def packets(self, stream):
        decoder = FrameDecoder(reply=True)
        result = decoder.feed(stream)
        self.assertEqual(decoder.dropped, 0)
        self.assertEqual(sum(len(encode_frame(raw)) for raw in result), len(stream))
        return result

    def single(self, raw, seq=100):
        [reply] = self.packets(self.sim.feed(encode_frame(raw, seq)))
        return reply

    def events(self, packets):
        result = []
        for raw in packets:
            event = json.loads(raw)
            self.seq += 1
            self.assertEqual(event["seq"], self.seq)
            self.assertEqual(
                (event["v"], event["id"], event["session"]), (1, 0, self.session)
            )
            self.assertIn(event["event"], ("TASK", "STATE"))
            self.assertEqual(event["at_ms"], event["data"]["at_ms"])
            result.append(event)
        return result

    def advance(self, ms):
        return self.events(self.packets(self.sim.advance(ms)))

    def call(self, op, args=None, *, error=None, event=None, **override):
        raw = self.request(op, args, **override)
        self.serial += 1
        first, *extra = self.packets(self.sim.feed(encode_frame(raw, self.serial)))
        self.last = raw, first
        reply = json.loads(first)
        self.assertEqual((reply["v"], reply["id"], reply["op"]), (1, self.serial, op))
        if op == "HELLO" and not error:
            self.session = reply["session"]
        self.assertEqual(reply["session"], self.session)
        self.assertIs(reply["ok"], error is None, reply)
        self.assertEqual(reply.get("error"), error, reply)
        self.assertEqual(len(extra), int(event is not None))
        if event:
            [message] = self.events(extra)
            self.assertEqual(message["event"], "TASK")
            self.task = message["data"]
            self.assertEqual(self.task["status"], event)
        return reply.get("detail") if error else reply["data"]

    def configure(self):
        self.assertEqual(self.call("SET_TOOL", WRITES["SET_TOOL"])["tool_rev"], 1)
        self.assertEqual(self.call("SET_ZONE", WRITES["SET_ZONE"])["zone_rev"], 1)

    def test_tool_type_height_and_center_drive_kinematics(self):
        from protocol_v1_planner import forward

        self.connect()
        self.configure()
        suction = catalog_tool("suction")
        changed = self.call(
            "SET_TOOL", dict(expected_rev=1, tool=suction)
        )
        self.assertEqual(changed, dict(tool_rev=2, tool=suction))
        state = self.call("STATE")
        self.assertEqual(state["tool_rev"], 2)
        self.assertLess(
            math.dist(state["tcp"], forward(state["q_deg"], suction)), 1e-4
        )
        self.call(
            "PLAN",
            dict(
                kind="MOVEJ",
                q_deg=[Q[0] + 0.05, *Q[1:]],
                duration_s=0.5,
                tool_rev=2,
                zone_rev=1,
            ),
        )
        measured = make_tool("probe", height_mm=59.8, center_mm=[0, 0])
        self.assertEqual(measured, catalog_tool("probe"))
        self.assertEqual(
            self.call("SET_TOOL", dict(expected_rev=2, tool=measured))["tool_rev"], 3
        )
        bad = dict(suction, center_mm=[0, 0, 79.2])
        self.call("SET_TOOL", dict(expected_rev=3, tool=bad), error="tool_invalid")

    def launch(self):
        self.plan = self.call("PLAN", MOVE)["plan_id"]
        self.assertEqual(self.call("ENABLE")["mode"], "READY")
        accepted = self.call("EXECUTE", dict(plan_id=self.plan), event="ACCEPTED")
        self.execute = self.serial
        self.assertEqual(self.task["execute_id"], self.execute)
        self.assertEqual(
            accepted, dict(task_id=self.task["task_id"], status="ACCEPTED")
        )
        self.assertIsNone(self.task["error"])

    def assert_locked(self):
        state = self.call("STATE")
        self.assertTrue(state["locked"])
        self.assertFalse(state["enabled"])
        self.assertEqual(state["mode"], "LOCKED")
        self.assertEqual(state["drive_state"], [0] * 6)
        self.assertIsNone(state["target_deg"])
        self.assertIsNone(state["task_id"])
        return state

    def test_unprivileged_capabilities_and_rejected_motion(self):
        self.connect(virtual=False)
        self.assertEqual(self.capabilities["heartbeat_ms"], 0)
        self.assertEqual(self.capabilities["lease_ms"], 0)
        self.configure()
        plan = self.call("PLAN", MOVE)
        for op in (
            "ENABLE",
            "HEARTBEAT",
            "EXECUTE",
            "DISABLE",
            "ESTOP",
            "STOP",
            "CLEAR_FAULT",
        ):
            self.assertNotIn(op, self.capabilities["ops"])
            args = dict(plan_id=plan["plan_id"]) if op == "EXECUTE" else {}
            self.call(op, args, error="unsupported")
        self.assertEqual(self.advance(500), [])
        state = self.assert_locked()
        self.assertLess(math.dist(state["q_deg"], Q), 1e-10)
        self.assertIsNone(state["current_a"])
        self.assertEqual(state["current_source"], "none")

    def test_ownership_before_cache_and_counter(self):
        self.connect()
        raw, reply = self.greeting
        self.assertEqual(self.single(raw, 12345), reply)
        self.assertEqual(
            json.loads(self.single(self.request("HELLO")))["error"], "busy"
        )
        self.call("STATE")
        for number in (self.serial, 0xFFFFFFFF):
            wrong = self.request("STATE", id=number, session="not-the-owner")
            denied = json.loads(self.single(wrong))
            self.assertIsNone(denied["session"])
            self.assertEqual(denied["error"], "session")
        self.assert_locked()
        self.call("STATE", v=0, error="version")
        self.call("STATE", dict(extra=True), error="arguments")
        self.call("UNKNOWN", error="unsupported")
        self.call("TASK", dict(task_id="none"), error="unknown_task")
        self.call("TASK", dict(execute_id=1), error="unknown_task")
        self.assert_locked()

    def test_raw_replay_is_not_json_equality_and_cache_window_is_32(self):
        self.connect()
        self.call("SET_TOOL", WRITES["SET_TOOL"])
        raw, original = self.last
        self.assertEqual(self.single(raw, 999), original)
        changed = b" " + raw
        self.assertEqual(json.loads(changed), json.loads(raw))
        self.assertEqual(json.loads(self.single(changed))["error"], "id_conflict")
        for _ in range(31):
            self.assertEqual(self.call("GET_TOOL")["tool_rev"], 1)
        self.assertEqual(self.single(raw), original)
        self.call("STATE")
        self.assertEqual(json.loads(self.single(raw))["error"], "id_expired")
        req = self.request("STATE", id=0xFFFFFFFF)
        self.assertTrue(json.loads(self.single(req))["ok"])
        self.assertEqual(
            json.loads(self.single(self.request("STATE")))["error"], "id_expired"
        )

    def test_fragmented_and_corrupt_requests_do_not_reserve_ids(self):
        self.connect()
        good = encode_frame(self.request("SET_TOOL", WRITES["SET_TOOL"]))
        corrupt = good[:-1] + bytes([good[-1] ^ 1])
        self.assertEqual(self.sim.feed(corrupt + encode_frame(b"[]") + good[:5]), b"")
        self.assertEqual(self.sim.invalid, 1)
        self.assertEqual(self.sim.rx.dropped, 1)
        query = encode_frame(self.request("GET_TOOL", id=self.serial + 2))
        a, b = map(json.loads, self.packets(self.sim.feed(good[5:] + query)))
        self.assertEqual(a["data"], b["data"])
        self.assertEqual(a["data"]["tool_rev"], 1)

    def test_revision_checks_and_configuration_atomicity(self):
        self.connect()
        self.call("ENABLE", error="tool_invalid")
        denied, error = self.last
        self.call("PLAN", MOVE, error="tool_invalid")
        self.assertEqual(self.call("GET_TOOL"), dict(tool_rev=0, tool=None))
        self.assertEqual(self.call("GET_ZONE"), dict(zone_rev=0, spec=None))
        tool = dict(
            id=42,
            type="fixture",
            height_mm=64,
            center_mm=[48, 0, 64],
            tcp=[48, 0, 64, 10, 20, 30],
            radius_mm=10,
            mass_g=100,
        )
        first = self.call("SET_TOOL", dict(expected_rev=0, tool=tool))
        self.call("ENABLE", error="zone_invalid")
        self.call("PLAN", MOVE, error="zone_invalid")
        zone = self.call("SET_ZONE", WRITES["SET_ZONE"])
        self.assertEqual(self.single(denied), error)  # Even a rejection is cached.
        tcp = self.assert_locked()["tcp"]
        self.assertEqual(first, dict(tool=tool, tool_rev=1))
        self.assertEqual(zone, dict(spec=SPEC, zone_rev=1))
        for case in EXAMPLES["semantic_rejections"]:
            op = case["request"]["op"]
            args = dict(case["request"]["args"], expected_rev=1)
            self.call(op, args, error=case["error"])
            self.call(op, WRITES[op], error="stale_config")
        self.assertEqual(self.call("GET_TOOL"), first)
        self.assertEqual(self.call("GET_ZONE"), zone)
        self.assertEqual(self.assert_locked()["tcp"], tcp)
        for key in ("tool_rev", "zone_rev"):
            detail = self.call("PLAN", MOVE | {key: 2}, error="stale_config")
            self.assertEqual(detail, dict(tool_rev=1, zone_rev=1))
        self.call("FK", dict(tool_rev=2, q_deg=Q), error="stale_config")

    def test_zone_that_fits_request_but_not_readback_is_never_committed(self):
        self.connect()
        self.configure()
        box = dict(SPEC["keepouts"][0], name="界")
        args = dict(expected_rev=1, spec=dict(SPEC, keepouts=[box]))
        box["name"] += "x" * (MAX_PAYLOAD - len(self.request("SET_ZONE", args)))
        self.assertEqual(len(self.request("SET_ZONE", args)), MAX_PAYLOAD)
        self.call("SET_ZONE", args, error="too_large")
        self.assertEqual(self.call("GET_ZONE"), dict(zone_rev=1, spec=SPEC))

    def test_plan_replacement_timeout_and_config_changes(self):
        self.connect()
        self.configure()
        old = self.call("PLAN", MOVE)
        self.call("EXECUTE", dict(plan_id=old["plan_id"]), error="locked")
        self.advance(old["expires_ms"])
        self.call("ENABLE")
        self.call("EXECUTE", dict(plan_id=old["plan_id"]), error="plan_expired")
        self.call("DISABLE")
        updated = MOVE.copy()
        for op, key in (("SET_TOOL", "tool_rev"), ("SET_ZONE", "zone_rev")):
            old = self.call("PLAN", updated)
            self.call(op, dict(WRITES[op], expected_rev=1))
            updated[key] = 2
            self.call("ENABLE")
            self.call("EXECUTE", dict(plan_id=old["plan_id"]), error="plan_expired")
            self.call("DISABLE")
        old = self.call("PLAN", updated)
        new = self.call("PLAN", updated)
        self.assertNotEqual(old["plan_id"], new["plan_id"])
        self.call("ENABLE")
        self.call("EXECUTE", dict(plan_id=old["plan_id"]), error="plan_expired")
        self.call("EXECUTE", dict(plan_id=new["plan_id"]), event="ACCEPTED")

    def test_stop_and_lease_loss_invalidate_unconsumed_plans(self):
        self.connect()
        self.configure()
        for stop in ("STOP", "ESTOP", "DISABLE", "timeout"):
            draft = self.call("PLAN", MOVE)
            self.call("ENABLE")
            if stop == "timeout":
                self.assertEqual(self.advance(self.capabilities["lease_ms"]), [])
            else:
                self.call(stop)
            if stop == "STOP":
                self.assertEqual(self.advance(100), [])
                self.assertEqual(self.call("STATE")["mode"], "READY")
            else:
                self.assert_locked()
                self.call("ENABLE")
            self.call("EXECUTE", dict(plan_id=draft["plan_id"]), error="plan_expired")
            self.call("DISABLE")

    def test_collision_and_duration_rejected_without_issuing_plan(self):
        self.connect()
        self.configure()
        detail = self.call("PLAN", dict(MOVE, duration_s=0.01), error="duration")
        self.assertGreater(detail["min_s"], 0.01)
        block = dict(name="阻挡", min=[-500, -500, -80], max=[500, 500, 600])
        self.call("SET_ZONE", dict(expected_rev=1, spec=dict(SPEC, keepouts=[block])))
        detail = self.call("PLAN", dict(MOVE, zone_rev=2), error="collision")
        self.assertEqual(detail["zone"], block["name"])
        self.assertLessEqual(detail["clearance_mm"], 0)
        self.call("ENABLE", error="collision")
        self.assert_locked()

    def test_repeated_heartbeat_and_enable_do_not_extend_the_lease(self):
        self.connect()
        self.configure()
        self.assertEqual(self.capabilities["heartbeat_ms"], 50)
        self.assertEqual(self.capabilities["lease_ms"], 250)
        self.call("HEARTBEAT", error="locked")
        self.launch()
        [running] = self.advance(50)
        self.assertEqual(running["data"]["status"], "RUNNING")
        self.assertEqual(self.call("HEARTBEAT"), dict(at_ms=50, lease_ms=250))
        hb, reply = self.last
        self.assertEqual(self.advance(245), [])
        self.assertEqual(self.single(hb), reply)
        self.assertEqual(self.call("STATE")["mode"], "RUNNING")
        [failed] = self.advance(5)
        self.assertEqual(failed["at_ms"], 300)
        self.assertEqual(failed["data"]["status"], "FAILED")
        self.assertEqual(failed["data"]["error"], "lease_expired")
        self.assertEqual(
            self.call("TASK", dict(execute_id=self.execute)), failed["data"]
        )
        self.call("HEARTBEAT", error="locked")
        self.assert_locked()
        self.call("ENABLE")
        enable, ack = self.last
        self.advance(245)
        self.assertEqual(self.single(enable), ack)
        self.advance(5)
        self.assert_locked()

    def test_stop_cancels_task_and_replay_cannot_resume_it(self):
        self.connect()
        self.configure()
        self.assertEqual(self.call("STOP"), dict(mode="LOCKED"))
        self.launch()
        execute, accepted = self.last
        self.advance(25)
        for op in ("SET_TOOL", "SET_ZONE"):
            self.call(op, dict(WRITES[op], expected_rev=1), error="busy")
        self.call("PLAN", MOVE, error="busy")
        self.call("EXECUTE", dict(plan_id=self.plan), error="busy")
        self.assertEqual(self.call("STOP", event="CANCELLED"), dict(mode="STOPPING"))
        self.assertEqual(self.task["error"], "stop")
        self.assertEqual(self.advance(100), [])
        self.assertEqual(self.call("STATE")["mode"], "READY")
        self.assertEqual(self.single(execute), accepted)
        self.assertEqual(
            self.call("TASK", dict(task_id=self.task["task_id"])), self.task
        )
        self.assertEqual(self.call("TASK", dict(execute_id=self.execute)), self.task)
        self.call("EXECUTE", dict(plan_id=self.plan), error="plan_expired")
        self.call("CLEAR_FAULT", error="unsupported")
        self.assertIsNone(self.call("STATE")["task_id"])
        self.call("DISABLE")
        self.assert_locked()
        self.launch()
        self.call("ESTOP", event="CANCELLED")
        self.assertEqual(self.task["error"], "estop")
        self.assertTrue(self.call("ESTOP")["locked"])
        self.assert_locked()

    def test_32_terminal_tasks_are_retained_while_another_is_active(self):
        self.connect()
        self.configure()
        history = []
        for _ in range(32):
            self.launch()
            self.call("DISABLE", event="CANCELLED")
            self.assertEqual(self.task["error"], "disable")
            history.append(self.task)
        self.launch()
        self.assertEqual(self.call("TASK", dict(execute_id=self.execute)), self.task)
        for terminal in history:
            reply = self.call("TASK", dict(execute_id=terminal["execute_id"]))
            self.assertEqual(reply, terminal)
        self.call("DISABLE", event="CANCELLED")
        self.assertEqual(
            self.call("TASK", dict(task_id=history[1]["task_id"])), history[1]
        )

    def test_disconnect_discards_partial_frame_lease_subscriptions_and_tasks(self):
        self.connect()
        self.configure()
        self.call("SUBSCRIBE", dict(period_ms=50))
        self.launch()
        old_session = self.session
        old = self.request("HEARTBEAT")
        self.assertEqual(self.sim.feed(encode_frame(old)[:-1]), b"")
        self.sim.disconnect()
        self.assertEqual(self.advance(500), [])
        self.assertEqual(json.loads(self.single(old))["error"], "session")
        self.hello()
        self.assertNotEqual(self.session, old_session)
        self.assertEqual(json.loads(self.single(old))["error"], "session")
        self.assert_locked()
        self.call("TASK", dict(execute_id=self.execute), error="unknown_task")
        self.call("ENABLE")
        self.call("EXECUTE", dict(plan_id=self.plan), error="plan_expired")
        self.call("SUBSCRIBE", dict(period_ms=50))
        [event] = self.advance(50)
        self.assertEqual(event["seq"], 1)

    def test_subscription_cadence_cancel_and_clock_validation(self):
        self.connect()
        for bad in (-5, 3, 5.0, False, 120005):
            with self.assertRaises(ValueError):
                self.sim.advance(bad)
        for bad in (49, 1001):
            self.call("SUBSCRIBE", dict(period_ms=bad), error="arguments")
        self.assertEqual(self.call("SUBSCRIBE", dict(period_ms=50)), dict(period_ms=50))
        raw, reply = self.last
        self.assertEqual(self.advance(45), [])
        self.assertEqual(self.single(raw), reply)
        events = self.advance(105)
        self.assertEqual([e["at_ms"] for e in events], [50, 100, 150])
        self.assertTrue(all(e["event"] == "STATE" for e in events))
        self.assertEqual(events[-1]["data"], self.call("STATE"))
        self.call("SUBSCRIBE", dict(period_ms=1000))
        self.assertEqual(self.advance(995), [])
        self.assertEqual(self.advance(5)[0]["at_ms"], 1150)
        self.call("SUBSCRIBE", dict(period_ms=0))
        self.assertEqual(self.advance(2000), [])

    def test_feedback_failure_never_emits_stale_telemetry(self):
        self.connect()
        self.configure()
        self.call("SUBSCRIBE", {"period_ms": 50})
        self.launch()
        self.advance(45)
        self.sim.data.qvel[1] = float("nan")
        [failed] = self.advance(5)
        self.assertEqual(failed["data"]["status"], "FAILED")
        self.assertEqual(failed["data"]["error"], "feedback")
        self.call("STATE", error="feedback")
        self.assertEqual(self.advance(500), [])
        self.sim.data.qvel[1] = 0
        self.assertEqual(self.call("STATE")["mode"], "FAULT")
        self.call("ENABLE", error="fault")
        self.assertEqual(
            self.call("TASK", {"execute_id": self.execute}), failed["data"]
        )
