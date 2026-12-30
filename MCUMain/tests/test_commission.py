"""Drive the production USB client with saved replies and a RAM-only serial port."""

import contextlib
import copy
import io
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import commission
from m6 import Controller, F6, ROOT
from planning import tool_command


class CommissionTests(unittest.TestCase):
    def setUp(self):
        self.record = json.loads((ROOT / "docs/can-bench-v8.json").read_text())
        self.axes = json.loads((ROOT / "docs/j6-contact-snapshot.json").read_text())["axes"]
        self.commands = []
        self.serial = self.enterContext(patch("serial.Serial"))
        self.port = self.serial.return_value
        self.port.in_waiting = 0
        self.port.write.side_effect = self.send
        self.port.read_until.side_effect = self.receive
        self.enterContext(patch("commission.time.sleep"))

    def send(self, packet):
        self.assertTrue(packet.startswith(b"m6 ") and packet.endswith(b"\r"))
        self.commands.append(packet[3:-1].decode("ascii"))
        return len(packet)

    def receive(self, terminator, size):
        cmd = self.commands[-1]
        if cmd == "state":
            key = "start" if self.commands.count(cmd) == 1 else "end"
            result = self.record[key]
        elif cmd.startswith("axis "):
            result = self.axes[int(cmd[5:]) - 1]
        elif cmd in ("bench-fast", "bench-full"):
            result = self.record["runs"][int(cmd == "bench-full")]
        elif cmd in ("info", "lift-plan"):
            result = self.record[cmd]
        else:
            self.fail(f"Unexpected USB command {cmd!r}")
        raw = json.dumps(result, separators=(",", ":")).encode() + b"\r\n"
        self.assertLessEqual(len(raw), size)
        return raw

    def run_check(self, *, bench=False, complete=False):
        self.commands.clear()
        self.port.reset_mock()
        report = commission.run("test-usb", bench)
        self.port.close.assert_called()
        self.assertEqual(report["diagnostics_complete"], complete, report["blockers"])
        self.assertEqual(bool(report["blockers"]), not complete)
        json.dumps(report, allow_nan=False)
        return report

    def v9(self):
        # Synthesize v9 fields via the shared C model and recorded joint angles.
        self.record["info"].update(api=9, actuation=False)
        for axis, sign in zip(self.axes, (1, 1, 1, 1, -1, 1)):
            axis["sign"] = sign
        local = Controller()
        tool = {"id": 41234, "tcp": [4, -5, 10, -7, 45, 8], "mass_g": 5}
        config = local.command(tool_command(tool))
        for name in ("start", "end"):
            state = self.record[name]
            pose = local.command("fk " + " ".join(map(str, state["q_deg"])))
            state.update(tool=tool, tool_mm=config["tool_mm"], tcp=pose["tcp"])
        q = F6(*map(math.radians, self.record["end"]["q_deg"]))
        local.lib.m6_step(0.005, q, None, None, None)
        self.record["lift-plan"] = dict(local.command("lift-plan"), source="can_readonly")

    def test_v8_local_plan_only(self):
        result = self.run_check(complete=True)
        self.assertLess(result["max_fk_error_mm"], 0.01)
        self.assertEqual(result["last_valid_state"], self.record["end"])
        self.assertEqual(result["timeout_ticks"], [2000] * 6)
        self.assertAlmostEqual(
            result["plan"]["end_tcp"][2] - self.record["end"]["tcp"][2], 5, delta=0.011
        )
        self.assertEqual(set(self.commands), {"info", "state", *(f"axis {i}" for i in range(1, 7))})
        self.assertGreaterEqual(self.commands.count("state"), 12)
        for i in range(1, 7):
            self.assertGreaterEqual(self.commands.count(f"axis {i}"), 2)

    def test_v8_bench_bounded_and_fail_fast(self):
        self.run_check(bench=True, complete=True)
        self.assertEqual(
            [c for c in self.commands if c.startswith("bench")], ["bench-fast", "bench-full"]
        )
        self.assertEqual(self.commands[-1], "info")
        for delta in (dict(overruns=1), dict(max_us=5000), dict(reads_per_cycle=12), dict(cycles=118)):
            with self.subTest(delta=delta), patch.dict(self.record["runs"][0], delta):
                self.run_check(bench=True)
                self.assertEqual(self.commands[-1], "bench-fast")

    def test_v9_plan_checked_against_full_tool_fk(self):
        self.v9()
        result = self.run_check(complete=True)
        self.assertEqual(self.commands.count("lift-plan"), 1)
        self.assertEqual(result["plan"], self.record["lift-plan"])
        for delta in (
            dict(actuation=True),
            dict(duration_s=1),
            dict(start_deg=[0] * 6),
            dict(end_tcp=[0] * 6),
        ):
            with self.subTest(delta=delta), patch.dict(self.record["lift-plan"], delta):
                self.run_check(bench=True)
                self.assertEqual(self.commands[-1], "lift-plan")
        self.axes[4]["sign"] = 1
        self.run_check()
        self.assertEqual(self.commands[-1], "axis 5")

    def test_v9_bad_or_changing_tool_blocks_plan(self):
        self.v9()
        for delta in (
            dict(tool=None),
            dict(tool_mm=0),
            dict(tool=dict(self.record["end"]["tool"], mass_g=100)),
            dict(tool=dict(self.record["end"]["tool"], tcp=[0, 0, 81, 0, 0, 0])),
        ):
            with self.subTest(delta=delta), patch.dict(self.record["end"], delta):
                self.run_check(bench=True)
                self.assertEqual(self.commands[-1], "state")

    def test_source_lock_bus_and_api_before_axis_reads(self):
        for delta in (
            dict(source="mujoco"),
            dict(source="loopback"),
            dict(source="timeout_setup"),
            dict(ok=1),
            dict(estop=False),
            dict(estop=1),
            dict(bus_error=-1),
            dict(bitrate=100),
            dict(heartbeat_ms=0),
            dict(api=9),
            dict(api=10, actuation=False),
            dict(api=9, actuation=True),
        ):
            with self.subTest(delta=delta), patch.dict(self.record["info"], delta):
                self.run_check(bench=True)
                self.assertEqual(self.commands, ["info"])

    def test_each_register_is_required(self):
        for delta in (
            dict(drive_state=1),
            dict(drive_state=8),
            dict(master=1),
            dict(id=6),
            dict(mode_id=2),
            dict(ratio=40),
            dict(pvt_max=[12.5, 30, 28]),
            dict(xout_rad=0.87),
            dict(velocity_rad_s=0.1),
            dict(pm_rad=12.5),
            dict(effort_nm=float("nan")),
            dict(source="loopback"),
        ):
            with self.subTest(delta=delta), patch.dict(self.axes[4], delta):
                self.run_check(bench=True)
                self.assertEqual(self.commands[-1], "axis 5")

    def test_timeout_lost_on_power_cycle_and_changed_mid_run(self):
        self.run_check(complete=True)
        for a in self.axes:
            a["timeout_ticks"] = 0
        blocked = self.run_check(bench=True)
        self.assertEqual(blocked["timeout_ticks"], [0] * 6)
        self.assertEqual(blocked["last_axis_sweep"]["q_deg"], [a["q_deg"] for a in self.axes])
        self.assertNotIn("plan", blocked)
        self.assertIn("100 ms", blocked["blockers"][0])
        self.assertEqual(self.commands[-1], "axis 6")
        for a in self.axes:
            a["timeout_ticks"] = 2000

        def power_cycle(seconds):
            self.axes[2]["timeout_ticks"] = 0

        with patch("commission.time.sleep", side_effect=power_cycle):
            blocked = self.run_check(bench=True)
        self.assertIn("J3=0", blocked["blockers"][0])
        self.assertNotIn("bench-fast", self.commands)

    def test_feedback_changes_fail_closed(self):
        for delta in (
            dict(mode="fault"),
            dict(fault="bad"),
            dict(estop=False),
            dict(drive_state=[False] * 6),
            dict(drive_state=[0, 0, 0, 0, 0, 1]),
            dict(velocity_rad_s=[0.051] * 6),
            dict(tool_mm=12),
            dict(q_deg=[0] * 6),
            dict(effort_nm=[0] * 5),
            dict(tcp=[0] * 6),
            dict(q_deg=[float("inf")] * 6),
        ):
            with self.subTest(delta=delta), patch.dict(self.record["end"], delta):
                self.run_check(bench=True)
                self.assertEqual(self.commands[-1], "state")
        self.record["end"] = copy.deepcopy(self.record["start"])
        self.assertIn("warning", self.run_check(complete=True))

    def test_transport_failures_and_delays_do_not_retry(self):
        self.port.in_waiting = 1
        self.run_check()
        self.assertEqual(self.commands, ["info"])
        self.port.in_waiting = 0
        with patch("commission.time.monotonic", side_effect=[0, 0, 1, 1.01, 1.41]):
            self.run_check()
            self.assertEqual(self.commands, ["info", "axis 1"])
        self.port.read_until.side_effect = [b'{"ok":true}']
        self.run_check()
        self.assertEqual(self.commands, ["info"])

    def test_device_required_and_new_report_even_on_disconnect(self):
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            commission.main([])
        self.serial.assert_not_called()
        self.serial.side_effect = OSError("device absent")
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "report.json"
            args = ["--device", "test-usb", "--report", str(path)]
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(commission.main(args), 1)
            report = json.loads(path.read_text())
            self.assertIn("device absent", report["blockers"][0])
            self.assertEqual(report["log"], [])
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                commission.main(args)
            self.serial.assert_called_once()
