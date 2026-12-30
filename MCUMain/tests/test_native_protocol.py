"""End-to-end offline tests of the actual MCU application dispatcher and PC client."""

import ctypes
from threading import Event
import json
import math
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

import desk_run
import desk_home
import joint_monitor
from protocol_v1_client import (
    NativeProtocolClient,
    Rejected,
    HOST_ID,
    protocol_device_path,
)
from protocol_v1_wire import FrameDecoder, dumps, encode_frame

ROOT = Path(__file__).resolve().parents[1]
BOARD = 0x4730129A


class Serial:
    def __init__(self, endpoint, lost=None):
        self.pending = bytearray()
        self.endpoint = endpoint
        self.lost = lost
        self.sent = []
        self.closed = False

    def reset_input_buffer(self):
        self.pending.clear()

    @property
    def in_waiting(self):
        return min(len(self.pending), 31)

    def read(self, count):
        raw = bytes(self.pending[:count])
        del self.pending[:count]
        return raw

    def close(self):
        self.closed = True

    def write(self, raw):
        assert raw[6] == 1
        if raw[5] == 3:
            assert FrameDecoder(
                frame_type=3, source=HOST_ID, destination=0xFFFFFFFF
            ).feed(raw) == [b""]
            self.pending += self.endpoint.frame(raw)
        else:
            (payload,) = FrameDecoder(source=HOST_ID, destination=BOARD).feed(raw)
            self.sent.append(payload)
            req = json.loads(payload)
            if req["op"] == "TASK":
                self.endpoint.lib.progress()
            response = self.endpoint.frame(raw)
            result = json.loads(response[34:])
            if req["op"] != self.lost:
                # A valid event and unrelated responses may precede our reply.
                for wrong in (dict(result, id=0), dict(result, op="UNRELATED")):
                    self.pending += encode_frame(dumps(wrong), source=BOARD, reply=True)
                self.pending += response
        return len(raw)


class NativeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.tmp.cleanup)
        lib = Path(cls.tmp.name) / "controller.so"
        kin = ROOT.parents[1] / "digital_twin/c_kinematics"
        comm = ROOT.parents[1] / "mcu_comm/lib/mcu_comm"
        sys = lib.parent / "zephyr/sys"
        sys.mkdir(parents=True)
        for header in ("device.h", "drivers/flash.h", "kvss/zms.h",
                       "storage/flash_map.h", "sys/util.h"):
            stub = sys.parent / header
            stub.parent.mkdir(exist_ok=True)
            stub.touch()
        # Substitute Zephyr IO only. All frame offsets,
        # validation and CRC coverage use the product library itself.
        (sys / "byteorder.h").write_text("""
#include <stdint.h>
#include <string.h>
#include <arpa/inet.h>
static inline uint16_t sys_get_be16(const uint8_t *p) {
    uint16_t x; memcpy(&x,p,2); return ntohs(x);
}
static inline uint32_t sys_get_be32(const uint8_t *p) {
    uint32_t x; memcpy(&x,p,4); return ntohl(x);
}
static inline void sys_put_be16(uint16_t n, uint8_t *p) {
    n=htons(n); memcpy(p,&n,2);
}
static inline void sys_put_be32(uint32_t n, uint8_t *p) {
    n=htonl(n); memcpy(p,&n,4);
}
""")
        (sys / "crc.h").write_text("""
#include <zlib.h>
#define crc32_ieee(p,n) crc32(0,p,n)
#define crc32_ieee_update(c,p,n) crc32(c,p,n)
""")
        subprocess.run(
            [
                "cc",
                "-std=c11",
                "-fPIC",
                "-shared",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-DCONFIG_MCU_COMM_MAX_PAYLOAD=1024",
                "-DM6_DESK_FIXED_TARGET",
                "-DM6_CONTROL_TEST",
                "-I" + str(lib.parent),
                "-I" + str(comm / "include"),
                "-I" + str(comm / "src"),
                str(comm / "src/protocol.c"),
                "tests/comm_fixture.c",
                "-lz",
                "-Icore",
                "-Ifirmware/src",
                "-I" + str(kin / "include"),
                "core/tool.c",
                "firmware/src/control_v1.c",
                "tests/control_v1_fixture.c",
                "core/motion.c",
                "core/workcell.c",
                str(kin / "src/arm_kinematics.c"),
                "-lm",
                "-o",
                lib,
            ],
            check=True,
            cwd=ROOT,
        )
        cls.lib = ctypes.CDLL(str(lib))
        cls.lib.control_dispatch.argtypes = (
            ctypes.c_uint32,
            ctypes.c_uint64,
            ctypes.c_char_p,
            ctypes.c_char_p,
        )
        cls.lib.control_dispatch.restype = ctypes.c_size_t
        cls.lib.loopback_frame.argtypes = (
            ctypes.c_char_p,
            ctypes.c_size_t,
            ctypes.c_uint64,
            ctypes.c_char_p,
        )
        cls.lib.loopback_frame.restype = ctypes.c_size_t
        cls.lib.fixture_tool_revision.restype = ctypes.c_uint32
        cls.lib.fixture_tool_radius_mm.restype = ctypes.c_float
        cls.now = 100

    def setUp(self):
        self.lib.reset_io()
        self.port = Serial(self)
        with patch("serial.Serial", return_value=self.port) as serial:
            self.client = NativeProtocolClient("/dev/m6-if00", timeout=0.1)
        self.assertEqual(serial.call_args.args[0], "/dev/m6-if02")
        self.addCleanup(self.client.close)

    def frame(self, packet):
        buf = ctypes.create_string_buffer(1058)
        size = self.lib.loopback_frame(packet, len(packet), self.now, buf)
        return buf.raw[:size]

    def test_c_codec_rejects_damaged_and_broadcast_data(self):
        raw = dumps(dict(v=1, id=1, op="HELLO", args={}))
        valid = encode_frame(raw, destination=BOARD, master=True)
        self.assertFalse(self.frame(valid[:-1] + b"!"))
        self.assertFalse(
            self.frame(encode_frame(raw, destination=0xFFFFFFFF, master=True))
        )
        self.assertFalse(self.frame(encode_frame(raw, destination=BOARD)))
        self.assertFalse(
            self.frame((len(valid) - 1).to_bytes(2, "big") + valid[2:] + b"!")
        )
        self.assertTrue(self.client.hello()["fixed_target"])

    def dispatch(self, raw, peer=HOST_ID):
        buf = ctypes.create_string_buffer(1024)
        size = self.lib.control_dispatch(peer, type(self).now, raw, buf)
        self.assertLess(size, 1024)
        return json.loads(buf.value) if size else None

    def test_only_node_replies_from_selected_board(self):
        for kind in (4, 1):
            decoder = FrameDecoder(
                reply=True,
                frame_type=kind,
                source=BOARD,
                destination=HOST_ID,
                device_type=2,
            )
            options = dict(reply=True, frame_type=kind, source=BOARD)
            payload = b"" if kind == 4 else b"{}"
            for override in (
                dict(master=True),
                dict(source=BOARD + 1),
                dict(device_type=3),
                dict(destination=HOST_ID + 1),
            ):
                frame = encode_frame(payload, **(options | override))
                self.assertEqual(decoder.feed(frame), [])
            self.assertEqual(decoder.feed(encode_frame(payload, **options)), [payload])

    def test_station_axis_kinematics(self):
        self.assertEqual(protocol_device_path("abc-if02"), "abc-if02")
        c = self.client
        s = c.state()
        self.assertEqual([json.loads(x)["id"] for x in self.port.sent], [1, 2])
        cfg = json.loads((ROOT / "config/workcell.json").read_text())
        self.assertEqual(c.get_zone()["spec"], cfg["spec"])
        self.assertEqual(c.profile["station"], cfg["revision"])
        self.assertEqual(c.axis(5)["sign"], -1)
        self.assertIsNone(s["target_deg"])
        self.assertIsNone(s["fault"])
        self.assertEqual(s["drive_state"], [0] * 6)
        pose = c.request("FK", dict(q_deg=s["q_deg"], tool_rev=1))["tcp"]
        args = dict(xyz_mm=pose[:3], rpy_deg=pose[3:], tool_rev=1)
        self.assertTrue(c.request("IK", args)["solutions_deg"])
        self.assertIn(
            "plan_id", c.request("PLAN", dict(args, kind="MOVEP", zone_rev=1))
        )
        self.assertEqual(self.lib.count_submissions(), 0)

    def test_tool_descriptor_updates_kinematics_state_and_executor(self):
        from protocol_v1_planner import forward
        from tool_profiles import catalog_tool

        c = self.client
        bare = catalog_tool("bare")
        suction = catalog_tool("suction")
        probe = catalog_tool("probe")
        self.assertEqual(c.get_tool(), dict(tool_rev=1, tool=bare))
        before = c.state()

        changed = c.set_tool(suction)
        self.assertEqual(changed, dict(tool_rev=2, tool=suction))
        self.assertEqual(self.lib.fixture_tool_revision(), 2)
        self.assertAlmostEqual(self.lib.fixture_tool_radius_mm(), 28.5, places=4)
        state = c.state()
        self.assertEqual(state["tool_rev"], 2)
        self.assertEqual(state["tool_type"], "suction")
        self.assertNotEqual(state["tcp"][:3], before["tcp"][:3])
        np.testing.assert_allclose(
            state["tcp"], forward(state["q_deg"], suction), atol=1e-4, rtol=0
        )
        self.assertEqual(c.hello()["tool_rev"], 2)
        self.assertEqual(c.get_tool(), dict(tool_rev=2, tool=suction))

        with self.assertRaisesRegex(Rejected, "stale_config"):
            c.request(
                "PLAN",
                dict(kind="MOVEJ", q_deg=desk_run.load_home(), duration_s=8,
                     tool_rev=1, zone_rev=1),
            )
        target_tcp = list(state["tcp"])
        target_tcp[2] += 0.5
        pose_plan = c.plan_movep(target_tcp[:3], target_tcp[3:], 8)
        self.assertEqual(pose_plan["tool_rev"], 2)
        self.assertEqual(pose_plan["segments"], 1)
        self.assertLess(math.dist(pose_plan["end_tcp"][:3], target_tcp[:3]), 0.02)
        plan = c.plan_movej(desk_run.load_home(), 8)
        self.assertEqual(plan["tool_rev"], 2)
        self.assertEqual(plan["segments"], 1)
        self.assertTrue(plan["preview_only"])
        with self.assertRaisesRegex(Rejected, "tool_unsupported"):
            c.request("ENABLE")
        with self.assertRaisesRegex(Rejected, "locked"):
            c.execute(plan["plan_id"])
        self.assertEqual(self.lib.count_submissions(), 0)
        changed = c.set_tool(probe, expected_rev=2)
        self.assertEqual(changed, dict(tool_rev=3, tool=probe))
        self.assertEqual(self.lib.fixture_tool_revision(), 3)
        fk = c.request("FK", dict(q_deg=state["q_deg"], tool_rev=3))
        np.testing.assert_allclose(
            fk["tcp"], forward(state["q_deg"], probe), atol=1e-4, rtol=0
        )
        with self.assertRaisesRegex(Rejected, "plan_expired"):
            c.execute(plan["plan_id"])

        bad = dict(probe, center_mm=[1, 0, 80], tcp=[1, 0, 80, 0, 0, 60],
                   height_mm=80)
        with self.assertRaisesRegex(ValueError, "tool_invalid"):
            c.set_tool(bad, expected_rev=3)
        with self.assertRaisesRegex(Rejected, "tool_invalid"):
            c.request("SET_TOOL", dict(tool=bad, expected_rev=3))

    def test_solve_tool_preserves_installed_tool_and_pending_plan(self):
        from protocol_v1_planner import forward
        from tool_profiles import catalog_tool, make_tool
        c = self.client
        before = c.get_tool()
        current = c.state()["q_deg"]
        plan = c.plan_movej(desk_run.load_home(), 8)
        for tool in (catalog_tool("probe"), catalog_tool("suction"),
                     make_tool("probe", height_mm=42, center_mm=[3, -5])):
            pose = forward(current, tool)
            result = c.solve_tool(tool, pose[:3], pose[3:])
            np.testing.assert_allclose(result["end_tcp"], pose, atol=0.02, rtol=0)
            self.assertGreater(result["min_s"], 0)
            self.assertEqual(c.get_tool(), before)
            self.assertEqual(self.lib.count_submissions(), 0)
        with self.assertRaisesRegex(Rejected, "stale_config"):
            c.request("SOLVE_TOOL", dict(tool=tool, xyz_mm=pose[:3], rpy_deg=pose[3:], zone_rev=2))
        c.request("ENABLE")
        with self.assertRaisesRegex(Rejected, "busy"):
            c.solve_tool(tool, pose[:3], pose[3:])
        c.execute(plan["plan_id"])
        self.assertEqual(self.lib.count_submissions(), 1)

    def test_installed_tool_never_submitted_to_bare_executor(self):
        from tool_profiles import catalog_tool

        c = self.client
        probe = catalog_tool("probe")
        c.set_tool(probe)
        start = c.state()
        target = list(start["tcp"])
        target[2] += 0.5
        with self.assertRaisesRegex(RuntimeError, "tool_unsupported"):
            c.move_pose(start["q_deg"], target[:3], target[3:], 4000, tool=probe)
        self.assertEqual(self.lib.count_submissions(), 0)

    def test_reachability_guards_j3_and_preserves_plan(self):
        c = self.client
        self.pose(desk_run.load_home())
        s = c.state()
        self.assertEqual(s["aux_state"], "closed")
        self.assertEqual(c.profile["desk_rev"], 25)
        self.assertAlmostEqual(c.profile["done_pm_deg"], 0.15)
        xyz, rpy = [13, -111, 195], s["tcp"][3:]
        for point in (xyz, [9,-122,195], [8,-117,198], [5,-124,194]):
            with self.assertRaisesRegex(Rejected, "joint_limit") as error:
                c.plan_movep(point, rpy, 10)
            self.assertEqual(error.exception.detail["axis"], 3)
        original = c.plan_movej(s["q_deg"], 8)
        for policy in ("STRICT", "KEEP_POSITION", "KEEP_ORIENTATION", "BEST_EFFORT"):
            report = c.reachability(xyz, rpy, policy=policy,
                                    position_tolerance_mm=10, orientation_tolerance_deg=5)
            self.assertFalse(report["reachable"])
            self.assertEqual(report["axis"], 3)
            self.assertEqual(report["reason"], "joint_limit")
            self.assertEqual(bool(report["candidates"]), policy != "STRICT")
            self.assertLessEqual(len(report["candidates"]), 3)
            for row in report["candidates"]:
                self.assertLessEqual(math.dist(xyz, row["xyz_mm"]), 10.00001)
                self.assertLessEqual(row["orientation_error_deg"], 5)
                if policy == "KEEP_ORIENTATION":
                    self.assertEqual(row["rpy_deg"], rpy)
                elif policy == "KEEP_POSITION":
                    self.assertEqual(row["xyz_mm"], xyz)
        self.assertFalse(c.reachability([900]*3, rpy)["reachable"])
        self.assertTrue(c.reachability(s["tcp"][:3], rpy)["reachable"])
        self.assertEqual(self.lib.count_submissions(), 0)
        self.assertEqual(c.request("ENABLE")["mode"], "READY")
        with self.assertRaisesRegex(Rejected, "busy"):
            c.reachability(xyz, rpy)
        self.assertEqual(c.execute(original["plan_id"])["status"], "ACCEPTED")
        c.request("STOP")
        c.state()

    def test_reachability_bounds_and_revisions(self):
        c = self.client
        c.hello()
        base = dict(xyz_mm=[0,-130,50], rpy_deg=[180,0,-166], tool_rev=1, zone_rev=1)
        for bad in (dict(max_candidates=4), dict(max_candidates=1.0),
                    dict(policy="AUTO_EXECUTE"), dict(position_tolerance_mm=-1),
                    dict(orientation_tolerance_deg=46), dict(extra=1)):
            with self.assertRaises(ValueError):
                c.request("REACHABILITY", base | bad)
            c.request_id += 1
            raw = dumps(dict(v=1, op="REACHABILITY", id=c.request_id, session=c.session,
                             args=base | bad))
            self.assertEqual(self.dispatch(raw)["error"], "arguments")
        with self.assertRaisesRegex(Rejected, "stale_config"):
            c.request("REACHABILITY", base | dict(zone_rev=2))
        self.assertEqual(self.lib.count_submissions(), 0)

    def test_nearby_gui_only_reads_and_rechecks(self):
        from motion_desk import query_nearby
        from home_preview import select_target
        from approach import Check
        self.pose(desk_run.load_home())
        pose = [13, -111, 195] + self.client.state()["tcp"][3:]
        with (patch("desk_run.connect", return_value=self.client),
              patch("desk_run.native_port", return_value="loopback")):
            report = query_nearby(pose, "KEEP_ORIENTATION", 10, 0)
        self.assertFalse(report["reachable"])
        row = report["candidates"][0]
        self.assertLessEqual(row["position_error_mm"], 5)
        self.assertAlmostEqual(math.dist(row["xyz_mm"], pose[:3]), row["position_error_mm"], places=4)
        self.assertEqual(row["rpy_deg"], pose[3:])
        self.assertTrue(self.port.closed)
        self.assertEqual(self.lib.count_submissions(), 0)
        self.assertEqual({json.loads(x)["op"] for x in self.port.sent},
                         {"STATE", "HELLO", "REACHABILITY"})
        stage = np.array(desk_run.load_home())
        model = Check()
        with self.assertRaisesRegex(RuntimeError, "J3"):
            select_target(model, stage=stage, xyz=pose[:3], rpy=pose[3:], desk=True)
        target = select_target(model, stage=stage, xyz=row["xyz_mm"], rpy=pose[3:], desk=True)
        np.testing.assert_allclose(target["end_tcp"][:3], row["xyz_mm"], atol=.02)
        for seed in (0, 7, 12):
            sample = select_target(model, stage=stage, point_seed=seed, desk=True)
            self.assertLessEqual(abs(sample["end_deg"][2]), desk_home.INTERIOR[2])
            self.assertIn("xyz_mm", sample["requested"])

    @patch("desk_run.time.sleep")
    def test_gui_home_then_level(self, _):
        from motion_desk import preview_native_target, execute_native_target
        c = self.client
        self.pose([-91.02801, -20.3141, 116.62982, .03276, 74.89424, -104.12058])
        with patch("desk_run.connect", return_value=c), patch.object(c.port, "close"):
            for i in range(2):
                route, goal, idx, path = preview_native_target(0, [0, -130, 50, 180, 0, -166], 9)
                self.assertGreater(len(path), idx)
                self.assertEqual(self.lib.count_submissions(), 2*i)
                self.assertEqual(route.held, bool(i))
                self.assertTrue(execute_native_target(c, route, goal)["hold"])
                self.assertEqual(self.lib.count_submissions(), 2*i+2)
                np.testing.assert_allclose(c.state()["tcp"][:3], [0, -130, 50], atol=.02)
            self.assertNotIn("DISABLE", [json.loads(x)["op"] for x in self.port.sent])

    def test_aux_diagnostic_and_confirmed_enable(self):
        for aux, message in ((-1, "异常"), (1, "断开"), (0, "锁存")):
            with self.assertRaisesRegex(RuntimeError, message):
                desk_home.check_stop(dict(aux=aux, aux_latched=True))
        c = self.client
        plan = c.plan_movej(desk_run.load_home(), 8)
        with patch.object(c, "state", return_value={"mode": "FAULT"}):
            with self.assertRaisesRegex(RuntimeError, "未发送 EXECUTE"):
                c._follow_plan(plan, 8000)
        self.assertEqual(self.lib.count_submissions(), 0)
        self.assertNotIn("EXECUTE", [json.loads(raw)["op"] for raw in self.port.sent])

    def test_live_sag_to_home_and_level_preflight(self):
        c = self.client
        self.pose([-91.02801, -20.3141, 116.62982, .03276, 74.89424, -104.12058])
        home = desk_run.load_home()
        self.assertFalse(c.plan_movej(home, 9)["preview_only"])
        self.pose(home)
        self.lib.fixture_hold()
        args = ([0,-130,50], [180,0,-166])
        result = c.reachability(*args, policy="STRICT")
        self.assertTrue(result["reachable"])
        self.assertEqual(len(result["candidates"]), 1)
        plan = c.plan_movep(*args, 9)
        np.testing.assert_allclose(plan["end_tcp"][:3], args[0], atol=.01)
        self.assertEqual(self.lib.count_submissions(), 0)

    def test_state_scan_failure_keeps_config_and_no_stale_pose(self):
        c = self.client
        previous = c.state()
        self.lib.fixture_scan_failure(1)
        with self.assertRaises(Rejected) as e:
            c.state()
        self.assertEqual(e.exception.code, "feedback")
        self.assertEqual(e.exception.detail, {"reason": "can_bus_off", "axis": 1})
        self.assertIn("limits_deg", c.get_joint_config())
        self.lib.fixture_scan_failure(0)
        self.assertGreater(c.state()["at_ms"], previous["at_ms"])
        self.assertEqual(self.lib.count_submissions(), 0)

    def test_native_snapshot(self):
        with patch("joint_monitor.time.sleep"):
            snap = joint_monitor.capture_native(self.client)
        joint_monitor.validate_native(snap)
        snap["samples"][-1]["drive_state"][3] = 1
        with self.assertRaises(RuntimeError):
            joint_monitor.validate_native(snap)

    def test_return_to_bare_snapshot_must_use_one_tool_revision(self):
        from tool_profiles import catalog_tool
        c = self.client
        c.set_tool(catalog_tool("probe"))
        with patch("joint_monitor.time.sleep"):
            with self.assertRaises(RuntimeError):
                joint_monitor.capture_native(c)
            c.set_tool(catalog_tool("bare"))
            snap = joint_monitor.capture_native(c)
        joint_monitor.validate_native(snap)
        snap["samples"][1]["tool_rev"] -= 1
        with self.assertRaises(RuntimeError):
            joint_monitor.validate_native(snap)

    def test_limit_failure_belongs_to_the_failed_task_only(self):
        c = self.client
        plan = c.plan_movej(desk_run.load_home(), 8)
        c.request("ENABLE")
        key = c.execute(plan["plan_id"])["task_id"]
        self.lib.fixture_limit_failure(4, ctypes.c_float(-.003))
        failed = c.task(key)
        self.assertEqual(failed["status"], "FAILED")
        self.assertEqual(failed["error"], "worker")
        self.assertEqual(failed["detail"], dict(reason="joint_limit", axis=4, measured_deg=-.003))
        plan = c.plan_movej(desk_run.load_home(), 8)
        c.request("ENABLE")
        other = c.execute(plan["plan_id"])["task_id"]
        self.assertNotIn("detail", c.task(other))
        self.assertEqual(c.task(other)["status"], "DONE")
        self.assertEqual(c.task(key), failed)

    def test_replay_and_task_lookup(self):
        c = self.client
        plan = c.plan_movej(desk_run.load_home(), 8)
        with self.assertRaisesRegex(Rejected, "locked"):
            c.execute(plan["plan_id"])
        c.request("ENABLE")
        reply = c.execute(plan["plan_id"])
        raw = self.port.sent[-1]
        execute_id = c.request_id
        self.assertEqual(self.dispatch(raw)["data"], reply)
        self.assertEqual(self.dispatch(raw + b" ")["error"], "id_conflict")
        self.assertEqual(self.dispatch(raw, HOST_ID + 1)["error"], "session")
        self.assertEqual(self.lib.count_submissions(), 1)
        task = c.request("TASK", dict(execute_id=execute_id))
        self.assertEqual(task["status"], "RUNNING")
        self.assertEqual(c.task(task["task_id"])["status"], "DONE")
        with self.assertRaisesRegex(Rejected, "unknown_task"):
            c.task("other")
        for _ in range(33):
            c.state()
        self.assertEqual(self.dispatch(raw)["error"], "id_expired")
        self.assertEqual(c.task(task["task_id"])["status"], "DONE")

    def pose(self, q):
        self.lib.set_pose((ctypes.c_float * 6)(*q))

    def test_flash_home_survives_reboot_and_rejects_bad_or_failed_saves(self):
        c = self.client
        initial = c.get_joint_config()
        self.assertEqual(initial["home_valid"], [False] * 6)
        self.assertEqual(initial["j6_limits_deg"], initial["limits_deg"][5])
        self.assertEqual(initial["j6_limits_deg"], [-180, 180])
        self.assertAlmostEqual(initial["target_limits_deg"][5][1], 172.113, places=3)
        with self.assertRaisesRegex(Rejected, "joint_limit"):
            c.set_home([0] * 5 + [173])
        goal = desk_run.load_home()
        first = c.set_home(goal)
        self.assertEqual(first["home_valid"], [True] * 6)
        np.testing.assert_allclose(first["home_deg"], goal, atol=.0006)
        self.assertEqual(c.set_home(goal), first)
        self.lib.fixture_fail_save(1)
        with self.assertRaisesRegex(Rejected, "configuration"):
            c.set_home([-80] + goal[1:])
        with self.assertRaisesRegex(Rejected, "configuration"):
            c.set_joint_limit(1, -75, 150)
        self.assertEqual(c.get_joint_config(), first)
        self.lib.fixture_fail_save(0)
        self.lib.fixture_reboot()
        self.assertEqual(c.get_joint_config(), first)
        changed = c.set_joint_limit(1, -75, 150)
        self.assertEqual(changed["home_valid"], [False] + [True] * 5)
        self.assertFalse(c.clear_joint_limit(1)["home_valid"][0])
        self.assertEqual(self.lib.count_submissions(), 0)

    def test_narrowed_limits_and_asymmetric_home_recovery(self):
        from tools.gui_home_plan import plan
        c = self.client
        old = [-89.675, 67.932, 112.399, 4.758, 63.042, -104.31]
        c.set_home(old)
        c.set_joint_limit(3, -90, 90)
        c.set_joint_limit(4, 0, 90)
        cfg = c.set_joint_limit(6, -100, 180)
        self.assertEqual(cfg["home_valid"], [True, True, False, True, True, False])
        goal = [-89.675, 67.932, 80, 15, 63.042, -86]
        start = goal[:2] + [100] + goal[3:]
        self.pose(start)
        with self.assertRaisesRegex(Rejected, "joint_limit"):
            c.plan_movej(goal, 8)
        self.assertEqual(cfg["target_limits_deg"][3], [0, 90])
        for j4 in (0, 4.758, 90):
            self.assertEqual(c.set_home(goal[:3] + [j4] + goal[4:])["home_deg"][3], j4)
        for j4 in (-.001, 90.001):
            with self.assertRaisesRegex(Rejected, "joint_limit"):
                c.set_home(goal[:3] + [j4] + goal[4:])
        cfg = c.set_home(goal)
        self.assertEqual(cfg["home_valid"], [True] * 6)
        for q in (start, goal[:3] + [4.758] + goal[4:], old):
            self.pose(q)
            request = dict(start=q, home=cfg["home_deg"], held=False,
                           station=c.profile["station"], ms=8000, limits=cfg["limits_deg"])
            self.assertEqual(len(plan(request)["legs"]), 1)
            self.assertFalse(c.plan_movej(goal, 8)["preview_only"])
        self.pose(start)
        with self.assertRaisesRegex(Rejected, "joint_limit"):
            c.plan_movej([-88] + goal[1:], 8)
        with self.assertRaisesRegex(RuntimeError, "带电保持"):
            plan(dict(request, start=start, held=True))
        self.pose(goal[:2] + [121.1] + goal[3:])
        self.assertFalse(c.plan_movej(goal, 8)["preview_only"])
        self.pose(goal[:5] + [172.36])
        self.assertFalse(c.plan_movej(goal, 12)["preview_only"])
        self.assertEqual(self.lib.count_submissions(), 0)
        self.pose(old)
        direct = c.plan_movej(cfg["home_deg"], 8)
        c.request("ENABLE")
        self.assertEqual(c.execute(direct["plan_id"])["status"], "ACCEPTED")
        self.assertEqual(self.lib.count_submissions(), 1)
        self.lib.progress()
        self.lib.progress()
        np.testing.assert_allclose(c.state()["q_deg"], goal, atol=.0006)
        self.pose(start)
        with self.assertRaisesRegex(Rejected, "joint_limit"):
            c.plan_movej(goal, 8)

    def test_gui_planner_uses_flash_target_and_checks_whole_route(self):
        from tools.gui_home_plan import plan
        c = self.client
        cfg = c.set_home([-88] + desk_run.load_home()[1:])
        request = dict(start=[72.66, 54.18, -52.58, 127.94, 7.98, -90.0],
                       home=cfg["home_deg"], held=True, station=c.profile["station"],
                       ms=8000, limits=cfg["limits_deg"])
        legs = plan(request)["legs"]
        self.assertGreater(len(legs), 1)
        self.assertEqual(list(legs[-1]["q_deg"]), cfg["home_deg"])
        with self.assertRaisesRegex(RuntimeError, "工位"):
            plan(dict(request, station="other"))
        with self.assertRaisesRegex(RuntimeError, "J6"):
            plan(dict(request, start=request["start"][:5]+[-179.6],
                      limits=cfg["limits_deg"][:5] + [[-100., 180.]]))
        self.assertEqual(self.lib.count_submissions(), 0)

    def test_j6_flash_limits_replace_temporary_range_and_survive_reboot(self):
        from tools.gui_home_plan import plan
        c = self.client
        cfg = c.set_joint_limit(6, -100, 180)
        self.assertEqual(cfg["j6_limits_deg"], [-100, 180])
        self.assertEqual(cfg["limits_deg"][5], cfg["j6_limits_deg"])
        self.assertEqual(cfg["target_limits_deg"][5], [-100, 180])
        goal = [-89.675, 67.932, 80, 15, 63.042, 150]
        start = goal[:5] + [172.365]
        cfg = c.set_home(goal)
        self.lib.fixture_reboot()
        self.assertEqual(c.get_joint_config(), cfg)
        self.pose(start)
        legs = plan(dict(start=start, home=goal, held=False, ms=8000,
                         limits=cfg["limits_deg"], station=c.profile["station"]))["legs"]
        self.assertEqual(list(legs[-1]["q_deg"]), goal)
        self.assertFalse(c.plan_movej(goal, 8)["preview_only"])
        for angle in [-104.31, -100.001]:
            with self.assertRaisesRegex(Rejected, "joint_limit") as error:
                c.plan_movej(goal[:5] + [angle], 18)
            self.assertEqual(error.exception.detail["axis"], 6)
        cfg = c.set_joint_limit(6, 100, 140)
        self.assertFalse(cfg["home_valid"][5])
        with self.assertRaisesRegex(Rejected, "joint_limit"):
            c.plan_movej(goal, 8)
        self.assertEqual(c.clear_joint_limit(6)["j6_limits_deg"], [-180, 180])
        self.assertEqual(self.lib.count_submissions(), 0)

    def test_level_movep_on_inclusive_flash_edge(self):
        from tools.gui_home_plan import plan
        c = self.client
        home = [-89.675, 67.932, 90, 15, 63.042, 100]
        c.set_joint_limit(3, -110, 110)
        c.set_joint_limit(4, 0, 90)
        c.set_joint_limit(6, -100, 180)
        cfg = c.set_home(home)
        self.pose(home)
        self.lib.fixture_hold()
        for x, y, z, yaw in [
            (0, -140, 65, 15), (-30, -140, 55, 5), (0, -130, 50, 15),
            (35, -145, 50, 25), (50, -155, 55, 35), (0, -155, 65, 15),
            (0, -160, 55, 15), (25, -145, 50, 10),
        ]:
            pose = [x,y,z,180,0,yaw]
            reach = c.reachability(pose[:3], pose[3:])
            self.assertTrue(reach["reachable"], reach)
            target = c.plan_movep(pose[:3], pose[3:], 9)
            self.assertEqual(target["end_deg"][3], 0)
            self.assertLess(math.dist(target["end_tcp"][:3], pose[:3]), .02)
            q = target["end_deg"]
            self.assertFalse(c.plan_movej(q, 9)["preview_only"])
            self.pose(q)
            self.assertEqual(len(plan(dict(start=home, home=q, held=True, ms=9000,
                                           limits=cfg["limits_deg"], target_limits_deg=cfg["target_limits_deg"],
                                           station=c.profile["station"]))["legs"]), 1)
        for j4 in (-.001, 90.001):
            with self.assertRaisesRegex(Rejected, "joint_limit"):
                c.plan_movej(home[:3] + [j4] + home[4:], 9)
        self.assertEqual(self.lib.count_submissions(), 0)

    def test_j6_edge_home_uses_one_sided_approach(self):
        from tools.gui_home_plan import plan
        from desk_low_table import prepare_route, leg_duration
        c = self.client
        goal = [-89.675, 67.932, 90, 15, 63.042, 100]
        c.set_joint_limit(6, -180, 100)
        cfg = c.set_home(goal)
        last = [-97, 57, 90, 15, 63, 92]
        via = goal[:5] + [88.]
        route = prepare_route([("last", last)], 1000, limits=cfg)
        self.assertEqual(route[-2][1], via)
        self.assertEqual(leg_duration(route, len(route) - 1, 1000), 3500)
        self.assertEqual(leg_duration(route, len(route) - 1, 8000), 8000)
        for held, start in ((True, last), (False, [-90.54, 66.53, 90.89, 15.20, 75.45, 100.08])):
            req = dict(start=start, home=goal, held=held, ms=8000,
                       station=c.profile["station"], limits=cfg["limits_deg"],
                       target_limits_deg=cfg["target_limits_deg"])
            legs = plan(req)["legs"]
            self.assertEqual([list(x["q_deg"]) for x in legs], [via, goal])
        self.assertIsNone(desk_home.wrist_approach(via, goal, cfg))
        self.assertIsNone(desk_home.wrist_approach(last, goal[:5]+[97], cfg))
        self.assertIsNone(desk_home.wrist_approach(last[:5]+[102], goal, cfg))
        self.assertEqual(self.lib.count_submissions(), 0)

    def test_flash_home_from_recorded_j3_overshoot(self):
        from tools.gui_home_plan import plan

        c = self.client
        goal = [-89.675, 67.932, 90, 15, 63.042, 100]
        c.set_joint_limit(3, -110, 110)
        # Current bench configuration. J6 home is exactly its Flash upper bound.
        c.set_joint_limit(4, -140, 140)
        c.set_joint_limit(6, -180, 100)
        cfg = c.set_home(goal)
        for start in (
            [-93.937, 17.845, 119.935, 18.252, 57.040, 59.611],
            [-93.883, 13.292, 121.146, 9.142, 62.419, 59.533],
            [-93.901, 13.269, 121.149, 18.395, 44.740, 86.811],
        ):
            self.pose(start)
            req = dict(start=start, home=goal, held=False, ms=8000,
                       station=c.profile["station"], limits=cfg["limits_deg"],
                       target_limits_deg=cfg["target_limits_deg"])
            path = plan(req)["legs"]
            self.assertEqual(len(path), 1)
            self.assertEqual(list(path[0]["q_deg"]), goal)
            with self.assertRaisesRegex(Rejected, "joint_limit"):
                c.plan_movej(goal[:2] + [91] + goal[3:], 8)
            with self.assertRaisesRegex(RuntimeError, "带电保持"):
                plan(dict(req, held=True))
            direct = c.plan_movej(goal, path[0]["ms"] / 1000)
            self.assertAlmostEqual(direct["start_deg"][2], start[2], places=3)
            self.assertEqual(direct["end_deg"], goal)
        self.assertEqual(self.lib.count_submissions(), 0)
        with patch("desk_home.time.sleep"):
            route = desk_home.preview(c)
        self.assertEqual(list(route.legs[-1].goal), goal)
        direct = c.plan_movej(goal, 8)
        c.request("ENABLE")
        c.execute(direct["plan_id"])
        self.assertEqual(self.lib.count_submissions(), 1)
        self.lib.progress()
        self.lib.progress()
        self.assertEqual(c.state()["q_deg"], goal)

    def test_inward_move_only_from_stationary_outside_start(self):
        c = self.client
        goal = desk_run.load_home()
        start = [-67.29, -15.61, 120.33, 15.36, 49.43, -85.04]
        self.pose(start)
        plan = c.plan_movej(goal, 8)
        self.assertAlmostEqual(plan["start_deg"][2], 120.33, places=3)
        with self.assertRaisesRegex(ValueError, "arguments"):
            c.plan_movej(start, 8)
        for bad in [goal[:2]+[119]+goal[3:], goal[:2]+[120]+goal[3:]]:
            with self.assertRaisesRegex(Rejected, "joint_limit"):
                c.plan_movej(bad, 8)
        for axis, value in [(2, 121.1), (5, -181)]:
            q = start.copy()
            q[axis] = value
            self.pose(q)
            with self.assertRaisesRegex(Rejected, "joint_limit"):
                c.plan_movej(goal, 8)
        self.pose([-14.17, -32.93, 100.93, -38.28, 32.62, -82.35])
        with self.assertRaisesRegex(Rejected, "collision"):
            c.plan_movej(goal, 8)
        self.assertEqual(self.lib.count_submissions(), 0)

    @patch("desk_run.time.sleep")
    def test_home_from_passive_sag_then_hold_without_reissuing(self, _):
        c = self.client
        self.pose([-67.29, -15.61, 120.33, 15.36, 49.43, -85.04])
        route = desk_home.preview(c)
        self.assertEqual(len(route.legs), 1)
        self.assertFalse(route.held)
        self.assertGreater(route.legs[0].clearance, 5)
        self.assertEqual(self.lib.count_submissions(), 0)
        self.assertTrue(desk_home.home(c, route=route)["hold"])
        held = desk_home.preview(c)
        self.assertTrue(held.holding_goal)
        self.assertFalse(held.legs)
        self.assertEqual(desk_home.home(c, route=held)["legs"], 0)
        self.assertEqual(self.lib.count_submissions(), 1)
        ops = [json.loads(raw)["op"] for raw in self.port.sent]
        self.assertNotIn("DISABLE", ops)
        self.assertNotIn("CLEAR_FAULT", ops)

    @patch("desk_run.time.sleep")
    def test_home_rechecks_preview_before_moving(self, _):
        self.pose([-67.29, -15.61, 120.33, 15.36, 49.43, -85.04])
        route = desk_home.preview(self.client)
        self.lib.offset_start()
        with self.assertRaisesRegex(RuntimeError, "起点"):
            desk_home.home(self.client, route=route)
        self.assertEqual(self.lib.count_submissions(), 0)
        self.assertTrue(all(json.loads(raw)["op"] in ("HELLO", "STATE", "GET_JOINT_CONFIG")
                            for raw in self.port.sent))

    def test_no_route_from_collision_or_outside_recovery(self):
        p = desk_home.Planner()
        start = [-67.29, -15.61, 120.33, 15.36, 49.43, -85.04]
        for axis, value in [(2, 121.1), (5, -181)]:
            q = start.copy()
            q[axis] = value
            with self.assertRaises(RuntimeError):
                p.plan(q)
        with self.assertRaises(RuntimeError):
            p.plan(start, held=True)
        with self.assertRaisesRegex(RuntimeError, "当前姿态与工位"):
            p.plan([-14.17, -32.93, 100.93, -38.28, 32.62, -82.35])

    def test_low_return_from_rest_and_hold(self):
        from desk_low_table import LOW_TABLE_TARGETS
        p = desk_home.Planner()
        for label, q in LOW_TABLE_TARGETS:
            with self.subTest(label=label):
                self.assertEqual(len(p.plan(q, held=True).legs), 1)
                # 任何静止姿态都应能复位：起点带跟踪包络会触边时按精确
                # 几何放行；目标复位点仍须满足完整包络。
                self.assertEqual(len(p.plan(q, held=False).legs), 1)

    @patch("desk_run.time.sleep")
    def test_home_detour_and_held_gui_snapshot(self, _):
        import motion_desk
        c = self.client
        start = [72.66, 54.18, -52.58, 127.94, 7.98, -90.0]
        self.pose(start)
        # This held pose is valid for a retarget, but the larger startup
        # uncertainty envelope cannot clear the cell at this same endpoint.
        with self.assertRaisesRegex(Rejected, "collision"):
            c.plan_movej(start, 4)
        self.lib.fixture_hold()
        with (patch("desk_run.connect", return_value=c),
              patch("desk_run.native_port", return_value="loopback"),
              patch.object(c, "close")):
            snap = motion_desk.read_only()
            route, path = motion_desk.read_home_preview()
        self.assertEqual(snap["source"], "control-v1-hold")
        self.assertIsNone(motion_desk.origin_for(snap))
        self.assertEqual(len(route.legs), 2)
        self.assertGreater(len(path), 1000)
        self.assertEqual(self.lib.count_submissions(), 0)
        self.assertEqual(desk_home.home(c, route=route)["legs"], 2)
        self.assertEqual(self.lib.count_submissions(), 2)
        self.assertTrue(c.state()["enabled"])
        self.assertNotIn("DISABLE", [json.loads(x)["op"] for x in self.port.sent])

    def test_arrival_limit_only_for_declared_j4_default(self):
        c = self.client
        c.hello()
        row = dict(q_deg=[0, 0, 0, 2.05, 0, 0], target_deg=[0] * 6)
        with patch("desk_run.ask", return_value=row):
            self.assertEqual(desk_run.hold_report(c)[2], 3)
            with self.assertRaisesRegex(RuntimeError, "J4"):
                desk_run.hold_report(c, tolerance_deg=1.7, timeout_s=0)
            row["q_deg"][1] = 1.9
            with self.assertRaisesRegex(RuntimeError, "J2"):
                desk_run.hold_report(c, timeout_s=0)
            row["q_deg"][1] = 0
            c.profile.pop("j4_arrive_deg")
            with self.assertRaisesRegex(RuntimeError, "J4"):
                desk_run.hold_report(c, timeout_s=0)

    def test_motion_and_handoff(self):
        c = self.client
        with patch("desk_run.time.sleep"):
            first = desk_run.execute(c, desk_run.load_home(), 3024)
            self.assertTrue(first["hold"])
            goal = desk_run.load_home()
            goal[0] += 1
            self.assertTrue(desk_run.next_target(c, goal, 4000)["hold"])
            self.assertEqual(self.lib.count_submissions(), 2)
            self.assertNotIn("DISABLE", [json.loads(x)["op"] for x in self.port.sent])
            self.assertEqual(desk_run.release(c)["observed_disabled_mask"], 63)

    def test_route_uses_flash_home_and_rejects_limits_before_motion(self):
        import desk_low_table as low
        c = self.client
        goal = desk_run.load_home()
        goal[0] += 1
        c.set_home(goal)
        limits = desk_run.live_limits(c)
        route = low.prepare_route([("point", desk_run.load_home())], 1500, limits=limits)
        np.testing.assert_allclose(route[-1][1], goal, atol=.001, rtol=0)
        c.set_joint_limit(1, goal[0] - .5, goal[0] + .5)
        with self.assertRaisesRegex(RuntimeError, "J1"):
            low.prepare_route([("point", desk_run.load_home())], 1500, limits=desk_run.live_limits(c))
        self.assertEqual(self.lib.count_submissions(), 0)

    def test_low_table_route(self):
        import desk_low_table as low

        home = desk_run.load_home()
        route = low.expand_route(low.LOW_TABLE_TARGETS, home)
        c = self.client
        with patch("desk_run.time.sleep") as delay:
            desk_run.execute(c, home, 1000)
            low.ensure_powered_home(c, 1000)
            result = low.run_targets(c, route, 1000, 300)
        self.assertEqual(self.lib.count_submissions(), 5)
        self.assertEqual(
            result["accepted"], ["low-11254", "low-9694", "low-2310", "home"]
        )
        self.assertEqual(len(low.expand_route(low.LOW_TABLE_TARGETS, home, 30)), 10)
        self.assertEqual(sum(x.args == (0.3,) for x in delay.call_args_list), 4)
        self.assertTrue(result["held_at_home"])
        self.assertNotIn("DISABLE", [json.loads(x)["op"] for x in self.port.sent])

    def test_low_table_rejected_target_stops_route(self):
        import desk_low_table as low

        home = desk_run.load_home()
        route = low.expand_route(low.LOW_TABLE_TARGETS, home)
        c = self.client
        with patch("desk_run.time.sleep"):
            desk_run.execute(c, home, 1000)
            with patch(
                "desk_run.next_target", side_effect=RuntimeError("主控拒绝下一目标")
            ) as send:
                with self.assertRaisesRegex(RuntimeError, "主控拒绝"):
                    low.run_targets(c, route, 1000, 0)
                send.assert_called_once_with(c, route[0][1], 1000)
        self.assertEqual(self.lib.count_submissions(), 1)
        self.assertTrue(c.state()["enabled"])

    def test_low_table_checks_independent_drive_ramps(self):
        import desk_low_table as low

        home = desk_run.load_home()
        target = low.LOW_TABLE_TARGETS[0][1]
        check = desk_run.DeskCheck()
        with (
            patch.object(check, "path"),
            patch.object(
                check.zones, "check", return_value={"ok": False, "reason": "keepout"}
            ) as sweep,
        ):
            with self.assertRaisesRegex(RuntimeError, "keepout"):
                low.check_profile(check, home, target, 1000)
            poses = sweep.call_args.args[1]
            self.assertGreater(len(poses), 500)
            for start, end, expected in zip(poses[0], poses[-1], zip(home, target)):
                self.assertAlmostEqual(start, expected[0])
                self.assertAlmostEqual(end, expected[1])
        self.assertGreater(low.check_profile(check, home, home, 1000), 0)

    def test_lost_execute_reply(self):
        self.port.lost = "EXECUTE"
        c = self.client
        plan = c.plan_movej(desk_run.load_home(), 8)
        c.request("ENABLE")
        with self.assertRaises(TimeoutError):
            c.execute(plan["plan_id"])
        self.assertEqual(self.lib.count_submissions(), 1)
        self.assertEqual(
            c.request("TASK", {"execute_id": c.request_id})["status"], "RUNNING"
        )
        c.request("STOP")
        self.assertEqual(c.task(plan["plan_id"])["status"], "CANCELLED")

    def test_gui_stop_is_sent_by_motion_thread(self):
        c = self.client
        c.cancel = Event()
        with patch.object(c, "task", wraps=c.task) as task:
            with patch(
                "protocol_v1_client.time.sleep", side_effect=lambda _: c.cancel.set()
            ):
                with self.assertRaises(desk_run.MotionCancelled):
                    desk_run.execute(c, desk_run.load_home(), 3000)
        task.assert_called_once()
        self.assertEqual(
            [json.loads(raw)["op"] for raw in self.port.sent][-2:], ["STOP", "STATE"]
        )

    def test_usb_disconnect_invalidates_plan(self):
        c = self.client
        plan = c.plan_movej(desk_run.load_home(), 8)
        c.request("ENABLE")
        self.lib.control_disconnect()
        with self.assertRaisesRegex(Rejected, "session"):
            c.execute(plan["plan_id"])
        self.assertEqual(self.lib.count_submissions(), 0)

    def test_native_gui_preview(self):
        from motion_desk import validate

        with patch("joint_monitor.time.sleep"):
            snap = joint_monitor.capture_native(self.client)
        result, _ = validate(snap, 2, [], 10, 1, 0)
        self.assertTrue(result["with_gravity_model"]["completed"])
        self.assertTrue(result["with_gravity_model"]["cable_limited"])

    def test_wrong_start_lease_and_session(self):
        c = self.client
        plan = c.plan_movej(desk_run.load_home(), 8)
        c.request("ENABLE")
        self.lib.offset_start()
        with self.assertRaisesRegex(Rejected, "start_changed"):
            c.execute(plan["plan_id"])
        plan = c.plan_movej(desk_run.load_home(), 8)
        c.request("ENABLE")
        type(self).now += 2100
        with self.assertRaisesRegex(Rejected, "plan_expired"):
            c.execute(plan["plan_id"])
        type(self).now += 31000
        with self.assertRaisesRegex(Rejected, "session"):
            c.state()
        self.assertEqual(self.lib.count_submissions(), 0)

    def test_rejected_payloads(self):
        c = self.client
        q = desk_run.load_home()
        plan = c.plan_movej(q, 8)
        c.request("ENABLE")
        request = dict(
            v=1,
            id=c.request_id + 1,
            op="EXECUTE",
            session=c.session,
            args=dict(plan_id=plan["plan_id"]),
        )
        raw = dumps(request)
        for bad in (
            raw + b"{}",
            raw.replace(b'"id"', b'"id":77,"id"'),
            raw.replace(b'"args"', b'"extra":0,"args"'),
            raw.replace(b'"args"', b'"args":{"args":{}},"args"'),
            raw.replace(b'"v":1', b'"v":01'),
            raw[:-1],
            raw.replace(b'"v":1', b'"v":true'),
        ):
            result = self.dispatch(bad)
            self.assertTrue(result is None or not result["ok"])
        self.assertEqual(self.lib.count_submissions(), 0)
        with self.assertRaisesRegex(Rejected, "duration"):
            c.plan_movej(q, 0.1)
        q[5] = 178
        with self.assertRaisesRegex(Rejected, "joint_limit"):
            c.plan_movej(q, 8)
