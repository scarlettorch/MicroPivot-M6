"""Compile the read-only H723 shell parser with in-memory register replies."""

import json
from pathlib import Path
import subprocess
import tempfile
import unittest

from m6 import ROOT
from approach import STATION
from tests.test_commission_v12 import HARNESS


class TripCheckTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        directory = tempfile.TemporaryDirectory()
        cls.addClassCleanup(directory.cleanup)
        path = Path(directory.name)
        for name in ("app.h", "zephyr/kernel.h", "zephyr/shell/shell.h"):
            (path / name).parent.mkdir(parents=True, exist_ok=True)
            (path / name).touch()
        cls.program = path / "trip-check"
        cls.capture = json.loads(
            (ROOT / "docs/arm-preview-40-20261223.json").read_text()
        )
        row = cls.capture["scans"][-1]
        deg = ",".join(map(str, row["state"]["q_deg"]))
        pm = ",".join(str(a["pm_rad"]) for a in row["axes"])
        # Reuse only the existing Zephyr shell and time stubs.
        source = HARNESS.split("int read_axis(")[0].replace(", t[6];", ";")
        source += f"static const float q[6]={{{deg}}}, pm[6]={{{pm}}};\n"
        source += r"""
int read_axis(struct reading *a, bool full, int *failed) {
    (void)failed;
    unsigned i=a-axes;
    assert(full && i<6);
    reads++;
    if(CASE("loss") && reads==12) return -EIO;
    a->axis=m6_dm_reference[i];
    a->q=q[i]*RAD_PER_DEG;
    a->pm=a->sample.motor.position=pm[i];
    a->axis.mode=DM_MIT;
    a->axis.mapping=(struct dm_limits){12.5f,i<3?10:30,i<3?28:10};
    a->ratio=i<3?40:10;
    a->ready=true;
    a->axis.timeout_ticks=2000;
    if(CASE("timeout") && reads==11) a->axis.timeout_ticks=0;
    if(CASE("motion") && reads==12) a->q+=.01f;
    if(CASE("power") && reads==6) a->sample.motor.state=1;
    if(CASE("late") && reads==12) a->sample.motor.state=1;
    return 0;
}
int main(int argc, char **argv) {
    assert(argc==3);
    problem=argv[1];
    if(CASE("unlock")) lease_until=100;
    if(CASE("tool")) tool.tcp[2]=50;
    if(CASE("bus")) bus_error=1;
    struct shell sh={0};
    sh.ctx=calloc(1,sizeof(*sh.ctx));
    char *args[]={"m6",argv[2]};
    cmd_m6(&sh,2,args);
    printf("\n%u %u\n",reads,writes);
    free(sh.ctx);
}
"""
        (path / "test.c").write_text(source)
        subprocess.run(
            [
                "cc",
                "-std=c11",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-DM6_TRIP_CHECK",
                "-I" + str(path),
                "-Ifirmware/src",
                "-Icore",
                "-Imotor",
                "-I../../VectorSpin/src",
                "-I../../digital_twin/c_kinematics/include",
                str(path / "test.c"),
                "-Lbuild",
                "-lm6",
                "-Lbuild/motor",
                "-lm6_motor",
                "-lm",
                "-Wl,-rpath," + str(ROOT / "build"),
                "-o",
                cls.program,
            ],
            cwd=ROOT,
            check=True,
        )

    def query(self, scenario, cmd="trip-check"):
        raw, counts = subprocess.check_output(
            [self.program, scenario, cmd], text=True, timeout=3
        ).splitlines()
        self.assertLess(len(raw), 960)
        reads, writes = map(int, counts.split())
        self.assertEqual(writes, 0)
        return json.loads(raw), reads

    def test_board_replay(self):
        info, count = self.query("ok", "info")
        self.assertTrue(info["trip_check"] and info["estop"])
        self.assertFalse(info["actuation"])
        self.assertEqual(count, 0)
        result, count = self.query("ok")
        self.assertEqual(count, 12)
        # The replay pose is historical.  The firmware must report the
        # currently commissioned station revision rather than the revision
        # embedded in that old capture.
        self.assertEqual(result["zone_revision"], STATION)
        self.assertTrue(result["ok"])
        self.assertFalse(result["motion_permitted"] or result["actuation"])
        self.assertFalse(result["lift_height_ok"])
        self.assertEqual((result["samples"], result["period_ms"]), (4801, 5))
        self.assertAlmostEqual(result["turned_deg"][5], -99.48058, places=3)
        self.assertAlmostEqual(result["min_mixed_dz_mm"], -0.02148, places=4)
        self.assertAlmostEqual(result["estimated_free_arm_nm"][1], 2.72, delta=0.01)

    def test_read_failures(self):
        for problem in (
            "unlock",
            "bus",
            "tool",
            "timeout",
            "motion",
            "power",
            "late",
            "loss",
        ):
            with self.subTest(problem=problem):
                result, count = self.query(problem)
                self.assertFalse(result["ok"])
                self.assertNotIn("turned_deg", result)
                if problem in ("unlock", "bus", "tool"):
                    self.assertEqual(count, 0)

    def test_no_output_or_arbitrary_goal(self):
        for cmd in (
            "trip-check 10",
            "enable",
            "wrist-prepare hold",
            "set-timeout-100ms",
        ):
            with self.subTest(cmd=cmd):
                result, count = self.query("ok", cmd)
                self.assertFalse(result["ok"])
                self.assertEqual(count, 0)
