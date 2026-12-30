"""Run the maintenance USB handler with in-memory drives and no CAN transport."""

import json
from pathlib import Path
import subprocess
import tempfile
import unittest

from m6 import ROOT


HARNESS = r"""
#include <assert.h>
#include "arm_can.h"
#define BUILD_ASSERT(cond) _Static_assert(cond, "config")
#define SHELL_CMD_ARG_REGISTER(...)
#define CONFIG_SHELL_CMD_BUFF_SIZE 256
struct shell { struct {int cmd_buff_len;} *ctx; };
#define shell_print(shell, ...) ((void)(shell),printf(__VA_ARGS__))
#define mcu_base_app_comm_ready() true
static int64_t k_uptime_get(void) { return 10; }
struct reading axes[6];
kin_model_t model;
int bus_error;
static int reads;
static const char *scenario;
#include "readonly.c"

int read_axis(struct reading *a, bool full, int *failed) {
    (void)failed;
    assert(full);
    int i = reads++ % 6;
    assert(a == &axes[i]);
    static const float deg[] = {0.83f,-46.87f,75.85f,2.66f,58.85f,-55.62f};
    a->ready = true;
    a->q = deg[i] * RAD_PER_DEG;
    a->axis = m6_dm_reference[i];
    a->axis.mode = DM_MIT;
    a->axis.timeout_ticks = strcmp(scenario,"zero") ? 2000 : 0;
    a->axis.mapping = (struct dm_limits){12.5f,i<3?10:30,i<3?28:10};
    a->ratio = i<3?40:10;
    a->pm = a->axis.sign * a->q + 0.002f;
    if (reads == 11) {
        if (!strcmp(scenario,"reset")) a->axis.timeout_ticks=0;
        if (!strcmp(scenario,"pm")) a->pm+=0.05f;
        if (!strcmp(scenario,"q")) a->q-=0.01f;
        if (!strcmp(scenario,"loss")) return -ETIMEDOUT;
        if (!strcmp(scenario,"mapping")) a->axis.mapping.position=15;
        if (!strcmp(scenario,"bus")) bus_error=-EIO;
        if (!strcmp(scenario,"on")) a->sample.motor.state=1;
        if (!strcmp(scenario,"hot")) a->sample.motor.motor_temperature=55;
        if (!strcmp(scenario,"mode")) a->axis.mode=DM_POSITION;
        if (!strcmp(scenario,"sign")) a->axis.sign=1;
    }
    a->sample.motor.position = a->pm;
    if (!strcmp(scenario,"inconsistent")) a->sample.motor.position += 0.1f;
    return 0;
}

int write_timeout(int i) {
    (void)i;
    assert(0 && "unexpected write");
    return -EIO;
}

int main(int argc, char **argv) {
    assert(argc==3);
    scenario=argv[1];
    struct shell sh;
    sh.ctx=calloc(1,sizeof(*sh.ctx));
    char *args[]={"m6",argv[2]};
    int rc=cmd_m6(&sh,2,args);
    assert(locked());
    if (!strcmp(argv[2],"lift-audit")) {
        if (!rc) assert(reads==12);
    } else assert(reads==0);
    free(sh.ctx);
}
"""


class MaintenanceLift(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        path = Path(tmp.name)
        for name in ("app.h", "zephyr/kernel.h", "zephyr/shell/shell.h"):
            (path / name).parent.mkdir(parents=True, exist_ok=True)
            (path / name).touch()
        cls.program = path / "maintenance"
        source = path / "test.c"
        source.write_text("#include <stdlib.h>\n" + HARNESS)
        subprocess.run(
            [
                "cc",
                "-std=c11",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-DM6_TIMEOUT_SETUP",
                "-I" + str(path),
                "-Ifirmware/src",
                "-Icore",
                "-Imotor",
                "-I../../VectorSpin/src",
                "-I../../digital_twin/c_kinematics/include",
                str(source),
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

    def query(self, scenario, command="lift-audit"):
        return json.loads(
            subprocess.check_output([self.program, scenario, command], timeout=4)
        )

    def test_read_only_audit(self):
        info = self.query("ok", "info")
        self.assertTrue(info["lift_audit"])
        self.assertFalse(info["actuation"])
        for scenario, ticks in (("ok", 2000), ("zero", 0)):
            result = self.query(scenario)
            self.assertEqual(result["source"], "timeout_setup")
            self.assertTrue(result["ok"])
            self.assertFalse(result["actuation"])
            self.assertEqual(result["timeout_ticks"], [ticks] * 6)
            self.assertEqual(result["samples"], 601)
            self.assertAlmostEqual(result["estimated_free_arm_nm"][1], 2.25, delta=0.01)
            self.assertAlmostEqual(result["estimated_free_arm_nm"][2], -1.04, delta=0.01)
            self.assertEqual(result["pm_delta_deg"][4], -result["delta_deg"][4])

    def test_abort_on_fault(self):
        for scenario in (
            "pm",
            "q",
            "loss",
            "reset",
            "on",
            "hot",
            "mapping",
            "mode",
            "sign",
            "bus",
            "inconsistent",
        ):
            with self.subTest(scenario=scenario):
                r = self.query(scenario)
                self.assertFalse(r["ok"])
                self.assertEqual(r["id"], 1 if scenario == "inconsistent" else 5)
                self.assertNotIn("delta_deg", r)

    def test_reject_other_verbs(self):
        for cmd in (
            "lift-audit 1",
            "lift-audit set-timeout-100ms",
            "reset-estop",
            "tool 50",
            "heartbeat",
            "movej",
            "enable",
            "set-timeout-100ms 1",
        ):
            with self.subTest(cmd=cmd):
                self.assertEqual(self.query("ok", cmd)["error"], "maintenance")
