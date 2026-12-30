"""Run the actual commissioning USB parser against six in-memory drives."""

import json
from pathlib import Path
import subprocess
import tempfile
import unittest

from m6 import ROOT

HARNESS = r"""
#define _POSIX_C_SOURCE 200809L
#include <assert.h>
#include <stdlib.h>
#include "arm_can.h"
#define BUILD_ASSERT(cond) _Static_assert(cond, "config")
#define SHELL_CMD_ARG_REGISTER(...)
#define CONFIG_SHELL_CMD_BUFF_SIZE 256
#define ARRAY_SIZE(a) (sizeof(a)/sizeof(*(a)))
#define MAX(a,b) ((a)>(b)?(a):(b))
#define MIN(a,b) ((a)<(b)?(a):(b))
struct shell { struct {int cmd_buff_len;} *ctx; };
#define shell_print(shell, ...) ((void)(shell),printf(__VA_ARGS__))
#define mcu_base_app_comm_ready() true
static int64_t k_uptime_get(void) { return 10; }
static uint32_t k_cycle_get_32(void) { static uint32_t n;return ++n; }
#define k_cyc_to_us_ceil32(x) (x)
#define k_busy_wait(x) ((void)(x))
struct reading axes[6];
kin_model_t model;
int bus_error;
static unsigned reads, writes, t[6];
static const char *problem;
#define CASE(x) (!strcmp(problem,x))
#include "readonly.c"
int request(struct reading *a,enum m6_dm_reg reg,uint32_t *val) {
    (void)a;(void)reg;(void)val;abort();
}
int read_axis(struct reading *a, bool full, int *failed) {
    (void)failed;
    assert(full);
    unsigned i=a-axes;
    assert(i<6);
    reads++;
    a->axis=m6_dm_reference[i];
    a->q=0;
    a->pm=0;
    a->axis.mode=DM_MIT;
    a->axis.mapping=(struct dm_limits){12.5f,i<3?10:30,i<3?28:10};
    a->ratio=i<3?40:10;
    a->ready=true;
    if(CASE("motion") && reads==12) a->q=.01f;
    if(CASE("power") && i==5) a->sample.motor.state=1;
    if(CASE("late") && reads==18) t[i]=2000;
    if(CASE("loss") && i==2) return -EIO;
    if(CASE("reset") && writes==6 && i==0) t[i]=0;
    a->axis.timeout_ticks=t[i];
    return 0;
}
int write_timeout(int i) {
    assert(locked() && !t[i] && !axes[i].sample.motor.state);
    t[i]=2000;
    ++writes;
    if(CASE("ack") && i==1) return -EIO;
    return 0;
}
int main(int argc, char **argv) {
    assert(argc==3);
    problem=argv[1];
    if(CASE("other")) t[5]=1800;
    if(CASE("preset")) for(int j=0;j<6;j+=2)t[j]=2000;
    if(CASE("unlock")) lease_until=100;
    struct shell sh={0};
    sh.ctx=calloc(1,sizeof(*sh.ctx));
    char *args[]={"m6",argv[2]};
    cmd_m6(&sh,2,args);
    printf("\n%u %u\n",reads,writes);
    free(sh.ctx);
}
"""


class CommissionV12(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        path = Path(tmp.name)
        for name in ("app.h", "zephyr/kernel.h", "zephyr/shell/shell.h"):
            (path / name).parent.mkdir(parents=True, exist_ok=True)
            (path / name).touch()
        cls.program = path / "commission-v12"
        source = path / "test.c"
        source.write_text(HARNESS)
        subprocess.run(
            [
                "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-DM6_COMMISSION",
                "-I" + str(path), "-Ifirmware/src", "-Icore", "-Imotor",
                "-I../../VectorSpin/src", "-I../../digital_twin/c_kinematics/include",
                str(source), "-Lbuild", "-lm6", "-Lbuild/motor", "-lm6_motor", "-lm",
                "-Wl,-rpath," + str(ROOT / "build"), "-o", cls.program,
            ], cwd=ROOT, check=True,
        )

    def query(self, scenario, cmd="set-timeout-100ms"):
        raw, trace = subprocess.check_output(
            [self.program, scenario, cmd], text=True, timeout=3
        ).splitlines()
        return json.loads(raw), *map(int, trace.split())

    def test_capabilities(self):
        info, reads, writes = self.query("ok", "info")
        self.assertEqual((reads, writes), (0, 0))
        self.assertEqual(info["firmware"], "commission-v12")
        self.assertTrue(info["timeout_setup"] and info["bench_six"] and info["estop"])
        self.assertFalse(info["actuation"])

    def test_status_and_setup(self):
        r, reads, writes = self.query("ok", "timeout-status")
        self.assertEqual((reads, writes, r["before_zero_mask"]), (12, 0, 63))
        self.assertFalse(r["verified_100ms"])
        for case, count in (("ok", 6), ("preset", 3)):
            r, _, writes = self.query(case)
            self.assertTrue(r["ok"] and r["verified_100ms"])
            self.assertEqual((writes, r["timeout_ticks"]), (count, [2000] * 6))
            self.assertFalse(r["actuation"] or r["saved"])

    def test_guard(self):
        for scenario in ("unlock", "power", "other", "loss", "motion", "late"):
            with self.subTest(scenario=scenario):
                r, _, writes = self.query(scenario)
                self.assertFalse(r["ok"])
                self.assertEqual(writes, 0)
        for scenario, count in (("ack", 2), ("reset", 6)):
            r, _, writes = self.query(scenario)
            self.assertFalse(r["ok"])
            self.assertTrue(r["reread_required"])
            self.assertEqual(writes, count)

    def test_no_other_commands(self):
        for cmd in ("enable", "save", "start", "set-timeout-100ms 1", "movej 0 0 0 0 0 0"):
            r, reads, writes = self.query("ok", cmd)
            self.assertFalse(r["ok"])
            self.assertEqual((reads, writes), (0, 0))
