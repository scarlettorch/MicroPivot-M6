"""Six-axis query timing with an in-memory CAN adapter and a wrapping cycle clock."""

import json
from pathlib import Path
import subprocess
import tempfile
import unittest


HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "arm_can.h"

struct shell { int unused; };
#define shell_print(sh, ...) ((void)(sh), printf(__VA_ARGS__))
#define MIN(a,b) ((a) < (b) ? (a) : (b))
#define MAX(a,b) ((a) > (b) ? (a) : (b))

static const char *scenario;
static bool test(const char *s) { return !strcmp(scenario, s); }
static unsigned full_reads, queries, waits;
static uint32_t us = UINT32_MAX - 1000;
static uint32_t k_cycle_get_32(void) { return us; }
#define k_cyc_to_us_ceil32(n) (n)
static void k_busy_wait(uint32_t wait) {
    assert(wait == 1400);
    ++waits;
    us += wait;
}
static bool locked(void) {
    return !test("unlock") && !(test("lock_lost") && queries >= 13);
}
int bus_error;
struct reading axes[6];

/* Only read functions are defined. PM has an arbitrary offset from XOUT. */
static int read_inhibited_timeout(int i, uint32_t *ticks) {
    assert(i == (int)(full_reads % 6));
    assert(queries == (full_reads < 6 ? 0 : 120*18));
    ++full_reads;
    us += 2000;
    struct reading *a = &axes[i];
    *ticks = test("zero") && i == 3 ? 0 : 2000;
    if (full_reads == 11) {
        if (test("reset")) *ticks = 0;
        if (test("end_failure")) return -ETIMEDOUT;
        if (test("pm_change")) a->pm += 0.01f;
        if (test("q_change")) a->q += 0.01f;
    }
    if (test("first_failure") && i == 2) return -EIO;
    a->ready = true;
    a->axis.id = i+1;
    a->axis.mode = DM_MIT;
    a->axis.timeout_ticks = *ticks;
    a->axis.mapping = (struct dm_limits){12.5f, i<3?10:30, i<3?28:10};
    if (!queries) {
        a->q = 0.1f * i;
        a->pm = (i==4 ? -a->q : a->q) + 0.007f;
    }
    a->sample.motor.position = a->pm;
    return 0;
}

static int query(struct reading *a, enum m6_dm_reg reg) {
    assert(full_reads == 6 && queries < 120*18);
    int n = queries % 18;
    assert(a == &axes[n < 12 ? n/2 : n-12]);
    assert(reg == (n < 12 && n%2 == 0 ? M6_DM_XOUT : M6_DM_STATUS));
    ++queries;
    us += 200;
    if (queries == 18 && test("budget")) us += 1400;
    if (queries == 54 && test("slow")) us += 2000;
    if (queries == 5 && test("loss")) return -ETIMEDOUT;
    if (queries == 6 && test("first_on")) a->sample.motor.state = 1;
    if (queries == 6 && test("q_drift")) a->q += 0.01f;
    if (queries == 6 && test("q_nan")) a->q = NAN;
    if (queries == 13) {
        if (test("slow_read")) us += 7400;
        if (test("bus")) bus_error = -EIO;
        if (test("second_on")) a->sample.motor.state = 1;
        if (test("speed")) a->sample.velocity_rad_s = 0.051f;
        if (test("hot")) a->sample.motor.motor_temperature = 55;
        if (test("mos")) a->sample.motor.mos_temperature = 55;
        if (test("pm_nan")) a->sample.motor.position = NAN;
        if (test("pm_drift")) a->sample.motor.position += 0.01f;
        if (test("torque")) a->sample.effort_nm = NAN;
        if (test("wait_loss")) return -ETIMEDOUT;
    }
    if (queries == 19) a->q += 0.10f * RAD_PER_DEG;
    return 0;
}
int request(struct reading *a, enum m6_dm_reg reg, uint32_t *value) {
    assert(value == NULL && reg == M6_DM_STATUS);
    return query(a, reg);
}
int read_axis(struct reading *a, bool full, int *failed) {
    assert(!full && a->ready && failed);
    int rc = query(a, M6_DM_XOUT);
    return rc ? rc : query(a, M6_DM_STATUS);
}

#include "bus_audit.h"

int main(int argc, char **argv) {
    assert(argc == 2);
    scenario = argv[1];
    if (test("initial_bus")) bus_error = -ENODEV;
    struct shell sh = {0};
    int rc = bench_six(&sh);
    assert((rc == 0) == test("ok"));
    fprintf(stderr, "%u %u %u", full_reads, queries, waits);
    return 0;
}
"""


class TestBusAudit(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        folder = tempfile.TemporaryDirectory()
        cls.addClassCleanup(folder.cleanup)
        cls.exe = Path(folder.name) / "audit"
        subprocess.run(
            [
                "cc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                "-DM6_COMMISSION", "-Ifirmware/src", "-Icore", "-Imotor",
                "-I../../VectorSpin/src", "-I../../digital_twin/c_kinematics/include",
                "-x", "c", "-", "-lm", "-o", cls.exe,
            ],
            cwd=Path(__file__).resolve().parents[1],
            input=HARNESS, text=True, check=True, timeout=10,
        )

    def run_audit(self, scenario, full, queries, waits=0):
        proc = subprocess.run(
            [self.exe, scenario], capture_output=True, text=True, check=True, timeout=2
        )
        result = json.loads(proc.stdout)
        self.assertEqual(proc.stderr, f"{full} {queries} {waits}")
        self.assertEqual(result["source"], "can_readonly")
        self.assertIs(result["actuation"], False)
        self.assertIs(result["ok"], scenario == "ok")
        return result

    def test_complete_and_clock_wrap(self):
        row = self.run_audit("ok", 12, 2160, 120)
        self.assertEqual(row["cycles"], 120)
        self.assertEqual(row["reads_per_cycle"], 18)
        self.assertEqual(row["budget_us"], 5000)
        self.assertTrue(row["status_only_proxy"])
        self.assertEqual(row["overruns"], 0)
        self.assertAlmostEqual(row["max_delta_deg"], 0.1)
        for field in ("min_us", "max_us", "mean_us"):
            self.assertEqual(row[field], 3600)

    def test_refuse_preflight(self):
        for case, full in [("unlock", 0), ("initial_bus", 0), ("zero", 4), ("first_failure", 3)]:
            with self.subTest(case=case):
                self.run_audit(case, full, 0)

    def test_fail_immediately(self):
        for count, cases in [
            (5, ["loss"]),
            (6, ["first_on", "q_drift", "q_nan"]),
            (13, ["lock_lost", "slow_read", "bus", "second_on", "speed", "hot",
                  "mos", "pm_nan", "pm_drift", "torque", "wait_loss"]),
        ]:
            for case in cases:
                with self.subTest(case=case):
                    row = self.run_audit(case, 6, count)
                    self.assertEqual(row["cycle"], 0)
                    self.assertEqual(row["id"], 1 if count == 13 else 3)

    def test_deadline_and_overrun(self):
        for case, extra in [("budget", 1400), ("slow", 2000)]:
            with self.subTest(case=case):
                row = self.run_audit(case, 12, 2160, 119)
                self.assertEqual(row["error"], "budget")
                self.assertEqual(row["overruns"], 1)
                self.assertEqual(row["max_us"], 3600 + extra)
                self.assertEqual(row["mean_us"], 3600 + extra // 120)

    def test_end_check(self):
        for case in ("reset", "end_failure", "pm_change", "q_change"):
            with self.subTest(case=case):
                row = self.run_audit(case, 11, 2160, 120)
                self.assertEqual(row["id"], 5)
