"""Exercise the 19-read commissioning cycle without a real CAN device."""

import json
import math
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
#define M6_TEST_TIMEOUT_TICKS 2000U
static const char *scenario;
static bool test(const char *s) { return !strcmp(scenario, s); }
static unsigned full, queries, waits;
static uint64_t cycles = UINT32_MAX - 1000000U;
static uint64_t k_cycle_get_64(void) { return cycles; }
static uint32_t k_cycle_get_32(void) { return (uint32_t)cycles; }
static uint64_t k_us_to_cyc_ceil64(uint32_t us) { return (uint64_t)us * 550; }
static uint32_t k_cyc_to_us_ceil32(uint64_t c) { return (c+549)/550; }
static void k_busy_wait(uint32_t us) {
    assert(queries && !(queries%19) && queries/19 == waits+1);
    assert(us == (waits == 1 ? 400 : 440));
    if (++waits == 1) {
        if (test("late")) us += 440;
        else if (test("missed")) us += 5000;
        else us += 40;
    }
    cycles += k_us_to_cyc_ceil64(us);
}
static bool locked(void) {
    return !test("unlock") && !(test("lost_lock") && queries >= 9);
}
int bus_error;
struct reading axes[6];
static int read_inhibited_timeout(int i, uint32_t *ticks) {
    assert(i == (int)(full%6));
    assert(queries == (full < 6 ? 0 : 120*19));
    ++full;
    struct reading *a = &axes[i];
    *ticks = (test("zero") && full==2) || (test("reset") && full==11) ? 0 : 2000;
    if (test("pre_on") && full==1) a->sample.motor.state=1;
    if (test("post_loss") && full==9) return -ETIMEDOUT;
    a->ready = true;
    a->axis.id = i+1;
    a->axis.mode = DM_MIT;
    a->axis.sign = i==4 ? -1 : 1;
    a->axis.timeout_ticks = *ticks;
    a->axis.mapping = (struct dm_limits){12.5f, i<3?10:30, i<3?28:10};
    if (!queries) {
        a->q = 0.1f*i;
        a->pm = a->axis.sign*a->q + 0.007f;
    }
    a->sample.motor.position = a->pm;
    // Isolate a changed PM register from a changed STATUS position.
    if (test("post_drift") && full==9) a->pm += 0.01f;
    return 0;
}

/* No actuator or write functions are linked. Check the exact axis, register
 * and pointer pattern on each individual exchange, including every rotation. */
int request(struct reading *a, enum m6_dm_reg reg, uint32_t *value) {
    assert(full == 6 && queries < 120*19);
    unsigned n = queries%19, i = a->axis.id-1;
    if (!n) {
        assert(i == queries/19%6 && value && reg == M6_DM_TIMEOUT);
        *value = test("watchdog_reset") && i==5 ? 0 :
                 test("watchdog_changed") && i==1 ? 1234 : 2000;
        if (test("not_ready")) a->ready = false;
        if (test("bad_mode")) a->axis.mode = DM_POSITION;
        if (test("cached_timeout")) a->axis.timeout_ticks = 0;
    } else {
        assert(i == (n>=13 ? n-13 : (n-1)/2));
        if (n<=11 && n%2) {
            assert(value && reg == M6_DM_XOUT);
            float q = 0.1f*i + 0.04f*RAD_PER_DEG;
            if (test("nan")) q = NAN;
            if (test("drift")) q += 0.02f;
            if (queries/19==118 && i==0 && test("late_xout"))
                q = -0.2f*RAD_PER_DEG;
            *value = dm_float_bits(q*a->axis.sign);
        } else {
            assert(!value && reg == M6_DM_STATUS);
            if (n==2 && test("first_on")) a->sample.motor.state=1;
            if (n==13 && test("second_on")) a->sample.motor.state=1;
            if (n==18 && test("hot")) a->sample.motor.motor_temperature=55;
            if (n==12 && test("mos_hot")) a->sample.motor.mos_temperature=56;
            if (n==12 && test("effort")) a->sample.effort_nm=10.0f;
            if (n==2 && test("position")) a->sample.motor.position=12.5f;
            if (n==2 && test("inf")) a->sample.velocity_rad_s=INFINITY;
            if (n==10 && queries/19==1 && test("j5_speed"))
                a->sample.velocity_rad_s=-0.075f;
            if (queries/19==118 && i==0) {
                if (n==2 && test("late_pm"))
                    a->sample.motor.position = a->pm + 0.25f*RAD_PER_DEG;
                if (n==13 && test("late_speed"))
                    a->sample.velocity_rad_s = 0.06f;
            }
        }
    }
    ++queries;
    cycles += k_us_to_cyc_ceil64(240);
    if (test("budget") && queries==19) cycles += k_us_to_cyc_ceil64(440);
    if (test("blocked") && queries==2) cycles += k_us_to_cyc_ceil64(5000);
    if (test("can_loss") && queries==13) return -EIO;
    if (test("bus") && queries==14) bus_error = -EIO;
    return 0;
}

#include "timing19.h"
int main(int argc, char **argv) {
    (void)bench_six; /* Shared helper header also declares the old diagnostic. */
    assert(argc == 2);
    scenario = argv[1];
    struct shell sh = {0};
    int rc = bench_cycle19(&sh);
    assert((rc == 0) == test("ok"));
    fprintf(stderr, "%u %u %u", full, queries, waits);
    return 0;
}
"""


class TestTiming19(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        folder = tempfile.TemporaryDirectory()
        cls.addClassCleanup(folder.cleanup)
        cls.exe = Path(folder.name) / "timing19"
        subprocess.run(
            [
                "cc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                "-DM6_COMMISSION", "-Ifirmware/src", "-Icore", "-Imotor",
                "-I../../VectorSpin/src", "-I../../digital_twin/c_kinematics/include",
                "../../VectorSpin/src/damiao_protocol.c",
                "-x", "c", "-", "-lm", "-o", cls.exe,
            ],
            cwd=Path(__file__).resolve().parents[1],
            input=HARNESS, text=True, check=True, timeout=10,
        )

    def audit(self, scenario, full, reads, waits=0):
        proc = subprocess.run(
            [self.exe, scenario], capture_output=True, text=True, check=True, timeout=2
        )
        row = json.loads(proc.stdout)
        self.assertEqual(proc.stderr, f"{full} {reads} {waits}")
        self.assertEqual(row["source"], "can_readonly")
        self.assertIs(row["actuation"], False)
        self.assertIs(row["ok"], scenario == "ok")
        return row

    def test_19_reads_and_absolute_clock(self):
        row = self.audit("ok", 12, 2280, 119)
        self.assertTrue(row["status_only_proxy"])
        self.assertEqual(row["cycles"], 120)
        self.assertEqual(row["reads_per_cycle"], 19)
        self.assertEqual(row["budget_us"], 5000)
        self.assertEqual(row["overruns"], 0)
        self.assertAlmostEqual(row["max_delta_deg"], 0.04)
        for field in ("min_us", "mean_us", "max_us"):
            self.assertEqual(row[field], 4560)
        self.assertEqual(row["max_start_late_us"], 40)
        self.assertEqual(row["max_period_jitter_us"], 40)
        self.assertEqual(row["max_elapsed_us"], 4600)

    def test_preflight_recheck(self):
        for case, count in [("unlock", 0), ("zero", 2)]:
            with self.subTest(case=case):
                self.audit(case, count, 0)
        for case, count in [("reset", 11), ("post_loss", 9)]:
            with self.subTest(case=case):
                self.audit(case, count, 2280, 119)
        self.check_feedback(
            self.audit("pre_on", 1, 0), 1, 0, -1, "FULL", "drive_state", 1, 0
        )
        self.check_feedback(
            self.audit("post_drift", 9, 2280, 119), 3, 120, -1, "FULL",
            "pm_register_delta_deg", math.degrees(0.01), 0.15,
        )

    def check_feedback(self, row, axis, cycle, step, reg, reason, value, limit):
        self.assertEqual(row["error"], "feedback")
        self.assertEqual(row["rc"], -5)
        self.assertEqual((row["id"], row["cycle"]), (axis, cycle))
        self.assertEqual((row["step"], row["reg"], row["reason"]), (step, reg, reason))
        if value is None:
            self.assertIsNone(row["value"])
        else:
            self.assertIn(type(row["value"]), (int, float))
            self.assertAlmostEqual(row["value"], value, delta=1e-5)
        self.assertIn(type(row["limit"]), (int, float))
        self.assertAlmostEqual(row["limit"], limit, delta=1e-5)
        q0 = (axis - 1) * 0.1
        self.assertAlmostEqual(row["q0_rad"], q0)
        self.assertAlmostEqual(row["pm0_rad"], (-q0 if axis == 5 else q0) + 0.007)
        self.assertEqual(row["elapsed_us"], (step + 1) * 240 + (40 if cycle == 1 else 0))

    def test_fail_on_first_bad_read(self):
        row = self.audit("can_loss", 6, 13)
        self.assertEqual((row["cycle"], row["id"], row["error"]), (0, 6, "can_read"))
        for case, step, axis, reg, reason, value, limit in [
            ("nan", 1, 1, "XOUT", "q_delta_deg", None, 0.15),
            ("drift", 1, 1, "XOUT", "q_delta_deg", math.degrees(0.02) + 0.04, 0.15),
            ("first_on", 2, 1, "STATUS", "drive_state", 1, 0),
            ("second_on", 13, 1, "STATUS", "drive_state", 1, 0),
            ("hot", 18, 6, "STATUS", "motor_c", 55, 55),
            ("mos_hot", 12, 6, "STATUS", "mos_c", 56, 55),
            ("effort", 12, 6, "STATUS", "effort_nm", 10, 10),
            ("position", 2, 1, "STATUS", "position_rad", 12.5, 12.5),
            ("inf", 2, 1, "STATUS", "velocity_rad_s", None, 0.05),
            ("lost_lock", 8, 4, "STATUS", "lock", 0, 1),
            ("bus", 13, 1, "STATUS", "bus", -5, 0),
            ("not_ready", 0, 1, "TIMEOUT", "not_ready", 0, 1),
            ("cached_timeout", 0, 1, "TIMEOUT", "timeout", 0, 2000),
            ("bad_mode", 0, 1, "TIMEOUT", "mode", 2, 1),
        ]:
            with self.subTest(case=case):
                row = self.audit(case, 6, step + 1)
                self.check_feedback(row, axis, 0, step, reg, reason, value, limit)

    def test_late_j1_feedback_stops_before_the_next_read(self):
        for case, step, reg, reason, value, limit in [
            ("late_xout", 1, "XOUT", "q_delta_deg", -0.2, 0.15),
            ("late_pm", 2, "STATUS", "pm_delta_deg", 0.25, 0.15),
            ("late_speed", 13, "STATUS", "velocity_rad_s", 0.06, 0.05),
        ]:
            with self.subTest(case=case):
                row = self.audit(case, 6, 118 * 19 + step + 1, 118)
                self.check_feedback(row, 1, 118, step, reg, reason, value, limit)

    def test_feedback_elapsed_includes_late_start_and_preserves_j5_sign(self):
        row = self.audit("j5_speed", 6, 19 + 11, 1)
        self.check_feedback(row, 5, 1, 10, "STATUS", "velocity_rad_s", -0.075, 0.05)

    def test_timeout_read_cannot_use_cached_value(self):
        for case, cycle in [("watchdog_reset", 5), ("watchdog_changed", 1)]:
            with self.subTest(case=case):
                row = self.audit(case, 6, cycle*19 + 1, cycle)
                self.assertEqual(row["error"], "timeout_changed")
                self.assertEqual(row["id"], cycle + 1)

    def test_inclusive_deadline_and_no_catchup(self):
        for case, reads, waited, scan, delay in [
            ("budget", 19, 0, 5000, 0), ("blocked", 2, 0, 5480, 0),
            ("late", 38, 1, 4560, 440), ("missed", 19, 1, 0, 5000),
        ]:
            with self.subTest(case=case):
                row = self.audit(case, 6, reads, waited)
                self.assertEqual(row["error"], "deadline")
                self.assertEqual(row["cycle"], waited)
                self.assertEqual(row["scan_us"], scan)
                self.assertEqual(row["start_late_us"], delay)
                self.assertEqual(row["elapsed_us"], scan+delay)
                self.assertEqual(row["overruns"], 1)
