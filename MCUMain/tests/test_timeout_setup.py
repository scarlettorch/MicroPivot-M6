"""Run the firmware timeout procedure against six in-memory drives only."""

import errno
from pathlib import Path
import subprocess
import tempfile
import unittest


HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool inhibited = true;
static int bus_error;
static uint32_t values[6];
static unsigned checks[6], writes[6], verified[6];
static int fault_axis;
static const char *scenario;

static int timeout_check(int i, uint32_t *ticks)
{
    assert(i >= 0 && i < 6);
    if (i == fault_axis && !strcmp(scenario, "check_error"))
        return -EPERM;
    if (++checks[i] == 2 && i == fault_axis) {
        if (!strcmp(scenario, "changed"))
            values[i] = 100;
        if (!strcmp(scenario, "lost_lock"))
            inhibited = false;
        if (!strcmp(scenario, "lost_bus"))
            bus_error = -ENETDOWN;
    }
    if (i == fault_axis && checks[i] == 3 + writes[i]) {
        if (!strcmp(scenario, "final_read_error"))
            return -ETIMEDOUT;
        if (!strcmp(scenario, "final_lost_lock"))
            inhibited = false;
        if (!strcmp(scenario, "final_lost_bus"))
            bus_error = -ENETDOWN;
        if (!strcmp(scenario, "final_mismatch"))
            values[i] = 1999;
    }
    *ticks = values[i];
    if (writes[i]) {
        if (i == fault_axis && !strcmp(scenario, "read_error"))
            return -ETIMEDOUT;
        if (i == fault_axis && !strcmp(scenario, "mismatch"))
            *ticks = 1999;
        verified[i] = *ticks == 2000;
    }
    return 0;
}

static int write_timeout(int i)
{
    assert(i >= 0 && i < 6);
    writes[i]++;
    if (i == fault_axis && !strcmp(scenario, "write_error"))
        return -EIO;
    if (i == 5 && !strcmp(scenario, "earlier_reset"))
        values[fault_axis] = 0;
    values[i] = 2000;
    return 0;
}

#include "timeout_setup.h"

int main(int argc, char **argv)
{
    assert(argc == 9);
    scenario = argv[1];
    fault_axis = atoi(argv[2]) - 1;
    for (int i = 0; i < 6; ++i)
        values[i] = (uint32_t)strtoul(argv[i + 3], NULL, 10);
    inhibited = strcmp(scenario, "unlocked") != 0;
    bus_error = !strcmp(scenario, "bus_error") ? -ENODEV : 0;
    int failed = 0;
    int rc = setup_timeouts(&failed);
    printf("%d %d %d", rc, failed, inhibited);
    for (int i = 0; i < 6; ++i)
        printf(" %u %u %u", writes[i], verified[i], checks[i]);
    puts("");
    return 0;
}
"""


class TimeoutSetup(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(temp.cleanup)
        cls.binary = Path(temp.name) / "timeout_setup"
        headers = Path(__file__).resolve().parents[1] / "firmware" / "src"
        subprocess.run(
            ["cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
             "-I", headers, "-x", "c", "-", "-o", cls.binary],
            input=HARNESS, text=True, check=True,
        )

    def run_setup(self, scenario, axis=0, initial=(0,) * 6):
        result = subprocess.run(
            [self.binary, scenario, str(axis), *map(str, initial)],
            check=True, text=True, stdout=subprocess.PIPE, timeout=5,
        )
        rc, failed, locked, *trace = map(int, result.stdout.split())
        writes, verified, checks = trace[::3], trace[1::3], trace[2::3]
        self.assertEqual(locked, scenario not in ("unlocked", "lost_lock", "final_lost_lock"))
        if scenario == "ok":
            self.assertEqual(rc, 0)
            self.assertEqual(failed, 0)
            self.assertEqual(checks, [3 + count for count in writes])
        else:
            self.assertLess(rc, 0)
            if axis:
                self.assertEqual(failed, axis)
            if scenario == "earlier_reset" or scenario.startswith("final_"):
                self.assertEqual(checks, [2 + count + (i < axis) for i, count in enumerate(writes)])
                if scenario == "final_read_error":
                    self.assertEqual(rc, -errno.ETIMEDOUT)
        return writes, verified

    def test_write_only_unset_axes_and_verify_each(self):
        for initial in ([0] * 6, [2000] * 6, [2000, 0, 0, 2000, 0, 2000]):
            with self.subTest(initial=initial):
                expected = [int(ticks == 0) for ticks in initial]
                self.assertEqual(self.run_setup("ok", initial=initial), (expected, expected))

    def test_unlocked_or_bus_fault_never_writes(self):
        for scenario in ("unlocked", "bus_error"):
            with self.subTest(scenario=scenario):
                self.assertEqual(self.run_setup(scenario)[0], [0] * 6)

    def test_preflight_all_axes_before_first_write(self):
        for axis in range(1, 7):
            with self.subTest(axis=axis):
                self.assertEqual(self.run_setup("check_error", axis)[0], [0] * 6)
            for ticks in (1, 1999, 2001, 0xFFFFFFFF):
                with self.subTest(axis=axis, ticks=ticks):
                    initial = [0] * 6
                    initial[axis - 1] = ticks
                    self.assertEqual(self.run_setup("invalid", axis, initial)[0], [0] * 6)

    def test_stop_on_first_write_or_verification_failure(self):
        for scenario in ("write_error", "read_error", "mismatch"):
            for axis in range(1, 7):
                with self.subTest(scenario=scenario, axis=axis):
                    writes, verified = self.run_setup(scenario, axis)
                    self.assertEqual(writes, [1] * axis + [0] * (6 - axis))
                    self.assertEqual(verified, [1] * (axis - 1) + [0] * (7 - axis))

    def test_recheck_before_writing_each_axis(self):
        for scenario in ("changed", "lost_lock", "lost_bus"):
            for axis in range(1, 7):
                with self.subTest(scenario=scenario, axis=axis):
                    prefix = [1] * (axis - 1) + [0] * (7 - axis)
                    self.assertEqual(self.run_setup(scenario, axis), (prefix, prefix))

    def test_earlier_drive_resets_during_last_write(self):
        for axis in range(1, 6):
            for ticks in (0, 2000):
                with self.subTest(axis=axis, initial_ticks=ticks):
                    initial = [0] * 6
                    initial[axis - 1] = ticks
                    writes, _ = self.run_setup("earlier_reset", axis, initial)
                    self.assertEqual(writes, [int(value == 0) for value in initial])

    def test_stop_on_first_error_in_final_scan_without_rewriting(self):
        for scenario in ("final_read_error", "final_mismatch", "final_lost_lock", "final_lost_bus"):
            for initial in ([0] * 6, [2000] * 6):
                for axis in range(1, 7):
                    with self.subTest(scenario=scenario, axis=axis, initial=initial):
                        writes, _ = self.run_setup(scenario, axis, initial)
                        self.assertEqual(writes, [int(value == 0) for value in initial])
