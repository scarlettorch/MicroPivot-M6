"""Offline checks of the six-second MOVEL position audit."""

from copy import deepcopy
import ctypes as ct
import itertools
import unittest

import numpy as np

from audit_slow import (
    BareFK,
    CAPTURES,
    PERIOD_MS,
    TICKS,
    _alignment,
    audit_capture,
    decoded_positions,
    mixed_metrics,
    read_capture,
    references,
)
from m6 import ROOT
from protocol_v1_planner import forward


class SlowAuditTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.first = read_capture(CAPTURES[0])[0]
        cls.fk = BareFK()

    def test_unquantized_start_and_fixed_time_grid(self):
        refs = references(self.first)
        self.assertEqual(refs.shape, (1201, 6))
        self.assertEqual(TICKS * PERIOD_MS, 6000)
        self.assertEqual(refs.dtype, np.float32)
        start = forward(self.first["q_deg"], self.first["tool"])
        xyz = self.fk(refs)
        np.testing.assert_array_equal(xyz[0], start[:3])
        self.assertLess(np.max(np.linalg.norm(xyz[:, :2] - xyz[0, :2], axis=1)), 0.005)
        self.assertAlmostEqual(float(xyz[-1, 2] - xyz[0, 2]), 1, delta=0.002)

    def test_float32_field_roundtrip(self):
        refs = references(self.first)
        pm, sign = _alignment(self.first)
        self.assertEqual(sign.tolist(), [1, 1, 1, 1, -1, 1])
        nearest = ct.CDLL(str(ROOT / "build/libm6.so")).m6_position_nearest
        nearest.argtypes = [ct.c_float, ct.POINTER(ct.c_uint16)]
        nearest.restype = ct.c_bool

        def f(x):
            return ct.c_float(x).value

        for method in ("nearest", "truncate"):
            actual = decoded_positions(refs, pm, sign, method)
            self.assertEqual(actual.dtype, np.float32)
            for i in [0, 1, 3, 177, 500, 601, 999, 1200]:
                for j in range(6):
                    base, anchor = float(refs[0, j]), float(pm[j])
                    direction = int(sign[j])
                    p = f(anchor + direction * f(float(refs[i, j]) - base))
                    if method == "nearest":
                        n = ct.c_uint16()
                        self.assertTrue(nearest(p, ct.byref(n)))
                        code = n.value
                    else:
                        code = int(f(f(f(p + 12.5) / 25) * 65535))
                    decoded = f(f(f(code / 65535) * 25) - 12.5)
                    self.assertEqual(
                        float(actual[i, j]), f(base + direction * f(decoded - anchor))
                    )

    def test_all_subsets_including_initial_hold_and_repeats(self):
        # Compare to a brute force enumeration of all 64 endpoints, including
        # steps on which no axis changes and steps with nonconsecutive axes.
        q0 = references(self.first)[0]
        steps = np.array(
            [
                [1, 1, -1, -1, 1, 1],
                [1, 1, -1, -1, 1, 1],
                [1, 2, -1, -2, 1, 1],
                [1, 2, -1, -2, 0, 1],
                [2, 2, 0, -2, 0, 2],
            ],
            np.float32,
        )
        q = q0 + steps * np.float32(25 / 65535)
        origin = self.fk(q0[None])[0]
        measured = mixed_metrics(q0, q, origin, self.fk)
        choices = list(itertools.product((False, True), repeat=6))
        old = q0
        min_z = back = from_old = xy = 0.0
        after_hold = float("inf")
        for i, new in enumerate(q):
            rows = [np.where(bits, new, old) for bits in choices]
            delta = self.fk(rows) - origin
            z = delta[:, 2]
            if i == 0:
                self.assertEqual(measured["mixed_hold_min_dz_mm"], float(z.min()))
                self.assertEqual(
                    measured["mixed_hold_max_xy_mm"],
                    float(np.hypot(delta[:, 0], delta[:, 1]).max()),
                )
            else:
                after_hold = min(after_hold, float(z.min()))
            min_z = min(min_z, float(z.min()))
            xy = max(xy, float(np.max(np.hypot(delta[:, 0], delta[:, 1]))))
            from_old = max(from_old, float(z[0] - z.min()))
            for a, b in itertools.product(range(64), repeat=2):
                if a & b == a:
                    back = max(back, float(z[a] - z[b]))
            old = new
        self.assertEqual(measured["mixed_min_dz_mm"], min_z)
        self.assertEqual(measured["mixed_after_hold_min_dz_mm"], after_hold)
        self.assertEqual(measured["mixed_max_xy_mm"], xy)
        self.assertEqual(measured["mixed_max_from_old_mm"], from_old)
        self.assertEqual(measured["mixed_max_backstep_mm"], back)

    def test_invalid_input_does_not_enter_audit(self):
        for key, value in [
            ("pm_rad", float("nan")),
            ("pm_rad", 12.5),
            ("sign", 1),
            ("id", 4),
            ("mode_id", 2),
            ("pvt_max", [12, 30, 10]),
            ("drive_state", 1),
        ]:
            row = deepcopy(self.first)
            row["axes"][4][key] = value
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, "J5"):
                _alignment(row)
        row = deepcopy(self.first)
        row["tool"]["tcp"][2] = 1
        with self.assertRaisesRegex(ValueError, "bare arm"):
            _alignment(row)
        with self.assertRaises(ValueError):
            self.fk([[1, 2, 3]])

    def test_both_recordings(self):
        for path in CAPTURES:
            with self.subTest(capture=path.name):
                report = audit_capture(path, per_sample=True)
                self.assertEqual(report["samples"], 61)
                self.assertEqual(len({x["received_at"] for x in report["results"]}), 61)
                trunc = report["truncate"]
                near = report["nearest"]
                self.assertEqual(trunc["negative_count"]["min_dz_mm"], 61)
                self.assertEqual(near["negative_count"]["min_dz_mm"], 0)
                self.assertEqual(near["negative_count"]["mixed_hold_min_dz_mm"], 61)
                self.assertEqual(
                    near["negative_count"]["mixed_after_hold_min_dz_mm"], 0
                )
                self.assertAlmostEqual(
                    trunc["range"]["mixed_min_dz_mm"][0], -0.010, delta=0.0002
                )
                self.assertAlmostEqual(
                    near["range"]["mixed_min_dz_mm"][0], -0.003, delta=0.0002
                )
                for result in report["results"]:
                    a, b = result["truncate"], result["nearest"]
                    self.assertLess(a["hold_xy_mm"], b["hold_xy_mm"])
                    self.assertLess(b["max_xy_mm"], a["max_xy_mm"])
                    self.assertLess(b["max_backstep_mm"], a["max_backstep_mm"])
                    self.assertAlmostEqual(b["end_dz_mm"], 1, delta=0.004)
                    for stats in (a, b):
                        self.assertLessEqual(
                            stats["mixed_min_dz_mm"], stats["min_dz_mm"]
                        )
                        self.assertGreaterEqual(
                            stats["mixed_max_xy_mm"], stats["max_xy_mm"]
                        )
                        self.assertGreaterEqual(
                            stats["mixed_max_backstep_mm"], stats["max_backstep_mm"]
                        )
