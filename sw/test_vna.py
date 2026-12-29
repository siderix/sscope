# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 sScope Contributors
"""Synthetic VNA tests. No converter access."""

from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

import vna


DUT = np.array([[0.12 - 0.03j, 0.08 + 0.25j],
                [-0.63 + 0.37j, 0.15 + 0.05j]])


class Synthetic:
    fs, period = 4_915_200_000, 8192

    def __init__(self):
        self.calls = []

    def tone(self, dac, k, amplitude):
        self.calls.append((dac, k))
        # Vary the common phase across records. Add DC and an adjacent tone.
        t = 2 * np.pi * np.arange(2 * self.period) / self.period
        wave = amplitude * np.exp(1j * (k * t + 1.7 * len(self.calls)))
        x = np.zeros((4, len(t)))
        x[2 * dac] = wave.real
        x[1::2] = (DUT[:, dac, None] * wave).real
        x += 0.02 + 0.1 * np.cos((k + 1) * t)
        return np.rint(8192 * x).astype(np.int16) * 4


class TestSweep(unittest.TestCase):
    def test_forward_reverse_ratios_and_actual_bins(self):
        cap = Synthetic()
        f, s = vna.sweep(cap, 300.1e6, 302.3e6, 3, 0.4, averages=2)
        np.testing.assert_array_equal(f, [300e6, 301.2e6, 302.4e6])
        self.assertEqual(cap.calls, [(i, k) for i in (0, 1)
                                     for k in (500, 502, 504) for _ in range(2)])
        np.testing.assert_allclose(s, np.broadcast_to(DUT, s.shape), atol=3e-5)

    def test_reject_bad_grid_before_requesting_tones(self):
        cap = Synthetic()
        for start, stop in [(0, 1e9), (1e9, cap.fs / 2), (3e6, 3.6e6)]:
            with self.assertRaises(ValueError):
                vna.sweep(cap, start, stop, 3, 0.2)
        with self.assertRaises(ValueError):
            vna.sweep(cap, 300e6, 600e6, 3, 0.2, averages=True)
        self.assertFalse(cap.calls)

    def test_abort_on_clipping_or_missing_reverse_reference(self):
        for code, error in [(32764, "clipping"), (-32768, "clipping"), (0, "weak reference a2")]:
            cap = Synthetic()

            def bad_reverse(dac, k, amplitude):
                x = Synthetic.tone(cap, dac, k, amplitude)
                if dac == 1:
                    x[2] = code
                return x

            cap.tone = bad_reverse
            with self.assertRaisesRegex(ValueError, error):
                vna.sweep(cap, 600e6, 900e6, 2, 0.3)

    def test_touchstone_order(self):
        text = vna.touchstone(np.array([1e9]), DUT[None], source="raw")
        self.assertIn("# Hz S RI R 50", text)
        np.testing.assert_array_equal(np.fromstring(text.splitlines()[-1], sep=" "),
                                      [1e9, 0.12, -0.03, -0.63, 0.37, 0.08, 0.25, 0.15, 0.05])

    def test_demo_resonance(self):
        f, s = vna.demo()
        at_resonance = np.argmax(abs(s[:, 1, 0]))
        self.assertEqual(f[at_resonance], 1.2e9)
        np.testing.assert_allclose(abs(s[at_resonance]), [[1 / 11, 1 / 11], [9 / 11, 0.09 / 11]])
        self.assertIn("synthetic", vna.touchstone(f, s, source="demo"))


def distort(s):
    """Solve b = S (a_source + mismatch b) independently in each direction."""
    measured = np.empty_like(s)
    leakage = np.array([[0.02j, -0.005j], [0.004, 0.01]])
    gain = np.array([[0.8, -0.9j], [0.7j, 0.95]])
    for source, mismatch in enumerate(((0.03j, -0.06), (0.1, 0.1j))):
        b = np.linalg.solve(np.eye(2) - s @ np.diag(mismatch), s)
        measured[:, :, source] = leakage[:, source] + gain[:, source] * b[:, :, source]
    return measured


@unittest.skipUnless(find_spec("skrf"), "optional offline calibration requires scikit-rf")
class TestSOLT(unittest.TestCase):
    def setUp(self):
        import skrf as rf

        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.kit = Path(tmp.name)
        for subdir in ("ideal", "measured"):
            (self.kit / subdir).mkdir()
        self.f = np.array([300e6, 900e6, 1.2e9])
        self.s = DUT * np.exp(1j * self.f[:, None, None] * 1e-9)
        standards = dict(short=-np.eye(2), open=np.eye(2), load=np.zeros((2, 2)),
                         thru=np.array([[0.01j, -0.98j], [-0.98j, 0.02]]))
        for name, model in standards.items():
            ideal = np.broadcast_to(model, self.s.shape).astype(complex)
            rf.Network(f=self.f, f_unit="hz", s=ideal, z0=50).write_touchstone(
                str(self.kit / "ideal" / name), form="ri")
            self.save(name, distort(ideal))
        self.save("isolation", distort(np.zeros_like(self.s)))

    def save(self, name, s, source="raw"):
        path = self.kit / "measured" / (name + ".s2p")
        path.write_text(vna.touchstone(self.f, s, source=source))
        return path

    def test_correct_nonideal_thru_with_leakage_and_mismatch(self):
        f, raw = vna.load_raw(self.save("dut", distort(self.s)))
        np.testing.assert_allclose(vna.calibrate(f, raw, self.kit), self.s, atol=1e-12)

    def test_reject_wrong_grid_singular_standards_and_processed_input(self):
        with self.assertRaisesRegex(ValueError, "grid"):
            vna.calibrate(self.f + 1, self.s, self.kit)
        self.save("open", distort(np.zeros_like(self.s)))
        with self.assertRaisesRegex(ValueError, "distinct"):
            vna.calibrate(self.f, self.s, self.kit)
        for source in ("demo", "solt"):
            with self.assertRaisesRegex(ValueError, "raw"):
                vna.load_raw(self.save("dut", self.s, source))

    def test_reject_thru_equal_isolation_and_accept_ghz_standards(self):
        import skrf as rf

        # GHz-unit ideal standards on actual RFSoC bins must pass grid matching.
        for name in ("short", "open", "load", "thru"):
            net = rf.Network(str(self.kit / "ideal" / f"{name}.s2p"))
            rf.Network(f=net.f / 1e9, f_unit="ghz", s=net.s, z0=50).write_touchstone(
                str(self.kit / "ideal" / name), form="ri")
        f, raw = vna.load_raw(self.save("dut", distort(self.s)))
        np.testing.assert_allclose(vna.calibrate(f, raw, self.kit), self.s, atol=1e-12)

        # Measured thru identical to isolation yields zero net transmission and must raise ValueError.
        thru = rf.Network(str(self.kit / "measured/thru.s2p")).s
        self.save("isolation", thru)
        with self.assertRaisesRegex(ValueError, "isolation"):
            vna.calibrate(f, raw, self.kit)


if __name__ == "__main__":
    unittest.main()
