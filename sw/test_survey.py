# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 sScope Contributors
"""Known ADC tones and noise only."""

import unittest

import numpy as np

from survey import Capture, analyze


class SurveyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        n = 8192
        cls.step = Capture.fs / n / 1e6
        x = np.random.default_rng(41).normal(0, 8, (16, 4, n))
        phase = 2 * np.pi * np.arange(n) / n

        def tone(k):
            return np.cos(k * phase)

        # Alternate powers to distinguish mean power from mean dBFS.
        x[::2, 0] += 400 * tone(1000)
        x[1::2, 0] += 800 * tone(1000)
        x[:, 1] += 200 * tone(1000)
        x[:, 0] += 80 + 60 * tone(2000)
        x[:, 1] += 80 * tone(n // 2)
        x[:, 2:] += 50 * tone(750)
        x[0, :2] += 150 * tone(2300.5)
        x[1, 0] += 120 * tone(3000)
        x[2, 1] += 120 * tone(3000)
        cls.rows, cls.median = analyze(np.rint(x).astype(np.int16) * 4)

    def test_joint_power_and_possible_images(self):
        row = next(r for r in self.rows if r["folded_MHz"] == 600)
        self.assertEqual((row["group"], row["duration"], row["hits"]), ("A+B", "persistent", 16))
        self.assertAlmostEqual(row["A_mean_dBFS"], 10 * np.log10(400000 / 8192**2), delta=0.02)
        self.assertAlmostEqual(row["A_minus_B_dB"], 10, delta=0.02)
        self.assertGreater(row["B_minus_maxCD_dB"], 30)
        self.assertLess(abs(self.median[0] - self.median[1]), 1)
        self.assertEqual(row["half_bin_kHz"], 300)
        np.testing.assert_allclose([row["Fs_minus_f_MHz"], row["Fs_plus_f_MHz"]], [4315.2, 5515.2])

    def test_dc_nyquist_harmonic_and_controls(self):
        groups = {round(r["folded_MHz"] / self.step): r["group"] for r in self.rows
                  if r["duration"] == "persistent"}
        self.assertEqual(groups, {0: "A only", 750: "C/D only", 1000: "A+B",
                                  2000: "A only", 4096: "B only"})

    def test_bursts_require_coincidence_in_same_record(self):
        bursts = [r for r in self.rows if r["duration"] == "transient"]
        joint = [r for r in bursts if r["group"] == "A+B"]
        self.assertEqual(len(joint), 1)
        self.assertAlmostEqual(joint[0]["folded_MHz"] / self.step, 2300.5, delta=0.5)
        self.assertEqual({r["group"] for r in bursts if r["folded_MHz"] == 1800},
                         {"A only", "B only"})


if __name__ == "__main__":
    unittest.main()
