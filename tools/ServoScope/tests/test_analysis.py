from __future__ import annotations

import unittest
import numpy as np

from servoscope.core import analyze_step_response, compute_fft


class TestAnalysis(unittest.TestCase):
    def test_second_order_step_metrics(self) -> None:
        # Underdamped 2nd-order system: wn = 40 rad/s, zeta = 0.4
        # Theoretical overshoot = exp(-pi*zeta / sqrt(1 - zeta^2)) ~= 25.38%
        fs = 1000.0
        t = np.arange(0.0, 1.0, 1.0 / fs)
        ref = np.where(t >= 0.1, 10.0, 0.0)
        wn = 40.0
        zeta = 0.4
        wd = wn * np.sqrt(1.0 - zeta**2)
        phi = np.arccos(zeta)
        y = np.zeros_like(t)
        mask = t >= 0.1
        tau = t[mask] - 0.1
        y[mask] = 10.0 * (1.0 - (1.0 / np.sqrt(1.0 - zeta**2)) * np.exp(-zeta * wn * tau) * np.sin(wd * tau + phi))

        m = analyze_step_response(t, y, reference=ref)
        self.assertAlmostEqual(m.overshoot_pct, 25.38, delta=1.2)
        self.assertIsNotNone(m.rise_time_s)
        self.assertIsNotNone(m.settling_time_s)
        self.assertAlmostEqual(m.final_value, 10.0, delta=0.05)

    def test_fft_peak_detection(self) -> None:
        fs = 1000.0
        t = np.arange(0.0, 1.0, 1.0 / fs)
        y = 2.0 + 3.5 * np.sin(2.0 * np.pi * 65.0 * t) + 0.4 * np.sin(2.0 * np.pi * 180.0 * t)
        res = compute_fft(t, y)
        self.assertAlmostEqual(res.peak_freq_hz, 65.0, delta=1.5)
        self.assertAlmostEqual(res.peak_magnitude, 3.5, delta=0.15)


if __name__ == "__main__":
    unittest.main()
