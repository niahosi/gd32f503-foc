from __future__ import annotations

import threading
import unittest
import numpy as np

from servoscope.core import TelemetryRingBuffer


class TestRingBuffer(unittest.TestCase):
    def test_wrap_around_and_order(self) -> None:
        rb = TelemetryRingBuffer(num_channels=4, capacity=5)
        for i in range(8):
            rb.append(float(i) * 0.1, (float(i), float(i * 2), 0.0, -float(i)))
        self.assertEqual(rb.size, 5)
        ts, data = rb.get_all()
        np.testing.assert_allclose(ts, [0.3, 0.4, 0.5, 0.6, 0.7])
        np.testing.assert_allclose(data[0], [3.0, 4.0, 5.0, 6.0, 7.0])
        np.testing.assert_allclose(data[1], [6.0, 8.0, 10.0, 12.0, 14.0])

    def test_window_slicing(self) -> None:
        rb = TelemetryRingBuffer(num_channels=2, capacity=100)
        for i in range(50):
            rb.append(i * 0.01, (float(i), 0.0))
        ts, data = rb.get_window(0.10)
        self.assertGreaterEqual(ts.size, 10)
        self.assertAlmostEqual(ts[-1] - ts[0], 0.10, delta=0.015)

    def test_concurrent_read_write(self) -> None:
        rb = TelemetryRingBuffer(num_channels=8, capacity=256)
        stop = threading.Event()

        def writer() -> None:
            for i in range(2000):
                rb.append(i * 0.001, (1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0))
            stop.set()

        t = threading.Thread(target=writer)
        t.start()
        while not stop.is_set():
            ts, data = rb.get_window(0.1)
            if ts.size > 1:
                self.assertTrue(np.all(np.diff(ts) >= 0))
                self.assertEqual(data.shape[0], 8)
        t.join()
        self.assertEqual(rb.size, 256)


if __name__ == "__main__":
    unittest.main()
