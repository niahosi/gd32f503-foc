from __future__ import annotations

import tempfile
import time
import unittest
from pathlib import Path

from servoscope.core import (
    ParamManager,
    ServoController,
    export_telemetry_csv,
    load_telemetry_csv,
)
from servoscope.protocol import ControlMode, MotorState, TriggerEdge


class TestMockAndController(unittest.TestCase):
    def test_end_to_end_mock_velocity_and_estop(self) -> None:
        cfg_path = Path(__file__).resolve().parents[1] / "config" / "params.yaml"
        pm = ParamManager(cfg_path)
        self.assertGreaterEqual(len(pm.params), 15)

        ctrl = ServoController(pm)
        try:
            ctrl.connect_mock(telemetry_hz=500.0, add_noise=False)
            time.sleep(0.15)

            # Command velocity closed loop
            ctrl.set_control_target(ControlMode.VELOCITY, 30.0)
            time.sleep(0.45)

            snap = ctrl.get_snapshot()
            self.assertTrue(snap.connected)
            self.assertEqual(snap.state, MotorState.CLOSED_LOOP)
            ts, data = ctrl.ring_buffer.get_all()
            self.assertGreater(ts.size, 80)
            # Velocity feedback (CH4) should converge close to 30 rad/s
            self.assertGreater(float(data[4, -1]), 22.0)

            # Update PID param and verify sync response
            ctrl.write_param(20, 0.25)
            time.sleep(0.08)
            updates = ctrl.drain_param_updates()
            self.assertTrue(any(u.param_id == 20 and abs(u.value - 0.25) < 1e-4 for u in updates))

            # Arm single-shot trigger scope and provoke a rising edge on Iq_fb (CH1)
            ctrl.arm_trigger_scope(channel_index=1, edge=TriggerEdge.RISING, threshold=0.5, sample_count=128)
            ctrl.set_control_target(ControlMode.VELOCITY, 65.0)
            time.sleep(0.25)
            captures = ctrl.drain_trigger_captures()
            self.assertGreaterEqual(len(captures), 1)
            self.assertEqual(len(captures[0].samples), 128)

            # Export and reload CSV
            with tempfile.TemporaryDirectory() as tmp:
                csv_path = Path(tmp) / "capture.csv"
                names = [ch.name for ch in pm.channels]
                rows = export_telemetry_csv(csv_path, ts, data, names)
                self.assertEqual(rows, ts.size)
                ts2, data2, names2 = load_telemetry_csv(csv_path)
                self.assertEqual(ts2.size, ts.size)
                self.assertEqual(data2.shape, data.shape)
                self.assertEqual(names2, names)

            # E-STOP disables motor cleanly
            ctrl.estop()
            time.sleep(0.1)
            self.assertEqual(ctrl.get_snapshot().state, MotorState.IDLE)
        finally:
            ctrl.disconnect()


if __name__ == "__main__":
    unittest.main()
