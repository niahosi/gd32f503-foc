"""O30i 磨合与手动找零核心引擎单元测试。"""
import struct
import tempfile
import unittest
from pathlib import Path

from run_in_core import (
    CTRL_MODE,
    CURR_LIM,
    HAND,
    MAX_POS_RAD,
    MIN_POS_RAD,
    POS_TGT,
    READ,
    RIGHT_IDS,
    RunInEngine,
    RunInSettings,
    STATUS,
    VEL_LIM,
    VEL_TGT,
    WRITE,
    ZERO,
)


def _packet(device_id, cmd, data):
    body = bytes((len(data) + 1, device_id, cmd)) + data
    return b"\xaa\x55" + body + bytes((sum(body) & 0xFF,))


class FakeMotor:
    def __init__(self, device_id, *, pos=120, min_pos=0, max_pos=420, current=180, hand=0):
        self.device_id = device_id
        self.pos = pos
        self.min_pos = min_pos
        self.max_pos = max_pos
        self.current = current
        self.hand = hand
        self.rpm = 0
        self.fault = 0
        self.ctrl_mode = 0
        self.curr_lim = 0
        self.vel_lim = 600
        self.pos_tgt = pos
        self.vel_tgt = 0
        self.writes = []

    def step(self):
        if self.curr_lim == 0:
            self.rpm = 0
            return
        if self.ctrl_mode == 2:
            if self.vel_tgt == 0:
                self.rpm = 0
                return
            delta = 80 if self.vel_tgt > 0 else -80
            nxt = max(self.min_pos, min(self.max_pos, self.pos + delta))
            self.rpm = 0 if nxt == self.pos else (300 if delta > 0 else -300)
            self.pos = nxt
            return
        diff = self.pos_tgt - self.pos
        if abs(diff) <= 4:
            self.rpm = 0
            return
        step = max(-100, min(100, diff))
        nxt = max(self.min_pos, min(self.max_pos, self.pos + step))
        self.rpm = 0 if nxt == self.pos else (300 if step > 0 else -300)
        self.pos = nxt

    def handle(self, cmd, data):
        if cmd == STATUS:
            self.step()
            payload = struct.pack("<HHhHhHBB", 0, self.pos_tgt & 0xFFFF, self.pos,
                                  self.current, self.rpm, 0, 35, self.fault)
            return _packet(self.device_id, STATUS, payload)
        if cmd == READ:
            addr = struct.unpack_from("<H", data, 0)[0]
            val = self.hand if addr == HAND else 0
            return _packet(self.device_id, READ, struct.pack("<HH", addr, val))
        if cmd == WRITE:
            addr, raw = struct.unpack_from("<HH", data, 0)
            signed = struct.unpack("<h", struct.pack("<H", raw))[0]
            self.writes.append((addr, signed))
            if addr == CURR_LIM:
                self.curr_lim = raw
            elif addr == VEL_LIM:
                self.vel_lim = raw
            elif addr == CTRL_MODE:
                self.ctrl_mode = raw
            elif addr == VEL_TGT:
                self.vel_tgt = signed
            elif addr == POS_TGT:
                self.pos_tgt = signed
            elif addr == ZERO and raw == 1:
                self.min_pos -= self.pos
                self.max_pos -= self.pos
                self.pos = 0
                self.pos_tgt = 0
            payload = struct.pack("<HHhHhHBB", addr, self.pos_tgt & 0xFFFF, self.pos,
                                  self.current, self.rpm, 0, 35, self.fault)
            return _packet(self.device_id, WRITE, payload)
        return b""


class FakePort:
    def __init__(self, motors):
        self.motors = {m.device_id: m for m in motors}
        self._rx = bytearray()

    @property
    def in_waiting(self):
        return len(self._rx)

    def write(self, data):
        if len(data) >= 6 and data[:2] == b"\x55\xaa":
            length, dev_id, cmd = data[2], data[3], data[4]
            payload = data[5:5 + length - 1]
            motor = self.motors.get(dev_id)
            if motor is not None:
                self._rx.extend(motor.handle(cmd, payload))
        return len(data)

    def read(self, size):
        out = bytes(self._rx[:size])
        del self._rx[:size]
        return out


class RunInCoreTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.fakes = [FakeMotor(i, pos=150, min_pos=0, max_pos=420, current=210) for i in RIGHT_IDS]
        self.port = FakePort(self.fakes)
        self.engine = RunInEngine(self.port, clock=lambda: self.now)
        self.engine.scan()

    def test_manual_position_velocity_and_zeroing(self):
        # 位置环支持 -1200 ~ +1200 rad，绝不写 Iq 电流环
        self.engine.move_position(3, 1200, curr_lim_ma=900, vel_lim_rad_s=500)
        self.engine.move_position(3, -1200, curr_lim_ma=1000, vel_lim_rad_s=500)
        with self.assertRaises(ValueError):
            self.engine.move_position(3, MAX_POS_RAD + 1)
        with self.assertRaises(ValueError):
            self.engine.move_position(3, MIN_POS_RAD - 1)

        # 速度环点动与刹停
        self.engine.move_velocity(7, -300, curr_lim_ma=800)
        self.engine.stop_velocity(7)
        self.engine.cut_power(7)
        self.assertEqual(self.fakes[1].curr_lim, 0)
        # 确认从未写入电流环模式 (CTRL_MODE == 1 或 3)
        for fake in self.fakes:
            modes = [val for addr, val in fake.writes if addr == CTRL_MODE]
            self.assertTrue(all(m in (0, 2) for m in modes))

        # 单路手动定零 & 多路同时定零
        self.engine.set_zero(3)
        self.assertEqual(self.engine.motors[3].position_rad, 0)
        self.assertTrue(self.engine.motors[3].zeroed)

        self.engine.selected_ids = {7, 11}
        self.engine.set_zero_many()
        self.assertEqual(self.engine.motors[7].position_rad, 0)
        self.assertEqual(self.engine.motors[11].position_rad, 0)
        self.assertFalse(self.engine.motors[15].zeroed)

    def test_single_and_batch_auto_homing_both_modes(self):
        # 单路速度找零（只动 ID 3）
        self.engine.settings = RunInSettings(homing_mode="velocity", run_min_rad=20)
        self.engine.start_homing([3], background=False)
        for _ in range(30):
            self.now += 0.1
            self.engine.poll_once()
        self.assertTrue(self.engine.motors[3].zeroed)
        self.assertEqual(self.engine.motors[3].state, "就绪")
        self.assertFalse(self.engine.motors[7].zeroed)

        # 多路位置找零（同时找 ID 7 和 ID 11）
        self.engine.settings = RunInSettings(homing_mode="position", run_min_rad=20)
        self.engine.selected_ids = {7, 11}
        self.engine.start_homing(background=False)
        for _ in range(30):
            self.now += 0.1
            self.engine.poll_once()
        self.assertTrue(self.engine.motors[7].zeroed)
        self.assertTrue(self.engine.motors[11].zeroed)
        self.assertEqual(self.fakes[1].curr_lim, 0)

    def test_run_in_objective_avg_and_csv_without_verdict(self):
        # 人工定零后直接磨合（无需自动找零）
        self.engine.set_zero(3)
        self.engine.set_upper_limit(3, 250)
        self.engine.selected_ids = {3}
        self.engine.settings = RunInSettings(
            run_min_rad=20, run_max_rad=400, dwell_ms=100, target_cycles=2
        )
        self.engine.start_run_in(background=False)
        for _ in range(80):
            self.now += 0.1
            self.engine.poll_once()
            if not self.engine.busy:
                break
        m = self.engine.motors[3]
        self.assertEqual(m.cycles, 2)
        self.assertEqual(m.state, "就绪")
        self.assertAlmostEqual(m.avg_current_ma, 210.0, places=1)
        self.assertFalse(hasattr(m, "result"))

        with tempfile.TemporaryDirectory() as tmp:
            csv_path = Path(tmp) / "out.csv"
            self.engine.export_csv(csv_path)
            header = csv_path.read_text(encoding="utf-8-sig").splitlines()[0]
            self.assertNotIn("判定", header)
            self.assertIn("电流均值", header)
            self.assertIn("实时电流", header)


if __name__ == "__main__":
    unittest.main()
