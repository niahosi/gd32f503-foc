from __future__ import annotations

import struct
import unittest

from servoscope.protocol import (
    AckFrame,
    ControlMode,
    DefaultBinaryProtocol,
    JustFloatProtocol,
    MotorState,
    MsgId,
    ParamResponse,
    SystemCommand,
    TelemetryFrame,
    TriggerCaptureFrame,
    crc16_modbus,
)


class TestProtocol(unittest.TestCase):
    def test_crc16_modbus_known_vector(self) -> None:
        # Standard Modbus CRC-16 check value for b"123456789" is 0x4B37
        self.assertEqual(crc16_modbus(b"123456789"), 0x4B37)

    def test_telemetry_encode_decode_sticky_and_split(self) -> None:
        proto = DefaultBinaryProtocol()
        ch1 = (1.0, 0.95, 0.01, 20.0, 19.8, 3.14, 3.12, 24.1)
        ch2 = (2.0, 1.90, -0.02, 40.0, 38.5, 6.28, 6.20, 23.9)
        f1 = DefaultBinaryProtocol.encode_telemetry(100, MotorState.CLOSED_LOOP, 0, 42.5, ch1)
        f2 = DefaultBinaryProtocol.encode_telemetry(101, MotorState.FAULT, 0x0004, 43.0, ch2)

        # Sticky packets + leading garbage + split across irregular chunks
        stream = b"\x00\xFF\xAA\x12" + f1 + f2
        events = []
        for i in range(0, len(stream), 7):
            events.extend(proto.feed(stream[i : i + 7]))

        self.assertEqual(len(events), 2)
        self.assertIsInstance(events[0], TelemetryFrame)
        self.assertIsInstance(events[1], TelemetryFrame)
        ev0: TelemetryFrame = events[0]  # type: ignore[assignment]
        ev1: TelemetryFrame = events[1]  # type: ignore[assignment]
        self.assertAlmostEqual(ev0.timestamp_s, 0.100, places=5)
        self.assertEqual(ev0.state, MotorState.CLOSED_LOOP)
        self.assertAlmostEqual(ev0.channels[1], 0.95, places=5)
        self.assertEqual(ev1.state, MotorState.FAULT)
        self.assertEqual(ev1.fault, 0x0004)
        self.assertGreater(proto.stats.dropped_bytes, 0)
        self.assertEqual(proto.stats.crc_errors, 0)

    def test_corrupted_crc_recovery(self) -> None:
        proto = DefaultBinaryProtocol()
        good = DefaultBinaryProtocol.encode_param_response(20, 0.15, is_write_ack=True, ok=True)
        bad = bytearray(good)
        bad[-1] ^= 0xFF  # Corrupt CRC

        events = proto.feed(bytes(bad) + good)
        self.assertEqual(len(events), 1)
        self.assertIsInstance(events[0], ParamResponse)
        self.assertEqual(proto.stats.crc_errors, 1)
        resp: ParamResponse = events[0]  # type: ignore[assignment]
        self.assertEqual(resp.param_id, 20)
        self.assertAlmostEqual(resp.value, 0.15, places=5)
        self.assertTrue(resp.is_write_ack)

    def test_trigger_chunk_reassembly(self) -> None:
        proto = DefaultBinaryProtocol()
        samples = [float(i) * 0.25 for i in range(125)]
        chunks = DefaultBinaryProtocol.encode_trigger_chunks(
            channel_index=1, sample_rate_hz=10000.0, samples=samples, chunk_samples=32
        )
        events = []
        for c in chunks:
            events.extend(proto.feed(c))
        self.assertEqual(len(events), 1)
        self.assertIsInstance(events[0], TriggerCaptureFrame)
        cap: TriggerCaptureFrame = events[0]  # type: ignore[assignment]
        self.assertEqual(cap.channel_index, 1)
        self.assertEqual(len(cap.samples), 125)
        self.assertAlmostEqual(cap.samples[-1], 124 * 0.25, places=4)

    def test_host_command_encoders(self) -> None:
        proto = DefaultBinaryProtocol()
        f_target = proto.encode_control_target(ControlMode.VELOCITY, 35.5)
        f_sys = proto.encode_system_command(SystemCommand.ESTOP_DISABLE)
        f_rd = proto.encode_param_read(10)
        f_wr = proto.encode_param_write(10, 1.25)
        self.assertEqual(f_target[:3], bytes([0xAA, 0x55, MsgId.SET_TARGET]))
        self.assertEqual(f_sys[:3], bytes([0xAA, 0x55, MsgId.SYSTEM_CMD]))
        self.assertEqual(f_rd[:3], bytes([0xAA, 0x55, MsgId.PARAM_READ_REQ]))
        self.assertEqual(f_wr[:3], bytes([0xAA, 0x55, MsgId.PARAM_WRITE_REQ]))
        self.assertEqual(proto.stats.tx_frames, 4)

    def test_justfloat_protocol(self) -> None:
        jf = JustFloatProtocol(expected_channels=8)
        pkt = struct.pack("<3f", 1.5, -2.5, 3.25) + b"\x00\x00\x80\x7F"
        events = jf.feed(pkt[:5]) + jf.feed(pkt[5:])
        self.assertEqual(len(events), 1)
        ev = events[0]
        self.assertIsInstance(ev, TelemetryFrame)
        self.assertAlmostEqual(ev.channels[0], 1.5, places=5)
        self.assertAlmostEqual(ev.channels[1], -2.5, places=5)
        self.assertAlmostEqual(ev.channels[2], 3.25, places=5)
        self.assertEqual(len(ev.channels), 8)


if __name__ == "__main__":
    unittest.main()
