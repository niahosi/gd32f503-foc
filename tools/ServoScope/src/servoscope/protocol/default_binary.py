from __future__ import annotations

import struct
from enum import IntEnum

from .base import (
    ProtocolCapabilities,
    AckFrame,
    BaseProtocol,
    ControlMode,
    MotorState,
    ParamResponse,
    ProtocolEvent,
    SystemCommand,
    TelemetryFrame,
    TriggerCaptureFrame,
    TriggerEdge,
)
from .crc import crc16_modbus


class MsgId(IntEnum):
    SET_TARGET = 0x01
    SYSTEM_CMD = 0x02
    ACK = 0x03
    PARAM_READ_REQ = 0x10
    PARAM_READ_RESP = 0x11
    PARAM_WRITE_REQ = 0x12
    PARAM_WRITE_RESP = 0x13
    TELEMETRY = 0x20
    TELEMETRY_HS = 0x23
    TRIGGER_ARM_REQ = 0x21
    TRIGGER_CHUNK = 0x22


HEADER = b"\xAA\x55"
MAX_PAYLOAD_LEN = 240


class DefaultBinaryProtocol(BaseProtocol):
    """Default ServoScope little-endian binary protocol.

    Frame layout:
      [0xAA, 0x55] (2B) | msg_id (1B) | length (1B) | payload (N B) | crc16 (2B, LE)
    CRC16-Modbus covers: msg_id + length + payload.
    """

    name = "DefaultBinary (0xAA55 + CRC16)"
    capabilities = ProtocolCapabilities(
        supported_modes=frozenset(ControlMode), supports_trigger_scope=True,
        supports_calibrate=True, supports_clear_fault=True, supports_save_flash=True,
        supports_vbus_temp=True, supports_signed_iq=True, supports_float_position=True,
    )


    def __init__(self) -> None:
        super().__init__()
        self._buf = bytearray()
        self._hs_last_timestamp: int | None = None
        self._hs_wrap_offset = 0
        # Reassembly buffer for chunked high-speed trigger scope transfer
        self._trig_expected_total = 0
        self._trig_channel = 0
        self._trig_rate_hz = 20000.0
        self._trig_chunks: dict[int, list[float]] = {}

    def reset(self) -> None:
        super().reset()
        self._buf.clear()
        self._hs_last_timestamp = None
        self._hs_wrap_offset = 0
        self._trig_chunks.clear()
        self._trig_expected_total = 0

    @staticmethod
    def pack_frame(msg_id: int, payload: bytes) -> bytes:
        if len(payload) > MAX_PAYLOAD_LEN:
            raise ValueError(f"Payload too large: {len(payload)} > {MAX_PAYLOAD_LEN}")
        body = struct.pack("<BB", msg_id & 0xFF, len(payload)) + payload
        crc = crc16_modbus(body)
        return HEADER + body + struct.pack("<H", crc)

    def _track_tx(self, frame: bytes) -> bytes:
        self.stats.tx_frames += 1
        self.stats.tx_bytes += len(frame)
        return frame

    # ------------------------------------------------------------------
    # Encoders (Host -> MCU)
    # ------------------------------------------------------------------
    def encode_control_target(self, mode: ControlMode, target: float) -> bytes:
        payload = struct.pack("<Bf", int(mode), float(target))
        return self._track_tx(self.pack_frame(MsgId.SET_TARGET, payload))

    def encode_system_command(self, cmd: SystemCommand, arg: int = 0) -> bytes:
        payload = struct.pack("<BH", int(cmd), arg & 0xFFFF)
        return self._track_tx(self.pack_frame(MsgId.SYSTEM_CMD, payload))

    def encode_param_read(self, param_id: int) -> bytes:
        payload = struct.pack("<H", param_id & 0xFFFF)
        return self._track_tx(self.pack_frame(MsgId.PARAM_READ_REQ, payload))

    def encode_param_write(self, param_id: int, value: float) -> bytes:
        payload = struct.pack("<Hf", param_id & 0xFFFF, float(value))
        return self._track_tx(self.pack_frame(MsgId.PARAM_WRITE_REQ, payload))

    def encode_trigger_arm(
        self,
        channel_index: int,
        edge: TriggerEdge,
        threshold: float,
        sample_count: int = 512,
    ) -> bytes:
        payload = struct.pack(
            "<BBfH",
            channel_index & 0xFF,
            int(edge) & 0xFF,
            float(threshold),
            sample_count & 0xFFFF,
        )
        return self._track_tx(self.pack_frame(MsgId.TRIGGER_ARM_REQ, payload))

    # ------------------------------------------------------------------
    # Static payload builders (also used by MockMotorTransport & tests)
    # ------------------------------------------------------------------
    @classmethod
    def encode_telemetry(
        cls,
        timestamp_ms: int,
        state: MotorState,
        fault: int,
        temperature_c: float,
        channels: tuple[float, ...],
    ) -> bytes:
        if len(channels) != 8:
            raise ValueError("Default telemetry frame expects exactly 8 float32 channels")
        payload = struct.pack(
            "<IBHf8f",
            timestamp_ms & 0xFFFFFFFF,
            int(state) & 0xFF,
            fault & 0xFFFF,
            float(temperature_c),
            *channels,
        )
        return cls.pack_frame(MsgId.TELEMETRY, payload)

    @classmethod
    def encode_telemetry_hs(cls, timestamp_us: int, state: MotorState, fault: int,
                            temperature_c: float, channels: tuple[float, ...]) -> bytes:
        """0x23 使用 uint32 微秒计时，其余载荷字段与原 0x20 保持相同。"""
        if len(channels) != 8:
            raise ValueError("高速遥测需要恰好 8 个 float32 通道")
        payload = struct.pack("<IBHf8f", timestamp_us & 0xFFFFFFFF, int(state) & 255,
                              fault & 65535, float(temperature_c), *channels)
        return cls.pack_frame(MsgId.TELEMETRY_HS, payload)

    @classmethod
    def encode_param_response(
        cls, param_id: int, value: float, is_write_ack: bool = False, ok: bool = True
    ) -> bytes:
        msg_id = MsgId.PARAM_WRITE_RESP if is_write_ack else MsgId.PARAM_READ_RESP
        payload = struct.pack("<HfB", param_id & 0xFFFF, float(value), 1 if ok else 0)
        return cls.pack_frame(msg_id, payload)

    @classmethod
    def encode_ack(cls, cmd_id: int, status: int = 0) -> bytes:
        payload = struct.pack("<BB", cmd_id & 0xFF, status & 0xFF)
        return cls.pack_frame(MsgId.ACK, payload)

    @classmethod
    def encode_trigger_chunks(
        cls,
        channel_index: int,
        sample_rate_hz: float,
        samples: list[float],
        chunk_samples: int = 40,
    ) -> list[bytes]:
        frames: list[bytes] = []
        total = len(samples)
        for offset in range(0, total, chunk_samples):
            part = samples[offset : offset + chunk_samples]
            header = struct.pack(
                "<BHHf",
                channel_index & 0xFF,
                total & 0xFFFF,
                offset & 0xFFFF,
                float(sample_rate_hz),
            )
            body = header + struct.pack(f"<{len(part)}f", *part)
            frames.append(cls.pack_frame(MsgId.TRIGGER_CHUNK, body))
        return frames

    # ------------------------------------------------------------------
    # Streaming Parser (MCU -> Host)
    # ------------------------------------------------------------------
    def feed(self, data: bytes) -> list[ProtocolEvent]:
        if not data:
            return []
        self.stats.rx_bytes += len(data)
        self._buf.extend(data)
        events: list[ProtocolEvent] = []

        while True:
            # 1. Synchronize to header 0xAA 0x55
            idx = self._buf.find(HEADER)
            if idx == -1:
                # Keep trailing 0xAA in case header splits across reads
                if self._buf and self._buf[-1] == HEADER[0]:
                    dropped = len(self._buf) - 1
                    self.stats.dropped_bytes += dropped
                    del self._buf[:-1]
                else:
                    self.stats.dropped_bytes += len(self._buf)
                    self._buf.clear()
                break

            if idx > 0:
                self.stats.dropped_bytes += idx
                del self._buf[:idx]

            # Need at least header(2) + msg_id(1) + len(1) + crc(2) = 6 bytes
            if len(self._buf) < 6:
                break

            msg_id = self._buf[2]
            payload_len = self._buf[3]
            if payload_len > MAX_PAYLOAD_LEN:
                # False header sync; skip first byte and resync
                self.stats.dropped_bytes += 1
                del self._buf[:1]
                continue

            total_len = 4 + payload_len + 2
            if len(self._buf) < total_len:
                # Wait for remaining bytes (split packet)
                break

            frame_body = self._buf[2 : 4 + payload_len]
            rx_crc = struct.unpack_from("<H", self._buf, 4 + payload_len)[0]
            calc_crc = crc16_modbus(frame_body)

            if rx_crc != calc_crc:
                self.stats.crc_errors += 1
                self.stats.dropped_bytes += 1
                # Advance by 1 byte in case 0xAA 0x55 appeared inside noise/data
                del self._buf[:1]
                continue

            payload = bytes(self._buf[4 : 4 + payload_len])
            del self._buf[:total_len]
            self.stats.rx_frames += 1

            ev = self._decode_payload(msg_id, payload)
            if ev is not None:
                events.append(ev)

        return events

    def _decode_payload(self, msg_id: int, payload: bytes) -> ProtocolEvent | None:
        if msg_id in (MsgId.TELEMETRY, MsgId.TELEMETRY_HS) and len(payload) == 43:
            ts_ms, state_raw, fault, temp_c, *ch = struct.unpack("<IBHf8f", payload)
            if msg_id == MsgId.TELEMETRY_HS:
                # uint32 微秒约 71.6 分钟回绕，连接内展开计数以维持长时间采集单调性。
                if self._hs_last_timestamp is not None and self._hs_last_timestamp - ts_ms > 0x80000000:
                    self._hs_wrap_offset += 1 << 32
                self._hs_last_timestamp = ts_ms
                timestamp_s = (ts_ms + self._hs_wrap_offset) * 1e-6
            else:
                timestamp_s = ts_ms * 1e-3
            try:
                state = MotorState(state_raw)
            except ValueError:
                state = MotorState.FAULT
            return TelemetryFrame(
                timestamp_s=timestamp_s,
                state=state,
                fault=fault,
                vbus=ch[7],
                temperature_c=temp_c,
                channels=tuple(ch),
            )

        if msg_id in (MsgId.PARAM_READ_RESP, MsgId.PARAM_WRITE_RESP) and len(payload) == 7:
            param_id, value, ok_flag = struct.unpack("<HfB", payload)
            return ParamResponse(
                param_id=param_id,
                value=value,
                is_write_ack=(msg_id == MsgId.PARAM_WRITE_RESP),
                ok=bool(ok_flag),
            )

        if msg_id == MsgId.ACK and len(payload) == 2:
            cmd_id, status = struct.unpack("<BB", payload)
            return AckFrame(cmd_id=cmd_id, status=status)

        if msg_id == MsgId.TRIGGER_CHUNK and len(payload) >= 9:
            ch_idx, total, offset, rate_hz = struct.unpack_from("<BHHf", payload, 0)
            n_floats = (len(payload) - 9) // 4
            if n_floats <= 0:
                return None
            values = list(struct.unpack_from(f"<{n_floats}f", payload, 9))
            if offset == 0:
                self._trig_chunks.clear()
                self._trig_expected_total = total
                self._trig_channel = ch_idx
                self._trig_rate_hz = rate_hz
            self._trig_chunks[offset] = values
            collected = sum(len(v) for v in self._trig_chunks.values())
            if self._trig_expected_total > 0 and collected >= self._trig_expected_total:
                assembled: list[float] = []
                for k in sorted(self._trig_chunks.keys()):
                    assembled.extend(self._trig_chunks[k])
                assembled = assembled[: self._trig_expected_total]
                self._trig_chunks.clear()
                return TriggerCaptureFrame(
                    channel_index=self._trig_channel,
                    sample_rate_hz=self._trig_rate_hz,
                    samples=assembled,
                )

        return None
