from __future__ import annotations

import math
import struct
import time

from .base import (
    BaseProtocol,
    ControlMode,
    MotorState,
    ProtocolEvent,
    SystemCommand,
    TelemetryFrame,
    TriggerEdge,
)

JUSTFLOAT_TAIL = b"\x00\x00\x80\x7F"


class JustFloatProtocol(BaseProtocol):
    """VOFA+ JustFloat receive-compatible protocol.

    Frame layout: N * float32 (little-endian) + tail [0x00, 0x00, 0x80, 0x7F].
    Handy when your MCU already streams raw floats to VOFA+ and you want instant plotting.
    Control/param encoders return empty bytes unless you override them with your own commands.
    """

    name = "VOFA+ JustFloat (RX Stream)"

    def __init__(self, expected_channels: int = 8, sample_rate_hz: float | None = None) -> None:
        super().__init__()
        self.expected_channels = expected_channels
        self.sample_rate_hz = sample_rate_hz
        self._frame_index = 0
        self._buf = bytearray()
        self._t0 = time.perf_counter()

    @property
    def sample_rate_hz(self) -> float | None:
        return self._sample_rate_hz

    @sample_rate_hz.setter
    def sample_rate_hz(self, value: float | None) -> None:
        if value is not None and (not math.isfinite(value) or value < 0):
            raise ValueError("采样率必须是有限非负数，0 或 None 表示主机时间")
        self._sample_rate_hz = value if value else None
        self._frame_index = 0

    def reset(self) -> None:
        super().reset()
        self._buf.clear()
        self._frame_index = 0
        self._t0 = time.perf_counter()

    def feed(self, data: bytes) -> list[ProtocolEvent]:
        if not data:
            return []
        self.stats.rx_bytes += len(data)
        self._buf.extend(data)
        events: list[ProtocolEvent] = []

        while True:
            idx = self._buf.find(JUSTFLOAT_TAIL)
            if idx == -1:
                # Prevent unbounded buffer growth if wrong protocol selected
                if len(self._buf) > 4096:
                    self.stats.dropped_bytes += len(self._buf) - 16
                    del self._buf[:-16]
                break

            raw_floats = bytes(self._buf[:idx])
            del self._buf[: idx + 4]

            if len(raw_floats) == 0 or len(raw_floats) % 4 != 0:
                self.stats.dropped_bytes += len(raw_floats) + 4
                continue

            count = len(raw_floats) // 4
            vals = list(struct.unpack(f"<{count}f", raw_floats))
            # Pad or truncate to 8 channels for uniform scope display
            if len(vals) < self.expected_channels:
                vals.extend([0.0] * (self.expected_channels - len(vals)))
            elif len(vals) > self.expected_channels:
                vals = vals[: self.expected_channels]

            self.stats.rx_frames += 1
            events.append(
                TelemetryFrame(
                    timestamp_s=(self._frame_index / self.sample_rate_hz if self.sample_rate_hz is not None
                                 else time.perf_counter() - self._t0),
                    state=MotorState.CLOSED_LOOP,
                    fault=0,
                    vbus=vals[7] if len(vals) > 7 else 0.0,
                    temperature_c=0.0,
                    channels=tuple(vals),
                )
            )
            self._frame_index += 1
        return events

    def encode_control_target(self, mode: ControlMode, target: float) -> bytes:
        return b""

    def encode_system_command(self, cmd: SystemCommand, arg: int = 0) -> bytes:
        return b""

    def encode_param_read(self, param_id: int) -> bytes:
        return b""

    def encode_param_write(self, param_id: int, value: float) -> bytes:
        return b""

    def encode_trigger_arm(
        self,
        channel_index: int,
        edge: TriggerEdge,
        threshold: float,
        sample_count: int = 512,
    ) -> bytes:
        return b""
