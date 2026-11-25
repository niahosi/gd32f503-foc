from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Union


class ControlMode(IntEnum):
    DISABLED = 0
    OPEN_LOOP_VOLTAGE = 1
    TORQUE_IQ = 2
    VELOCITY = 3
    POSITION = 4


class MotorState(IntEnum):
    IDLE = 0
    CALIBRATING = 1
    CLOSED_LOOP = 2
    FAULT = 3
    UNKNOWN = 4  # 原生协议不提供运行状态。


class SystemCommand(IntEnum):
    ESTOP_DISABLE = 0x00
    ENABLE = 0x01
    CALIBRATE_MOTOR_ENCODER = 0x02
    CLEAR_FAULT = 0x03
    SAVE_TO_FLASH = 0x04
    TRIGGER_SCOPE_ARM = 0x05


class TriggerEdge(IntEnum):
    RISING = 0
    FALLING = 1


# Bitmask definitions for standard servo faults
FAULT_LABELS: dict[int, str] = {
    0x0001: "OVERVOLTAGE",
    0x0002: "UNDERVOLTAGE",
    0x0004: "OVERCURRENT",
    0x0008: "OVERTEMP",
    0x0010: "ENCODER_ERROR",
    0x0020: "WATCHDOG_TIMEOUT",
}


def decode_fault_bits(fault_mask: int) -> list[str]:
    if fault_mask == 0:
        return []
    labels = [name for bit, name in FAULT_LABELS.items() if fault_mask & bit]
    unknown = fault_mask & ~sum(FAULT_LABELS.keys())
    if unknown:
        labels.append(f"UNKNOWN(0x{unknown:04X})")
    return labels


@dataclass(slots=True)
class TelemetryFrame:
    timestamp_s: float
    state: MotorState
    fault: int
    vbus: float
    temperature_c: float
    channels: tuple[float, ...]
    device_id: int = 0


@dataclass(slots=True)
class ParamResponse:
    param_id: int
    value: float
    is_write_ack: bool = False
    ok: bool = True
    device_id: int = 0


@dataclass(slots=True)
class AckFrame:
    cmd_id: int
    status: int  # 0 = OK
    device_id: int = 0


@dataclass(slots=True)
class TriggerCaptureFrame:
    channel_index: int
    sample_rate_hz: float
    samples: list[float] = field(default_factory=list)


ProtocolEvent = Union[TelemetryFrame, ParamResponse, AckFrame, TriggerCaptureFrame]


@dataclass
class ProtocolStats:
    rx_frames: int = 0
    rx_bytes: int = 0
    crc_errors: int = 0
    dropped_bytes: int = 0
    tx_frames: int = 0
    tx_bytes: int = 0


@dataclass(frozen=True)
class ProtocolCapabilities:
    """固件实际提供的能力；新增协议应显式声明支持项。"""

    supported_modes: frozenset[ControlMode] = frozenset()
    supports_trigger_scope: bool = False
    supports_calibrate: bool = False
    supports_clear_fault: bool = False
    supports_save_flash: bool = False
    supports_zero_position: bool = False
    supports_vbus_temp: bool = False
    supports_signed_iq: bool = False
    supports_float_position: bool = False
    supports_param_id: bool = False
    supports_cogging_calib: bool = False
    supports_trajectory: bool = False


class BaseProtocol(ABC):
    """Abstract protocol interface.

    To adapt ServoScope to your own MCU firmware protocol later:
      1. Subclass BaseProtocol in `src/servoscope/protocol/`.
      2. Implement `feed(data)` to emit canonical ProtocolEvent instances.
      3. Implement the `encode_*` methods according to your MCU frame format.
      4. Register your class in `protocol/__init__.py`.
    """

    name: str = "base"
    capabilities = ProtocolCapabilities()

    def __init__(self) -> None:
        self.stats = ProtocolStats()

    def reset(self) -> None:
        """Reset internal parser state machine and stats."""
        self.stats = ProtocolStats()

    @abstractmethod
    def feed(self, data: bytes) -> list[ProtocolEvent]:
        """Feed raw incoming byte stream and return all complete decoded events."""

    @abstractmethod
    def encode_control_target(self, mode: ControlMode, target: float) -> bytes:
        """Encode control mode & target setpoint command."""

    @abstractmethod
    def encode_system_command(self, cmd: SystemCommand, arg: int = 0) -> bytes:
        """Encode system command (E-STOP, enable, calibrate, clear fault, save flash)."""

    @abstractmethod
    def encode_param_read(self, param_id: int) -> bytes:
        """Encode parameter read request."""

    @abstractmethod
    def encode_param_write(self, param_id: int, value: float) -> bytes:
        """Encode parameter write request."""

    @abstractmethod
    def encode_trigger_arm(
        self,
        channel_index: int,
        edge: TriggerEdge,
        threshold: float,
        sample_count: int = 512,
    ) -> bytes:
        """Encode high-speed single-shot trigger scope arm command."""

    def encode_zero_position(self, device_id: int | None = None) -> bytes:
        raise NotImplementedError("当前协议未提供机械记零")

    def encode_param_id_start(self) -> bytes:
        raise NotImplementedError("当前协议未提供参数辨识命令")

    def encode_cogging_calib(self) -> bytes:
        raise NotImplementedError("当前协议未提供齿槽校准命令")

    def encode_trajectory_move(self, target_pos: float, max_vel: float, max_accel: float) -> bytes:
        raise NotImplementedError("当前协议未提供轨迹命令")
