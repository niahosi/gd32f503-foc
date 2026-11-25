from .base import (
    AckFrame,
    BaseProtocol,
    ControlMode,
    MotorState,
    ParamResponse,
    ProtocolEvent,
    ProtocolStats,
    ProtocolCapabilities,
    SystemCommand,
    TelemetryFrame,
    TriggerCaptureFrame,
    TriggerEdge,
    decode_fault_bits,
)
from .crc import crc16_modbus
from .default_binary import DefaultBinaryProtocol, MsgId
from .justfloat import JustFloatProtocol
from .g491 import G491Protocol
from .f503_rtt import F503RttProtocol

# Registry shown in UI protocol dropdown. Add your custom MCU protocol here!
PROTOCOL_REGISTRY: dict[str, type[BaseProtocol]] = {
    "g491": G491Protocol,
    "f503_rtt": F503RttProtocol,
    "default_binary": DefaultBinaryProtocol,
    "justfloat": JustFloatProtocol,
}

__all__ = [
    "AckFrame",
    "BaseProtocol",
    "ControlMode",
    "DefaultBinaryProtocol",
    "JustFloatProtocol",
    "MotorState",
    "MsgId",
    "PROTOCOL_REGISTRY",
    "ParamResponse",
    "ProtocolEvent",
    "ProtocolStats",
    "ProtocolCapabilities",
    "SystemCommand",
    "TelemetryFrame",
    "TriggerCaptureFrame",
    "TriggerEdge",
    "crc16_modbus",
    "decode_fault_bits",
]
