"""F503 单轴 RTT 调试协议；仅声明当前固件实际实现的控制和遥测能力。"""
from __future__ import annotations
import math
import struct
from .default_binary import DefaultBinaryProtocol
from .base import ControlMode, ProtocolCapabilities


class F503RttProtocol(DefaultBinaryProtocol):
    name = "F503 单轴 RTT 调试"
    capabilities = ProtocolCapabilities(
        supported_modes=frozenset((ControlMode.DISABLED, ControlMode.TORQUE_IQ,
                                   ControlMode.VELOCITY, ControlMode.POSITION)),
        supports_calibrate=True, supports_clear_fault=True, supports_save_flash=True,
        supports_zero_position=True, supports_vbus_temp=True, supports_signed_iq=True,
        supports_float_position=True,
    )

    def _decode_payload(self, msg_id, payload):
        if msg_id == 0x24 and len(payload) == 75:
            event = super()._decode_payload(0x23, payload[:43])
            event.channels = tuple(struct.unpack_from('<16f', payload, 11))
            return event
        event = super()._decode_payload(msg_id, payload)
        # 兼容早期8通道RTT帧；缺少的诊断量明确留空。
        from .base import TelemetryFrame
        if isinstance(event, TelemetryFrame):
            event.channels = event.channels + (float('nan'),) * (16-len(event.channels))
        return event

    def encode_control_target(self, mode, target):
        mode = ControlMode(mode)
        if mode not in self.capabilities.supported_modes or not math.isfinite(target):
            raise ValueError("F503 RTT 只支持停机、电流、速度和位置模式，目标必须为有限数")
        limit = {ControlMode.TORQUE_IQ: 1., ControlMode.VELOCITY: 1800.,
                 ControlMode.POSITION: 1000000.}.get(mode, 0.)
        if mode != ControlMode.DISABLED and abs(target) > limit:
            raise ValueError(f"目标超过固件允许的 ±{limit:g} 范围")
        return super().encode_control_target(mode, target)

    def encode_heartbeat(self):
        return self._track_tx(self.pack_frame(4, b""))

    def encode_zero_position(self, device_id=None):
        return self._track_tx(self.pack_frame(2, struct.pack("<BH", 6, 0)))

    def encode_trigger_arm(self, *args, **kwargs):
        raise NotImplementedError("当前 F503 使用连续 RTT 采样，暂未提供单次触发录波")
