from __future__ import annotations

import math
import struct
import time

from .base import (
    AckFrame, BaseProtocol, ControlMode, MotorState, ParamResponse,
    SystemCommand, TelemetryFrame, TriggerEdge, ProtocolCapabilities,
)


class G491Protocol(BaseProtocol):
    """G491 与当前 F503 的原生寄存器协议；不虚构固件未提供的数据。"""

    name = "O30i G491 / F503（原生串口）"
    capabilities = ProtocolCapabilities(
        supported_modes=frozenset({ControlMode.DISABLED, ControlMode.POSITION, ControlMode.VELOCITY}),
        supports_save_flash=True, supports_zero_position=True, supports_clear_fault=True,
    )
    # 地址对应固件 Register；数值除以比例后才是界面物理单位。
    scales = {0x20: 1000, 0x40: 100, 0x41: 1_000_000, 0x42: 10_000}
    writable = {0x18, 0x19, 0x1A, 0x20, 0x21, 0x22, 0x25, 0x28, 0x29, 0x2F, 0x40, 0x41, 0x42}
    readable = writable | {0x16, 0x1B, 0x2A, 0x2B}

    def __init__(self, device_id: int = 3, active_ids: set[int] | None = None) -> None:
        super().__init__()
        self.device_id = device_id
        self.active_ids = active_ids
        self._buf = bytearray()
        self._origin = time.perf_counter()
        self._resume_current_ma: dict[int, int] = {}
        self.reply_keys: list[tuple[int, int | None]] = []
        self.reply_keys_with_id: list[tuple[int, int, int | None]] = []

    def reset(self) -> None:
        super().reset()
        self._buf.clear()
        self._origin = time.perf_counter()
        self._resume_current_ma.clear()
        self.reply_keys.clear()
        self.reply_keys_with_id.clear()

    def packet(self, cmd: int, data: bytes = b"", device_id: int | None = None) -> bytes:
        device_id = self.device_id if device_id is None else device_id
        if not isinstance(device_id, int) or not 1 <= device_id <= 255:
            raise ValueError("设备 ID 必须为 1～254；255 仅用于手别广播")
        if device_id == 255 and not (cmd == 0x32 and data in (bytes.fromhex("1A 00 00 00"), bytes.fromhex("1A 00 01 00"))):
            raise ValueError("广播只允许保存左右手")
        body = bytes((len(data) + 1, self.device_id if device_id is None else device_id, cmd)) + data
        frame = b"\x55\xaa" + body + bytes((sum(body) & 255,))
        self.stats.tx_frames += 1
        self.stats.tx_bytes += len(frame)
        return frame

    def encode_hand(self, hand: int, broadcast: bool = False) -> bytes:
        if hand not in (0, 1):
            raise ValueError("左右手只能设为 0 右手、1 左手")
        return self.packet(0x32, struct.pack("<HH", 0x1A, hand),
                           0xFF if broadcast else self.device_id)

    @staticmethod
    def is_broadcast_hand(frame: bytes) -> bool:
        return (len(frame) == 10 and frame[2:7] == bytes.fromhex("05 FF 32 1A 00")
                and frame[7] in (0, 1) and frame[8] == 0)

    def encode_status(self, device_id: int | None = None) -> bytes:
        return self.packet(0x30, device_id=device_id)

    def encode_control_target(self, mode: ControlMode, target: float, device_id: int | None = None) -> bytes:
        if mode == ControlMode.DISABLED:
            return self.encode_system_command(SystemCommand.ESTOP_DISABLE, device_id=device_id)
        if mode == ControlMode.VELOCITY:
            if not math.isfinite(target) or not -1800 <= target <= 1800 or target != round(target):
                raise ValueError("原生速度目标必须为 -1800～1800 的整数电机轴 rad/s。")
            return self.encode_param_write(0x28, target, device_id)
        if mode != ControlMode.POSITION:
            raise ValueError("当前固件串口仅接通位置与速度控制；电流和电压模式请使用 RTT / Ozone。")
        if not math.isfinite(target) or not -32768 <= target <= 32767 or target != round(target):
            raise ValueError("原生位置目标必须为 -32768～32767 的整数电机轴 rad。")
        return self.encode_param_write(0x29, target, device_id)

    def encode_system_command(self, cmd: SystemCommand, arg: int = 0, device_id: int | None = None) -> bytes:
        device_id = self.device_id if device_id is None else device_id
        if cmd == SystemCommand.ESTOP_DISABLE:
            return self.encode_param_write(0x20, 0, device_id)
        if cmd == SystemCommand.ENABLE:
            if device_id not in self._resume_current_ma:
                raise ValueError("尚未读取到有效运行限流；请先读取参数并显式设置非零电流上限。")
            return self.encode_param_write(0x20, self._resume_current_ma[device_id] / 1000, device_id)
        if cmd == SystemCommand.CLEAR_FAULT:
            return self.encode_param_write(0x2F, 0, device_id)
        if cmd == SystemCommand.SAVE_TO_FLASH:
            return self.packet(0x32, struct.pack("<Hh", 0x43, 1), device_id)
        raise ValueError("当前原生协议不支持该系统命令。")

    def encode_param_read(self, param_id: int, device_id: int | None = None) -> bytes:
        if param_id not in self.readable:
            raise ValueError(f"固件未适配寄存器 0x{param_id:02X}")
        return self.packet(0x31, struct.pack("<HB", param_id, 1), device_id)

    def encode_param_write(self, param_id: int, value: float, device_id: int | None = None) -> bytes:
        if param_id not in self.writable or not math.isfinite(value):
            raise ValueError("寄存器不可写或数值非法")
        scale = self.scales.get(param_id, 1)
        raw = round(value * scale)
        if abs(value * scale - raw) > 1e-6:
            raise ValueError(f"该参数的分辨率为 {1 / scale:g}")
        if param_id == 0x29:
            valid = -32768 <= raw <= 32767
        elif param_id == 0x28:
            valid = -1800 <= raw <= 1800
        elif param_id == 0x25:
            valid = raw in (0, 2)
        elif param_id == 0x20:
            valid = 0 <= raw <= 1000
        elif param_id == 0x22:
            valid = 0 <= raw <= 1800
        elif param_id in (0x18, 0x19, 0x1A):
            valid = raw in (0, 1)
        elif param_id in (0x40, 0x41, 0x42):
            valid = 0 <= raw <= 32767
        else:
            valid = 0 <= raw <= 65535
        if not valid:
            raise ValueError("参数超出当前固件范围")
        return self.packet(0x32, struct.pack("<HH", param_id, raw & 0xFFFF), device_id)

    def encode_trigger_arm(self, channel_index: int, edge: TriggerEdge,
                           threshold: float, sample_count: int = 512) -> bytes:
        raise ValueError("当前固件没有串口高速录波接口。")

    @staticmethod
    def request_key(frame: bytes) -> tuple[int, int | None]:
        cmd = frame[4]
        return cmd, None if cmd == 0x30 else struct.unpack_from("<H", frame, 5)[0]

    @staticmethod
    def request_key_with_id(frame: bytes) -> tuple[int, int, int | None]:
        return (frame[3], *G491Protocol.request_key(frame))

    def encode_zero_position(self, device_id: int | None = None) -> bytes:
        return self.encode_param_write(0x18, 1, device_id)

    def feed(self, data: bytes) -> list:
        self.stats.rx_bytes += len(data)
        self._buf.extend(data)
        self.reply_keys.clear()
        self.reply_keys_with_id.clear()
        events = []
        while self._buf:
            index = self._buf.find(b"\xaa\x55")
            if index < 0:
                keep = 1 if self._buf[-1] == 0xAA else 0
                self.stats.dropped_bytes += len(self._buf) - keep
                self._buf[:] = self._buf[-1:] if keep else b""
                break
            if index:
                self.stats.dropped_bytes += index
                del self._buf[:index]
            if len(self._buf) < 5:
                break
            length, device, cmd = self._buf[2:5]
            valid_length = (cmd in (0x30, 0x32) and length == 15) or (
                cmd == 0x31 and 5 <= length <= 69 and length % 2 == 1)
            if not valid_length:
                self.stats.dropped_bytes += 1
                del self._buf[0]
                continue
            total = length + 5
            if len(self._buf) < total:
                break
            frame = bytes(self._buf[:total])
            if sum(frame[2:-1]) & 255 != frame[-1]:
                self.stats.crc_errors += 1
                del self._buf[0]
                continue
            del self._buf[:total]
            if device not in (self.active_ids if self.active_ids is not None else {self.device_id}):
                self.stats.dropped_bytes += total
                continue
            self.stats.rx_frames += 1
            address = None if cmd == 0x30 else struct.unpack_from("<H", frame, 5)[0]
            self.reply_keys.append((cmd, address))
            self.reply_keys_with_id.append((device, cmd, address))
            if cmd == 0x31:
                for offset in range(7, total - 1, 2):
                    raw = struct.unpack_from("<H", frame, offset)[0]
                    pid = address + (offset - 7) // 2
                    if pid in (0x29, 0x2A) and raw >= 32768:
                        raw -= 65536
                    if pid == 0x20 and 0 < raw <= 1000:
                        self._resume_current_ma[device] = raw
                    events.append(ParamResponse(pid, raw / self.scales.get(pid, 1), device_id=device))
                continue
            # 状态帧只有位置、|Iq|、速度 rpm、兼容温度和部分故障位。
            pos_ref, pos_fb, iq_ma, rpm = struct.unpack_from("<hhhh", frame, 7)
            fault = frame[18]
            nan = float("nan")
            channels = (nan, abs(iq_ma) / 1000, nan, nan,
                        rpm * math.tau / 60, float(pos_ref), float(pos_fb), nan)
            events.append(TelemetryFrame(
                time.perf_counter() - self._origin,
                MotorState.FAULT if fault else MotorState.UNKNOWN,
                fault, nan, nan, channels, device_id=device,
            ))
            if cmd == 0x32:
                events.append(AckFrame(cmd, 0, device_id=device))
        return events
