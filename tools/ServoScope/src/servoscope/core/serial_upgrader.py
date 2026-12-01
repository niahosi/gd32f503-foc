"""USART1 专用高速串口 Boot 升级客户端（A5 5A，256 B/包）。

与固件侧 firmware/boot/include/boot_protocol.h 及 boot_protocol.c 保持严格字节一致：
- 帧格式（全小端）：A5 5A | CMD(1B) | SEQ(1B) | LEN(2B) | PAYLOAD(0..260B) | CRC16_CCITT(2B)
- CRC16-CCITT：初值 0xFFFF，多项式 0x1021，覆盖 CMD 到 PAYLOAD 末尾。
- 支持从 App 运行态自动握手复位进 Boot、擦暂存区、256 B 分块幂等续传、CRC32 校验安装与自动重启。
"""
from __future__ import annotations

import struct
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Protocol

BOOT_FAST_HEADER = b"\xA5\x5A"
BOOT_FAST_PING = 0x01
BOOT_FAST_BEGIN = 0x02
BOOT_FAST_DATA = 0x03
BOOT_FAST_FINISH = 0x04
BOOT_FAST_RESPONSE = 0x80
BOOT_FAST_MAX_CHUNK = 256

STATUS_TEXT: dict[int, str] = {
    0: "成功",
    1: "帧长度错误",
    2: "升级状态非法",
    3: "写入偏移不连续",
    4: "Flash 擦写或 CRC 校验失败",
    5: "未知命令码",
}


class SerialLike(Protocol):
    """最小串口鸭子类型，便于真串口 pyserial 与单元测试内存通道共用。"""

    def write(self, data: bytes) -> int | None: ...
    def read(self, size: int = 1) -> bytes: ...
    def reset_input_buffer(self) -> None: ...


@dataclass(frozen=True)
class UpgradeResult:
    """单次 USART1 高速升级汇总结果。"""

    success: bool
    device_id: int
    boot_version: int
    image_size: int
    image_crc32: int
    elapsed_s: float
    speed_kbps: float
    message: str


def crc16_ccitt(data: bytes) -> int:
    """计算与固件 boot_fast_crc16 完全一致的 CRC16-CCITT（初值 0xFFFF，多项式 0x1021）。"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def boot_crc32(data: bytes) -> int:
    """计算与固件 firmware/boot/src/boot_crc.c 完全一致的 CRC32（多项式 0xEB31D82E）。"""
    crc = 0xFFFFFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc >> 1) ^ 0xEB31D82E) if (crc & 1) else (crc >> 1)
    return (crc ^ 0xFFFFFFFF) & 0xFFFFFFFF


def encode_fast_frame(cmd: int, seq: int, payload: bytes = b"", target_id: int = 0xFF) -> bytes:
    """打包一帧 A5 5A 高速升级请求：A5 5A | ID(1B) | CMD(1B) | SEQ(1B) | LEN(2B) | PAYLOAD | CRC16(2B)。"""
    body = struct.pack("<BBBH", target_id & 0xFF, cmd & 0xFF, seq & 0xFF, len(payload)) + payload
    crc = crc16_ccitt(body)
    return BOOT_FAST_HEADER + body + struct.pack("<H", crc)


def decode_fast_response(raw: bytes) -> tuple[int, int, int, bytes] | None:
    """校验并解析一帧 A5 5A 应答，返回 (device_id, cmd, seq, payload)。"""
    if len(raw) < 9 or raw[:2] != BOOT_FAST_HEADER:
        return None
    dev_id, cmd, seq, length = struct.unpack_from("<BBBH", raw, 2)
    if len(raw) != 9 + length:
        return None
    expected_crc = crc16_ccitt(raw[2 : 7 + length])
    actual_crc = struct.unpack_from("<H", raw, 7 + length)[0]
    if actual_crc != expected_crc:
        return None
    return dev_id, cmd, seq, raw[7 : 7 + length]


def default_app_bin() -> Path:
    """自动寻找默认 App .bin 固件路径（优先 Release，其次 Debug）。"""
    root = Path(__file__).resolve().parents[5]
    candidates = (
        root / "build" / "Release" / "O30i_GD32F503.bin",
        root / "build" / "Debug" / "O30i_GD32F503.bin",
        root / "固件输出" / "Release" / "通用程序_ID99" / "O30i_GD32F503.bin",
    )
    for path in candidates:
        if path.is_file():
            return path
    return candidates[0]


class FastSerialUpgrader:
    """基于 USART1 A5 5A 协议的高速固件升级执行器。"""

    def __init__(
        self,
        log: Callable[[str], None] | None = None,
        progress: Callable[[int, int, float], None] | None = None,
        stage: Callable[[str, str], None] | None = None,
    ) -> None:
        self._log = log or (lambda _msg: None)
        self._progress = progress or (lambda _done, _total, _kbps: None)
        self._stage = stage or (lambda _step, _state: None)
        self._cancelled = False
        self._seq = 0

    def cancel(self) -> None:
        self._cancelled = True

    def _next_seq(self) -> int:
        seq = self._seq
        self._seq = (self._seq + 1) & 0xFF
        return seq

    def _read_frame(self, port: SerialLike, timeout_s: float) -> tuple[int, int, int, bytes] | None:
        deadline = time.monotonic() + timeout_s
        buf = bytearray()
        while time.monotonic() < deadline and not self._cancelled:
            # 按当前串口已缓存字节数立即读取，避免固定 read(64) 在 14 字节应答上白等串口 timeout
            avail = int(getattr(port, "in_waiting", 0) or 0)
            chunk = port.read(min(64, avail) if avail > 0 else 1)
            if not chunk:
                continue
            buf.extend(chunk)
            while len(buf) >= 2:
                idx = buf.find(BOOT_FAST_HEADER)
                if idx < 0:
                    if buf[-1] == BOOT_FAST_HEADER[0]:
                        del buf[:-1]
                    else:
                        buf.clear()
                    break
                if idx > 0:
                    del buf[:idx]
                if len(buf) < 7:
                    break
                payload_len = struct.unpack_from("<H", buf, 5)[0]
                if payload_len > 260:
                    del buf[:2]
                    continue
                total = 9 + payload_len
                if len(buf) < total:
                    break
                frame = bytes(buf[:total])
                del buf[:total]
                parsed = decode_fast_response(frame)
                if parsed is not None:
                    return parsed
        return None

    def _transact(
        self,
        port: SerialLike,
        cmd: int,
        payload: bytes = b"",
        target_id: int = 0xFF,
        timeout_s: float = 0.5,
        retries: int = 3,
    ) -> bytes:
        seq = self._next_seq()
        frame = encode_fast_frame(cmd, seq, payload, target_id=target_id)
        expected_cmd = cmd | BOOT_FAST_RESPONSE
        for attempt in range(1, retries + 1):
            if self._cancelled:
                raise RuntimeError("升级已被用户中止")
            # DATA 正常连续传输时接收缓冲已由上一帧消费完，仅在非 DATA 阶段或重试时清缓冲，减少 Windows USB-TTL PurgeComm 开销
            if attempt > 1 or cmd != BOOT_FAST_DATA:
                port.reset_input_buffer()
            port.write(frame)
            reply = self._read_frame(port, timeout_s)
            if (
                reply is not None
                and (target_id == 0xFF or reply[0] == target_id)
                and reply[1] == expected_cmd
                and reply[2] == seq
            ):
                return reply[3]
            if attempt < retries:
                self._log(f"ID {target_id} 命令 0x{cmd:02X} 超时或校验异常，第 {attempt} 次重试…")
        raise TimeoutError(f"ID {target_id} 命令 0x{cmd:02X} 在 {retries} 次重试后仍无有效应答")

    def upgrade_stream(
        self,
        port: SerialLike,
        image_bytes: bytes,
        target_id: int = 0xFF,
        sleep_fn: Callable[[float], None] = time.sleep,
    ) -> UpgradeResult:
        """在已打开的串口通道上对单个目标（target_id 或 0xFF 单机广播）执行完整升级流程。"""
        if len(image_bytes) < 8:
            raise ValueError("固件文件过小，不是有效的应用程序镜像")

        t0 = time.monotonic()
        image_size = len(image_bytes)
        image_crc = boot_crc32(image_bytes)
        id_label = "自动(0xFF)" if target_id == 0xFF else f"ID {target_id}"
        self._log(f"目标 {id_label} · 固件 {image_size} 字节，CRC32 = 0x{image_crc:08X}")

        # 1. PING / ENTER Boot
        self._stage("enter", "active")
        device_id = 0
        boot_version = 0
        max_chunk = BOOT_FAST_MAX_CHUNK
        in_boot = False
        for _attempt in range(1, 16):
            if self._cancelled:
                raise RuntimeError("升级已被用户中止")
            try:
                reply = self._transact(port, BOOT_FAST_PING, b"", target_id=target_id, timeout_s=0.25, retries=1)
            except TimeoutError:
                sleep_fn(0.05)
                continue
            if len(reply) >= 3 and reply[0] == 0:
                device_id = reply[1]
                mode = reply[2]
                if mode == 1:
                    self._log(f"检测到运行态 App（ID={device_id}），已请求复位进入 Boot…")
                    sleep_fn(0.18)
                    continue
                if mode == 2 and len(reply) >= 9:
                    max_chunk, boot_version = struct.unpack_from("<HI", reply, 3)
                    max_chunk = max(1, min(max_chunk, BOOT_FAST_MAX_CHUNK))
                    in_boot = True
                    self._log(
                        f"已进入 Boot（ID={device_id}，版本=0x{boot_version:08X}，块大小={max_chunk} B）"
                    )
                    break
            sleep_fn(0.05)
        if not in_boot:
            self._stage("enter", "fail")
            raise TimeoutError(f"目标 {id_label} 未收到 USART1 Boot 握手应答；请确认接线（PA2/PA3 · 921600）与目标 ID")
        self._stage("enter", "done")
        # 锁定真实设备 ID 进行后续擦写，避免总线上其他节点误响应
        active_id = device_id if target_id == 0xFF else target_id

        # 2. BEGIN（擦暂存区）
        self._stage("erase", "active")
        self._log(f"ID {active_id} 正在擦除 Flash 暂存区…")
        begin_reply = self._transact(
            port,
            BOOT_FAST_BEGIN,
            struct.pack("<II", image_size, image_crc),
            target_id=active_id,
            timeout_s=3.0,
            retries=2,
        )
        if not begin_reply or begin_reply[0] != 0:
            code = begin_reply[0] if begin_reply else -1
            self._stage("erase", "fail")
            raise RuntimeError(f"暂存区准备失败：{STATUS_TEXT.get(code, f'错误码 {code}')}")
        self._stage("erase", "done")

        # 3. DATA（256 B/包 高速写入）
        self._stage("write", "active")
        offset = 0
        t_write = time.monotonic()
        while offset < image_size:
            chunk = image_bytes[offset : offset + max_chunk]
            data_reply = self._transact(
                port,
                BOOT_FAST_DATA,
                struct.pack("<I", offset) + chunk,
                target_id=active_id,
                timeout_s=0.6,
                retries=3,
            )
            if len(data_reply) < 5 or data_reply[0] != 0:
                code = data_reply[0] if data_reply else -1
                self._stage("write", "fail")
                raise RuntimeError(f"偏移 0x{offset:05X} 写入失败：{STATUS_TEXT.get(code, f'错误码 {code}')}")
            next_offset = struct.unpack_from("<I", data_reply, 1)[0]
            if next_offset != offset + len(chunk):
                self._stage("write", "fail")
                raise RuntimeError(f"设备返回偏移异常：期望 {offset + len(chunk)}，实际 {next_offset}")
            offset = next_offset
            dt = max(time.monotonic() - t_write, 1e-3)
            self._progress(offset, image_size, (offset / 1024.0) / dt)
        self._stage("write", "done")

        # 4. FINISH（CRC32 校验 + 安装到 App 区 + 自动重启）
        self._stage("verify", "active")
        self._log(f"ID {active_id} 传输完成，正在校验 CRC32 并安装到应用区…")
        finish_reply = self._transact(port, BOOT_FAST_FINISH, b"", target_id=active_id, timeout_s=4.0, retries=2)
        if not finish_reply or finish_reply[0] != 0:
            code = finish_reply[0] if finish_reply else -1
            self._stage("verify", "fail")
            raise RuntimeError(f"校验或安装失败：{STATUS_TEXT.get(code, f'错误码 {code}')}")
        self._stage("verify", "done")
        self._stage("reboot", "done")

        elapsed = max(time.monotonic() - t0, 1e-3)
        speed = (image_size / 1024.0) / elapsed
        msg = f"ID {device_id} 升级成功！耗时 {elapsed:.2f} s（均速 {speed:.1f} KB/s），已自动重启。"
        self._log(msg)
        return UpgradeResult(
            success=True,
            device_id=device_id,
            boot_version=boot_version,
            image_size=image_size,
            image_crc32=image_crc,
            elapsed_s=elapsed,
            speed_kbps=speed,
            message=msg,
        )

    def upgrade_file(
        self,
        port_name: str,
        baudrate: int,
        firmware_path: Path,
        target_ids: list[int] | None = None,
    ) -> list[UpgradeResult]:
        """打开真实串口，按 target_ids 顺序执行单颗或多颗串行升级（默认 [0xFF] 单颗直连）。"""
        import serial

        image_bytes = Path(firmware_path).read_bytes()
        ids = target_ids if target_ids else [0xFF]
        results: list[UpgradeResult] = []
        with serial.Serial(
            port=port_name,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.005,
            write_timeout=0.5,
        ) as ser:
            for idx, tid in enumerate(ids, start=1):
                if len(ids) > 1:
                    self._log(f"\n--- [{idx}/{len(ids)}] 开始升级 ID {tid} ---")
                results.append(self.upgrade_stream(ser, image_bytes, target_id=tid))
                if idx < len(ids):
                    time.sleep(0.15)
        return results
