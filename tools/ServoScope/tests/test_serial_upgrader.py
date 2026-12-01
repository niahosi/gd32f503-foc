"""USART1 高速 Boot 升级客户端（A5 5A，含单颗与多颗共享总线串行寻址）单元测试。"""
from __future__ import annotations

import struct

from servoscope.core.serial_upgrader import (
    BOOT_FAST_BEGIN,
    BOOT_FAST_DATA,
    BOOT_FAST_FINISH,
    BOOT_FAST_PING,
    BOOT_FAST_RESPONSE,
    FastSerialUpgrader,
    boot_crc32,
    crc16_ccitt,
    decode_fast_response,
    encode_fast_frame,
)


class FakeFastBootNode:
    """模拟单颗 F503 电机节点（支持按本机 ID 或 0xFF 过滤）。"""

    def __init__(self, device_id: int, drop_second_data_ack: bool = False) -> None:
        self.device_id = device_id
        self.in_boot = False
        self.expected_size = 0
        self.expected_crc = 0
        self.storage = bytearray()
        self.last_offset = -1
        self.drop_once = drop_second_data_ack
        self.data_packets = 0

    def handle(self, target_id: int, cmd: int, seq: int, payload: bytes) -> bytes | None:
        if target_id != self.device_id and target_id != 0xFF:
            return None
        if cmd == BOOT_FAST_PING:
            if not self.in_boot:
                self.in_boot = True
                reply = struct.pack("<BBB", 0, self.device_id, 1)
            else:
                reply = struct.pack("<BBBHI", 0, self.device_id, 2, 256, 0x00010002)
            return encode_fast_frame(cmd | BOOT_FAST_RESPONSE, seq, reply, target_id=self.device_id)
        if cmd == BOOT_FAST_BEGIN:
            self.expected_size, self.expected_crc = struct.unpack("<II", payload)
            self.storage.clear()
            self.last_offset = -1
            return encode_fast_frame(cmd | BOOT_FAST_RESPONSE, seq, b"\x00", target_id=self.device_id)
        if cmd == BOOT_FAST_DATA:
            offset = struct.unpack_from("<I", payload, 0)[0]
            chunk = payload[4:]
            self.data_packets += 1
            if offset != self.last_offset:
                assert offset == len(self.storage)
                self.storage.extend(chunk)
                self.last_offset = offset
            if self.drop_once and self.data_packets == 2:
                self.drop_once = False
                return None
            reply = struct.pack("<BI", 0, len(self.storage))
            return encode_fast_frame(cmd | BOOT_FAST_RESPONSE, seq, reply, target_id=self.device_id)
        if cmd == BOOT_FAST_FINISH:
            ok = len(self.storage) == self.expected_size and boot_crc32(bytes(self.storage)) == self.expected_crc
            return encode_fast_frame(
                cmd | BOOT_FAST_RESPONSE, seq, b"\x00" if ok else b"\x04", target_id=self.device_id
            )
        return None


class FakeSharedBusPort:
    """模拟多颗电机并联在同一条 USART1 共享总线上的半双工通道。"""

    def __init__(self, nodes: list[FakeFastBootNode]) -> None:
        self.nodes = nodes
        self.rx_queue = bytearray()

    def reset_input_buffer(self) -> None:
        self.rx_queue.clear()

    def read(self, size: int = 1) -> bytes:
        if not self.rx_queue:
            return b""
        out = bytes(self.rx_queue[:size])
        del self.rx_queue[:size]
        return out

    def write(self, data: bytes) -> int:
        parsed = decode_fast_response(data)
        assert parsed is not None
        target_id, cmd, seq, payload = parsed
        replies = [r for node in self.nodes if (r := node.handle(target_id, cmd, seq, payload)) is not None]
        # 同一时刻不能有两颗节点抢总线
        assert len(replies) <= 1
        if replies:
            self.rx_queue.extend(replies[0])
        return len(data)


def test_crc_and_frame_roundtrip() -> None:
    assert crc16_ccitt(b"123456789") == 0x29B1
    assert boot_crc32(b"") == 0x00000000
    assert boot_crc32(b"123456789") != 0
    raw = encode_fast_frame(BOOT_FAST_PING, 7, b"", target_id=11)
    assert decode_fast_response(raw) == (11, BOOT_FAST_PING, 7, b"")
    corrupted = bytearray(raw)
    corrupted[-1] ^= 0xFF
    assert decode_fast_response(bytes(corrupted)) is None


def test_fast_serial_upgrade_single_and_shared_bus_sequential() -> None:
    image = bytes((i * 37 + 11) & 0xFF for i in range(600))

    # 1) 单颗直连（0xFF 自动识别 + 丢 ACK 重传）
    single = FakeFastBootNode(device_id=99, drop_second_data_ack=True)
    single_bus = FakeSharedBusPort([single])
    stages: list[tuple[str, str]] = []
    upgrader = FastSerialUpgrader(stage=lambda step, state: stages.append((step, state)))
    res = upgrader.upgrade_stream(single_bus, image, target_id=0xFF, sleep_fn=lambda _s: None)
    assert res.success and res.device_id == 99 and bytes(single.storage) == image
    assert ("reboot", "done") in stages

    # 2) 三颗电机并联在同一条 USART1 总线上，按 ID 逐颗串行升级互不干扰
    nodes = [FakeFastBootNode(3), FakeFastBootNode(7, drop_second_data_ack=True), FakeFastBootNode(11)]
    shared_bus = FakeSharedBusPort(nodes)
    for tid in (3, 7, 11):
        r = upgrader.upgrade_stream(shared_bus, image, target_id=tid, sleep_fn=lambda _s: None)
        assert r.success and r.device_id == tid
    assert all(bytes(node.storage) == image for node in nodes)
