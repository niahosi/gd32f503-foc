from __future__ import annotations

import math
import struct
import threading
import time

import pytest

from servoscope.protocol import ControlMode, MotorState, ParamResponse, SystemCommand, TelemetryFrame
from servoscope.protocol.g491 import G491Protocol
from servoscope.core import ServoController, ParamManager
from servoscope.core.param_manager import default_config_path
from servoscope.transport.base import BaseTransport


def reply(cmd, data=b"", device=3):
    body = bytes((len(data) + 1, device, cmd)) + data
    return b"\xaa\x55" + body + bytes((sum(body) & 255,))


def status(cmd=0x30, address=0, fault=0):
    return reply(cmd, struct.pack("<HhhhhhBB", address, -5, -6, 123, -955, 0, 0, fault))


def test_request_golden_bytes():
    p = G491Protocol()
    assert p.encode_hand(1, True) == bytes.fromhex("55 AA 05 FF 32 1A 00 01 00 51")
    assert p.encode_hand(0, True) == bytes.fromhex("55 AA 05 FF 32 1A 00 00 00 50")
    assert p.encode_hand(1, False)[3] == 3
    assert p.encode_status() == bytes.fromhex("55 AA 01 03 30 34")
    assert p.encode_control_target(ControlMode.POSITION, -5) == bytes.fromhex("55 AA 05 03 32 29 00 FB FF 5D")
    assert p.encode_param_read(0x41) == bytes.fromhex("55 AA 04 03 31 41 00 01 7A")
    assert p.encode_param_write(0x41, .004)[7:9] == struct.pack("<H", 4000)
    assert p.encode_param_write(0x42, .5)[7:9] == struct.pack("<H", 5000)
    assert p.encode_control_target(ControlMode.VELOCITY, -200)[5:9] == struct.pack("<Hh", 0x28, -200)
    assert p.encode_system_command(SystemCommand.CLEAR_FAULT)[5:9] == struct.pack("<HH", 0x2F, 0)
    for mode in (ControlMode.OPEN_LOOP_VOLTAGE, ControlMode.TORQUE_IQ):
        with pytest.raises(ValueError): p.encode_control_target(mode, 1)
    for target in (.1, 32768, -32769, float("nan")):
        with pytest.raises(ValueError): p.encode_control_target(ControlMode.POSITION, target)
    for address, value in ((0x41, .04), (0x42, 4), (0x20, 1.1), (0x22, 1801), (0x40, -.1), (0x1A, 2)):
        with pytest.raises(ValueError): p.encode_param_write(address, value)
    with pytest.raises(ValueError): p.encode_system_command(SystemCommand.CALIBRATE_MOTOR_ENCODER)


def test_split_noise_checksum_id_and_telemetry():
    p = G491Protocol()
    good = status(fault=8)
    broken = bytearray(good); broken[-1] ^= 1
    events = []
    for byte in b"noise" + bytes(broken) + status()[:-1] + good + good:
        events.extend(p.feed(bytes((byte,))))
    frames = [e for e in events if isinstance(e, TelemetryFrame)]
    assert len(frames) == 2
    f = frames[0]
    assert f.state == MotorState.FAULT and f.fault == 8
    assert f.channels[5:7] == (-5, -6)
    assert f.channels[1] == .123
    assert abs(f.channels[4] + 100.007366139) < 1e-6
    assert math.isnan(f.channels[0]) and math.isnan(f.vbus)
    assert p.stats.crc_errors >= 1
    assert G491Protocol(7).feed(good) == []


def test_register_decode_and_stop_restore():
    p = G491Protocol()
    events = p.feed(reply(0x31, struct.pack("<HHH", 0x41, 4000, 5000)))
    assert [(e.param_id, e.value) for e in events] == [(0x41, .004), (0x42, .5)]
    with pytest.raises(ValueError): p.encode_system_command(SystemCommand.ENABLE)
    p.feed(reply(0x31, struct.pack("<HH", 0x20, 200)))
    assert struct.unpack_from("<H", p.encode_system_command(SystemCommand.ESTOP_DISABLE), 7)[0] == 0
    p.feed(reply(0x31, struct.pack("<HH", 0x20, 0)))
    assert struct.unpack_from("<H", p.encode_system_command(SystemCommand.ENABLE), 7)[0] == 200
    p.reset()
    with pytest.raises(ValueError): p.encode_system_command(SystemCommand.ENABLE)


class NativeDevice(BaseTransport):
    """独立寄存器设备模拟，验证应答驱动队列；不模拟真实电机性能。"""
    def __init__(self):
        super().__init__()
        self.connected = False
        self.registers = {0x20: 200, 0x29: 0, 0x41: 2500}
        self.requests = []

    @property
    def is_connected(self): return self.connected
    def connect(self): self.connected = True
    def disconnect(self): self.connected = False
    def send(self, data):
        assert data[:2] == b"\x55\xaa"
        assert sum(data[2:-1]) & 255 == data[-1]
        assert len(data) == data[2] + 5
        self.requests.append(data)
        if data[3] == 255:
            assert G491Protocol.is_broadcast_hand(data)
            self.registers[0x1A] = struct.unpack_from("<H", data, 7)[0]
            return
        cmd = data[4]
        if cmd == 0x30:
            result = status()
        else:
            address = struct.unpack_from("<H", data, 5)[0]
            if cmd == 0x32:
                self.registers[address] = struct.unpack_from("<H", data, 7)[0]
                result = status(cmd, address)
            else:
                result = reply(cmd, struct.pack("<HH", address, self.registers.get(address, 0)))
        self._rx_callback(result[:3]); self._rx_callback(result[3:])


def test_controller_native_transactions(monkeypatch):
    import servoscope.core.controller as module
    device = NativeDevice()
    monkeypatch.setattr(module, "SerialTransport", lambda **kw: device)
    ctrl = ServoController(ParamManager(default_config_path().with_name("o30i.yaml")))
    ctrl.set_protocol("g491")
    try:
        ctrl.connect_serial("TEST", 921600)
        ctrl.write_param(0x41, .004)
        ctrl.set_control_target(ControlMode.POSITION, 5)
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            updates = ctrl.drain_param_updates()
            if any(e.param_id == 0x41 and e.value == .004 for e in updates): break
            time.sleep(.01)
        else: pytest.fail("增益写入后应读取实际设备值")
        ctrl.estop()
        deadline = time.monotonic() + 1
        while device.registers[0x20] != 0 and time.monotonic() < deadline: time.sleep(.01)
        assert device.registers[0x20] == 0
        ctrl.enable_motor()
        deadline = time.monotonic() + 1
        while device.registers[0x20] != 200 and time.monotonic() < deadline: time.sleep(.01)
        assert device.registers[0x20] == 200
        assert ctrl.get_snapshot().stats.rx_frames > 0
        ctrl.write_param(0x1A, 1)
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline and ctrl._hand_requested is not None: time.sleep(.01)
        assert device.registers[0x1A] == 1 and ctrl.get_snapshot().hand_restart_required
        assert ctrl._hand_requested is None
        before = len([r for r in device.requests if G491Protocol.request_key(r) == (0x32, 0x29)])
        ctrl.set_control_target(ControlMode.POSITION, 25)
        time.sleep(.05)
        assert before == len([r for r in device.requests if G491Protocol.request_key(r) == (0x32, 0x29)])
        with pytest.raises(ValueError): ctrl.send_raw(b"bad")
    finally:
        ctrl.disconnect()
    assert ctrl._native_thread is None


def test_broadcast_has_no_ack_wait_or_automatic_poll(monkeypatch):
    import servoscope.core.controller as module
    device = NativeDevice()
    monkeypatch.setattr(module, "SerialTransport", lambda **kw: device)
    ctrl = ServoController(ParamManager(default_config_path().with_name("o30i.yaml")))
    ctrl.set_protocol("g491")
    try:
        ctrl.connect_serial("TEST", 921600)
        ctrl.set_hand(1, broadcast=True)
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline and not ctrl._native_poll_paused: time.sleep(.01)
        assert ctrl._native_poll_paused and ctrl.get_snapshot().hand_broadcast
        assert device.registers[0x1A] == 1
        count = len(device.requests)
        time.sleep(.4)
        assert len(device.requests) == count
        assert sum(G491Protocol.is_broadcast_hand(r) for r in device.requests) == 1
        assert not any("超时" in text for _, text in ctrl.drain_logs())
        with pytest.raises(ValueError): ctrl.send_raw(ctrl.protocol.packet(0x30, device_id=255))
    finally:
        ctrl.disconnect()
