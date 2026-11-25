"""验证真实 ID 路由、限流隔离、广播限制与扩展能力。"""
import math
import struct
from dataclasses import FrozenInstanceError
import pytest
from servoscope.protocol import AckFrame, ParamResponse, TelemetryFrame, ControlMode, SystemCommand, ProtocolCapabilities
from servoscope.protocol.g491 import G491Protocol


def reply(device, cmd, payload):
    body = bytes((len(payload) + 1, device, cmd)) + payload
    return b"\xaa\x55" + body + bytes((sum(body) & 255,))


def status(device, cmd=0x30, address=0):
    return reply(device, cmd, struct.pack("<HhhhhhBB", address, device, -device, 200, 60, 0, 0, 0))


def test_interleaved_ids_and_compatibility():
    p = G491Protocol(99, {3, 7, 11})
    raw = status(3) + reply(7, 0x31, struct.pack("<HH", 0x20, 350)) + status(11, 0x32, 0x29) + status(99)
    events = []
    for offset in range(0, len(raw), 3):
        events += p.feed(raw[offset:offset + 3])
    assert [e.device_id for e in events] == [3, 7, 11, 11]
    assert isinstance(events[2], TelemetryFrame) and isinstance(events[3], AckFrame)
    assert events[0].channels[5:7] == (3, -3)
    assert math.isnan(events[0].channels[3]) and math.isnan(events[0].temperature_c)
    p.feed(status(3) + status(11, 0x32, 0x29))
    assert p.reply_keys_with_id == [(3, 0x30, None), (11, 0x32, 0x29)]
    assert p.reply_keys == [(0x30, None), (0x32, 0x29)]
    assert G491Protocol(7).feed(status(3)) == []
    assert ParamResponse(1, 2).device_id == 0
    assert AckFrame(1, 0).device_id == 0


def test_current_restore_is_per_id_and_only_valid_readback():
    p = G491Protocol(3, {3, 7, 11})
    for device, current in ((3, 200), (7, 600), (11, 65535)):
        p.feed(reply(device, 0x31, struct.pack("<HH", 0x20, current)))
    p.feed(reply(3, 0x31, struct.pack("<HH", 0x20, 0)))
    for device, expected in ((3, 200), (7, 600)):
        frame = p.encode_system_command(SystemCommand.ENABLE, device_id=device)
        assert frame[3] == device and struct.unpack_from("<H", frame, 7)[0] == expected
    with pytest.raises(ValueError):
        p.encode_system_command(SystemCommand.ENABLE, device_id=11)
    p.reset()
    assert p._resume_current_ma == {}


def test_keys_zero_and_illegal_broadcast():
    p = G491Protocol(3)
    frame = p.encode_zero_position(7)
    assert frame == bytes.fromhex("55 AA 05 07 32 18 00 01 00 57")
    assert p.request_key(frame) == (0x32, 0x18)
    assert p.request_key_with_id(frame) == (7, 0x32, 0x18)
    for operation in (lambda: p.encode_status(255), lambda: p.encode_param_read(0x1A, 255),
                      lambda: p.encode_control_target(ControlMode.POSITION, 5, 255),
                      lambda: p.encode_param_write(0x20, 0, 255)):
        with pytest.raises(ValueError):
            operation()
    assert p.is_broadcast_hand(p.encode_hand(1, True))
    assert p.capabilities.supports_zero_position
    assert not p.capabilities.supports_signed_iq
    with pytest.raises(FrozenInstanceError):
        ProtocolCapabilities().supports_trigger_scope = True
