"""通过原生协议虚拟总线验证多轴调度、故障退避和停机优先级。"""
import time
import struct
from collections import Counter
import pytest
from servoscope.core import ServoController, ParamManager
from servoscope.core.param_manager import default_config_path
from servoscope.protocol import ControlMode
from servoscope.protocol.g491 import G491Protocol

IDS = [3, 7, 11, 15, 19]


def wait_until(condition, timeout=2):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return
        time.sleep(.005)
    pytest.fail("等待条件超时")


@pytest.fixture
def bus():
    ctrl = ServoController(ParamManager(default_config_path().with_name("o30i.yaml")))
    ctrl.connect_mock(active_ids=IDS, native=True, add_noise=False)
    wait_until(lambda: all(ctrl.get_snapshot(i).online for i in IDS))
    yield ctrl
    ctrl.disconnect()


def test_all_axes_isolated_fair_and_dynamic(bus):
    wait_until(lambda: all(bus.axes[i].ring_buffer.size >= 10 for i in IDS))
    buffers = [bus.axes[i].ring_buffer for i in IDS]
    assert len({id(b) for b in buffers}) == 5
    bus.set_focused_axis(11)
    assert bus.device_id == 11 and bus.ring_buffer is bus.axes[11].ring_buffer
    assert bus.param_manager is bus.axes[11].param_manager
    bus.add_axis(99)
    bus.set_axis_enabled(99, False)
    bus.remove_axis(99)
    assert bus.get_active_ids() == IDS
    for bad in (0, 255, -1, 1.5, True):
        with pytest.raises(ValueError):
            bus.add_axis(bad)
    counts = Counter(f[3] for f in bus.transport.requests if f[4] == 0x30)
    assert min(counts[i] for i in IDS) >= 10
    assert max(counts.values()) - min(counts.values()) <= 2


def test_target_slots_piggyback_and_validation(bus):
    # 持有总线锁期间连续覆盖，同一轴只发送最后目标。
    with bus._bus_lock:
        start = len(bus.transport.requests)
        for value in range(1, 31):
            bus.set_multi_targets({3: value, 7: -value})
    wait_until(lambda: bus.get_snapshot(3).latest_channels[5] == 30 and bus.get_snapshot(7).latest_channels[5] == -30)
    writes = [f for f in bus.transport.requests[start:] if G491Protocol.request_key(f) == (0x32, 0x29)]
    assert len(writes) == 2
    assert {f[3] for f in writes} == {3, 7}
    assert bus.axes[3].ring_buffer.get_all()[1][5, -1] == 30
    with pytest.raises(ValueError):
        bus.set_multi_targets({3: 10, 7: .5})
    assert bus.get_snapshot(11).latest_channels[5] == 0


def test_offline_backoff_and_recovery(bus):
    bus.offline_probe_interval_s = .25
    bus.transport.set_online(11, False)
    wait_until(lambda: bus.axes[11].timeout_streak >= 3)
    assert not bus.get_snapshot(11).online
    start = len(bus.transport.requests)
    time.sleep(.2)
    counts = Counter(f[3] for f in bus.transport.requests[start:])
    assert counts[11] == 0
    assert all(counts[i] >= 10 for i in IDS if i != 11)
    bus.transport.set_online(11, True)
    wait_until(lambda: bus.get_snapshot(11).online)
    assert bus.axes[11].timeout_streak == 0


def test_estop_clears_every_axis_and_reads_back(bus):
    with bus._bus_lock:
        bus.set_multi_targets({i: 20 for i in IDS})
        bus.estop()
        start = len(bus.transport.requests)
    wait_until(lambda: all(bus.transport.registers[i][0x20] == 0 for i in IDS))
    wait_until(lambda: all(bus.axes[i].param_manager.params[0x20].device_value == 0 for i in IDS))
    requests = bus.transport.requests[start:]
    assert [f[3] for f in requests[:5]] == IDS
    assert all(G491Protocol.request_key(f) == (0x32, 0x20) and f[7:9] == b"\x00\x00" for f in requests[:5])
    assert not any(G491Protocol.request_key(f) == (0x32, 0x29) for f in requests)
    bus.enable_all_axes()
    wait_until(lambda: all(bus.transport.registers[i][0x20] == 200 for i in IDS))


def test_scan_serializes_and_restores_polling(bus):
    bus.transport.set_online(15, False)
    before = bus.axes[3].ring_buffer.size
    assert bus.scan_bus([3, 7, 11, 15, 19, 99], .01) == [3, 7, 11, 19]
    assert bus.protocol.active_ids == set(IDS)
    wait_until(lambda: bus.axes[3].ring_buffer.size > before + 3)
    assert not bus._scanning


def test_reply_requires_real_id_and_address(bus):
    from test_多轴协议 import reply, status
    bus._native_reply.clear()
    with bus._lock:
        bus._native_pending = (3, 0x32, 0x29)
        bus._on_rx_bytes(status(7, 0x32, 0x29))
        assert not bus._native_reply.is_set()
        bus._on_rx_bytes(status(3, 0x32, 0x20))
        assert not bus._native_reply.is_set()
        bus._on_rx_bytes(status(3, 0x32, 0x29))
        assert bus._native_reply.is_set()
        bus._native_pending = None


def test_hand_restart_blocks_all_motion(bus):
    bus.set_hand(1, True)
    wait_until(lambda: bus._native_poll_paused)
    start = len(bus.transport.requests)
    bus.set_multi_targets({3: 1, 19: 2})
    bus.enable_all_axes()
    time.sleep(.03)
    assert len(bus.transport.requests) == start
    with pytest.raises(ValueError):
        bus.scan_bus(IDS)
    bus.estop()
    wait_until(lambda: all(bus.transport.registers[i][0x20] == 0 for i in IDS))
