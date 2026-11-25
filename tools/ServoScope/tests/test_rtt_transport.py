"""无需探针/DLL 的 RTT 生命周期、真实 TCP 回环与高速时基验收。"""
from collections import deque
import socket
import struct
import sys
import threading
import time
from unittest.mock import Mock

import numpy as np
import pytest

from servoscope.core import ServoController, compute_fft
from servoscope.protocol import ControlMode, DefaultBinaryProtocol, MotorState, MsgId, TelemetryFrame
from servoscope.protocol.g491 import G491Protocol
from servoscope.protocol.justfloat import JustFloatProtocol, JUSTFLOAT_TAIL
from servoscope.transport.rtt_transport import JLinkRttTransport, TcpRttTransport


def wait_until(condition, timeout=2.):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return
        time.sleep(.002)
    pytest.fail("等待 RTT 测试条件超时")


class MockJLink:
    def __init__(self, chunks=()):
        self.chunks = deque(chunks)
        self.calls = []
        self.written = bytearray()
        self.read_error = None
        self.write_error = None
        self.stop_error = None
        self.ready = True
        self.zero_write = False
        self.max_write = None
        self.closed = False

    def open(self, **kwargs): self.calls.append(("open", kwargs))
    def exec_command(self, command):
        self.calls.append(("exec", command))
        return 0
    def set_tif(self, value): self.calls.append(("tif", value))
    def set_speed(self, value): self.calls.append(("speed", value))
    def connect(self, chip_name, speed=4000, reset=False):
        self.exec_command("Device = " + chip_name)
        self.calls.append(("connect", chip_name, speed, reset))
    def rtt_start(self, block_address=None): self.calls.append(("start", block_address))
    def rtt_get_num_up_buffers(self):
        if not self.ready:
            raise RuntimeError("控制块未找到")
        return 3
    def rtt_get_num_down_buffers(self): return 3
    def rtt_read(self, channel, size):
        if self.read_error:
            raise self.read_error
        self.calls.append(("read", channel, size))
        return list(self.chunks.popleft()) if self.chunks else []
    def rtt_write(self, channel, data):
        if self.write_error:
            raise self.write_error
        self.calls.append(("write", channel, tuple(data)))
        size = 0 if self.zero_write else len(data) if self.max_write is None else min(len(data), self.max_write)
        self.written.extend(data[:size])
        return size
    def rtt_stop(self):
        self.calls.append(("stop",))
        if self.stop_error:
            raise self.stop_error
    def close(self):
        self.calls.append(("close",))
        self.closed = True


def test_jlink_hot_attach_high_throughput_and_partial_writes():
    chunks = [bytes([i % 256]) * 4096 for i in range(32)]
    probe = MockJLink(chunks)
    probe.max_write = 31
    transport = JLinkRttTransport(serial_no="123456", rtt_address=0x20000000, jlink_factory=lambda: probe)
    received, errors = [], []
    transport.set_callbacks(received.append, errors.append)
    try:
        transport.connect()
        wait_until(lambda: len(received) == 32)
        assert b"".join(received) == b"".join(chunks)
        assert ("open", {"serial_no": 123456}) in probe.calls
        assert ("tif", 1) in probe.calls and ("speed", 4000) in probe.calls
        assert ("connect", "GD32F503CE", 4000, False) in probe.calls
        assert ("start", 0x20000000) in probe.calls
        assert probe.calls.index(("exec", "ForceAttachTarget=1")) < probe.calls.index(("connect", "GD32F503CE", 4000, False))
        assert ("exec", "SetSkipInitECCRAMOnConnect=1") in probe.calls
        assert probe.calls.index(("exec", "Device = GD32F503CE")) < probe.calls.index(("exec", "ForceAttachTarget=1"))
        assert all(c[1:] == (1, 4096) for c in probe.calls if c[0] == "read")
        payload = bytes(range(256)) * 20
        transport.send(payload)
        assert bytes(probe.written) == payload
        assert not errors
        worker = transport._rx_thread
        assert worker.daemon
    finally:
        transport.disconnect()
    assert probe.closed and not worker.is_alive()
    assert transport._rx_thread is None and transport._jlink is None
    assert probe.calls[-2:] == [("stop",), ("close",)]
    transport.disconnect()
    assert probe.calls.count(("close",)) == 1


def test_actual_pylink_signature_without_reset_keyword():
    class ActualApi(MockJLink):
        def connect(self, chip_name, speed="auto", verbose=False):
            self.calls.append(("connect_actual", chip_name, speed))
        def reset(self, halt=True):
            self.calls.append(("reset", halt))
    for reset in (False, True):
        probe = ActualApi()
        tr = JLinkRttTransport(jlink_factory=lambda: probe, reset_on_connect=reset)
        tr.connect()
        tr.disconnect()
        assert ("connect_actual", "GD32F503CE", 4000) in probe.calls
        assert (("reset", False) in probe.calls) == reset


def test_control_block_timeout_rolls_back_probe():
    probe = MockJLink()
    probe.ready = False
    errors = []
    tr = JLinkRttTransport(jlink_factory=lambda: probe, ready_timeout_s=.02)
    tr.set_callbacks(on_error=errors.append)
    with pytest.raises(RuntimeError, match="控制块未就绪"):
        tr.connect()
    assert probe.closed and not tr.is_connected and tr._rx_thread is None
    assert probe.calls[-2:] == [("stop",), ("close",)]
    assert len(errors) == 1


@pytest.mark.parametrize("stage", ["open", "set_tif", "set_speed", "connect", "rtt_start"])
def test_jlink_connect_failure_always_closes(stage):
    probe = MockJLink()
    setattr(probe, stage, Mock(side_effect=RuntimeError("注入连接异常")))
    tr = JLinkRttTransport(jlink_factory=lambda: probe)
    with pytest.raises(RuntimeError, match="连接失败"):
        tr.connect()
    assert probe.closed and not tr.is_connected


@pytest.mark.parametrize("stage", ["read", "write", "write_timeout", "stop"])
def test_jlink_io_and_cleanup_failure_release(stage):
    probe = MockJLink()
    errors = []
    tr = JLinkRttTransport(jlink_factory=lambda: probe, write_timeout_s=.02)
    tr.set_callbacks(on_error=errors.append)
    tr.connect()
    worker = tr._rx_thread
    if stage == "read":
        probe.read_error = RuntimeError("读取异常")
    elif stage == "write":
        probe.write_error = RuntimeError("写入异常")
        tr.send(b"command")
    elif stage == "write_timeout":
        probe.zero_write = True
        tr.send(b"command")
    else:
        probe.stop_error = RuntimeError("停止异常")
        tr.disconnect()
    wait_until(lambda: probe.closed)
    tr.disconnect()
    assert not tr.is_connected and not worker.is_alive()
    assert len(errors) == 1
    assert probe.calls.count(("close",)) == 1


def test_missing_optional_package_does_not_affect_tcp(monkeypatch):
    monkeypatch.setitem(sys.modules, "pylink", None)
    tr = JLinkRttTransport()
    with pytest.raises(RuntimeError, match="安装.*pylink-square"):
        tr.connect()
    assert not tr.is_connected
    assert not TcpRttTransport().is_connected


class LoopbackServer:
    """只监听本机临时端口；无需外部 RTT Server。"""
    def __init__(self):
        self.listener = socket.socket()
        self.listener.bind(("127.0.0.1", 0))
        self.listener.listen(1)
        self.port = self.listener.getsockname()[1]
        self.listener.settimeout(2.)
        self.peer = None

    def accept(self):
        self.peer, _ = self.listener.accept()
        self.peer.settimeout(2.)
        return self.peer

    def close_peer(self):
        if self.peer is not None:
            self.peer.close()
            self.peer = None

    def close(self):
        self.close_peer()
        self.listener.close()


@pytest.fixture
def server():
    instance = LoopbackServer()
    yield instance
    instance.close()


def test_tcp_real_socket_bidirectional_and_remote_eof(server):
    received, errors = [], []
    tr = TcpRttTransport(port=server.port)
    tr.set_callbacks(received.append, errors.append)
    tr.connect()
    peer = server.accept()
    worker = tr._rx_thread
    try:
        assert tr._socket.getsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY) == 1
        outgoing = b"55AA" * 10000
        peer.sendall(outgoing)
        wait_until(lambda: sum(map(len, received)) == len(outgoing))
        assert b"".join(received) == outgoing
        tr.send(b"downlink")
        assert peer.recv(100) == b"downlink"
        server.close_peer()
        wait_until(lambda: not tr.is_connected)
        wait_until(lambda: bool(errors))
        assert "服务端已断开" in errors[0] and tr._socket is None
    finally:
        tr.disconnect()
    assert not worker.is_alive()
    assert len(errors) == 1


def test_tcp_disconnect_wakes_blocked_recv_and_can_reconnect(server):
    tr = TcpRttTransport(port=server.port, timeout=.5)
    for _ in range(2):
        tr.connect()
        server.accept()
        worker = tr._rx_thread
        tr.disconnect()
        assert not worker.is_alive() and tr._socket is None and tr._rx_thread is None
        server.close_peer()


def justfloat_frame(values):
    return struct.pack("<8f", *values) + JUSTFLOAT_TAIL


def test_justfloat_batch_20khz_time_and_fft():
    p = JustFloatProtocol(sample_rate_hz=20000)
    samples = np.sin(2 * np.pi * 1000 * np.arange(1000) / 20000)
    stream = b"".join(justfloat_frame([value] * 8) for value in samples)
    frames = p.feed(stream[:13]) + p.feed(stream[13:])
    times = np.array([f.timestamp_s for f in frames])
    assert len(frames) == 1000
    np.testing.assert_allclose(np.diff(times), 50e-6, rtol=0, atol=8e-18)
    result = compute_fft(times, np.array([f.channels[0] for f in frames]))
    assert result.peak_freq_hz == pytest.approx(1000, abs=1)
    p.reset()
    assert p.feed(justfloat_frame([0.] * 8))[0].timestamp_s == 0
    assert JustFloatProtocol(sample_rate_hz=0).sample_rate_hz is None
    for rate in (-1, float("nan"), float("inf")):
        with pytest.raises(ValueError):
            JustFloatProtocol(sample_rate_hz=rate)


def test_binary_microsecond_frame_and_legacy_unchanged():
    p = DefaultBinaryProtocol()
    channels = tuple(float(i) for i in range(8))
    high = p.encode_telemetry_hs(1234567, MotorState.CLOSED_LOOP, 4, 37.5, channels)
    assert high[2:4] == bytes((0x23, 43)) and len(high) == 49
    legacy = p.encode_telemetry(1234, MotorState.IDLE, 0, 20., channels)
    events = p.feed(high[:15]) + p.feed(high[15:] + legacy)
    assert [e.timestamp_s for e in events] == pytest.approx([1.234567, 1.234])
    assert events[0].channels == channels and events[0].temperature_c == 37.5
    assert events[0].fault == 4 and events[0].state == MotorState.CLOSED_LOOP
    assert legacy[2] == MsgId.TELEMETRY
    p.reset()
    before = p.feed(p.encode_telemetry_hs(0xFFFFFFE0, MotorState.IDLE, 0, 20., channels))[0]
    after = p.feed(p.encode_telemetry_hs(18, MotorState.IDLE, 0, 20., channels))[0]
    assert after.timestamp_s - before.timestamp_s == pytest.approx(50e-6, abs=1e-12)


@pytest.mark.parametrize("protocol", ["default_binary", "justfloat"])
def test_controller_rtt_tcp_stream_and_complete_lifecycle(server, protocol):
    ctrl = ServoController()
    ctrl.set_protocol(protocol)
    try:
        ctrl.connect_rtt("tcp", port=server.port, sample_rate_hz=20000)
        peer = server.accept()
        assert ctrl.is_rtt and ctrl.transport_mode == "rtt_tcp"
        assert ctrl.ring_buffer.capacity == 200000
        if protocol == "justfloat":
            stream = b"".join(justfloat_frame([float(i)] * 8) for i in range(1000))
        else:
            stream = b"".join(DefaultBinaryProtocol.encode_telemetry_hs(i * 50, MotorState.IDLE, 0, 20., (float(i),) * 8) for i in range(1000))
        peer.sendall(stream)
        wait_until(lambda: ctrl.ring_buffer.size == 1000)
        t, data = ctrl.ring_buffer.get_all()
        assert t[-1] == pytest.approx(.04995)
        assert data[0, -1] == 999
        # 被动流连接不自动发参数/轮询请求。
        peer.settimeout(.03)
        with pytest.raises(socket.timeout):
            peer.recv(100)
        worker = ctrl.transport._rx_thread
        ctrl.disconnect()
        assert not worker.is_alive() and ctrl.transport is None
        assert not ctrl.is_rtt and ctrl.transport_mode == "disconnected"
    finally:
        ctrl.disconnect()


def test_controller_jlink_lifecycle_and_probe_release(monkeypatch):
    import servoscope.core.controller as module
    probe = MockJLink([justfloat_frame([1.] * 8)] * 100)
    monkeypatch.setattr(module, "JLinkRttTransport", lambda **kw: JLinkRttTransport(**kw, jlink_factory=lambda: probe))
    ctrl = ServoController()
    ctrl.set_protocol("justfloat")
    ctrl.connect_rtt(sample_rate_hz=20000)
    wait_until(lambda: ctrl.ring_buffer.size == 100)
    assert ctrl.transport_mode == "rtt_jlink"
    worker = ctrl.transport._rx_thread
    ctrl.disconnect()
    assert probe.closed and not worker.is_alive()


def test_native_protocol_over_rtt_reuses_scheduler(monkeypatch):
    import servoscope.core.controller as module
    class NativeProbe(MockJLink):
        def rtt_write(self, channel, data):
            frame = bytes(data)
            device, command = frame[3:5]
            address = 0 if command == 0x30 else struct.unpack_from("<H", frame, 5)[0]
            payload = (struct.pack("<HH", address, 200 if address == 0x20 else 0) if command == 0x31
                       else struct.pack("<HhhhhhBB", address, 1, 2, 100, 60, 0, 0, 0))
            body = bytes((len(payload) + 1, device, command)) + payload
            self.chunks.append(b"\xaa\x55" + body + bytes((sum(body) & 255,)))
            return super().rtt_write(channel, data)
    probe = NativeProbe()
    monkeypatch.setattr(module, "JLinkRttTransport", lambda **kw: JLinkRttTransport(**kw, jlink_factory=lambda: probe))
    ctrl = ServoController()
    ctrl.set_protocol("g491")
    ctrl.set_active_ids([3, 7])
    try:
        ctrl.connect_rtt()
        wait_until(lambda: all(ctrl.get_snapshot(i).online for i in (3, 7)))
        wait_until(lambda: all(ctrl.axes[i].ring_buffer.size > 1 for i in (3, 7)))
        native, receiver = ctrl._native_thread, ctrl.transport._rx_thread
        assert native is not None and native.is_alive()
        assert ctrl.ring_buffer.capacity == 200000
        assert ctrl.protocol._resume_current_ma == {3: 200, 7: 200}
        ctrl.estop()
        wait_until(lambda: any(c[0] == "write" and G491Protocol.request_key(bytes(c[2])) == (0x32, 0x20) for c in probe.calls))
    finally:
        ctrl.disconnect()
    assert probe.closed and not native.is_alive() and not receiver.is_alive()


def test_controller_failed_rtt_connection_rolls_back_and_modes(server):
    ctrl = ServoController()
    assert ctrl.transport_mode == "disconnected" and not ctrl.is_rtt
    ctrl.connect_mock(add_noise=False)
    assert ctrl.transport_mode == "mock" and not ctrl.is_rtt
    ctrl.disconnect()
    # 没有监听的本机端口。
    port = server.port
    server.listener.close()
    with pytest.raises(RuntimeError, match="RTT TCP 连接失败"):
        ctrl.connect_rtt("tcp", port=port)
    assert ctrl.transport is None and ctrl.transport_mode == "disconnected"
    assert ctrl._native_thread is None


def test_adapter_connect_signature_can_omit_speed():
    class Adapter(MockJLink):
        def connect(self, chip_name, reset=False):
            self.calls.append(("adapter", chip_name, reset))
    probe = Adapter()
    tr = JLinkRttTransport(jlink_factory=lambda: probe)
    try:
        tr.connect()
        assert ("adapter", "GD32F503CE", False) in probe.calls
    finally:
        tr.disconnect()


def test_rtt_ui_defaults_and_programmer_interlock(monkeypatch):
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication, QMessageBox
    from servoscope.ui.main_window import MainWindow
    from servoscope.ui.programmer_panel import ProgrammerPanel
    app = QApplication.instance() or QApplication([])
    window = MainWindow()
    try:
        assert window.main_tabs.count() == 4 and window.controller.device_id == 99
        assert window.controller.transport_mode == "disconnected"
        assert not window.rtt_group.isChecked()
        assert window.combo_rtt_mode.currentData() == "jlink"
        assert window.combo_rtt_chip.currentText() == "GD32F503CEO7"
        assert window.spin_rtt_speed.value() == 4000
        assert window.spin_rtt_up.value() == window.spin_rtt_down.value() == 1
        assert window.edit_rtt_serial.text() == window.edit_rtt_address.text() == ""
        assert window.edit_rtt_host.text() == "127.0.0.1"
        assert window.spin_rtt_port.value() == 19021
        assert window.spin_rtt_sample_rate.value() == 20000
        window.rtt_group.setChecked(True)
        window.combo_rtt_mode.setCurrentIndex(1)
        assert window.edit_rtt_host.isEnabled() and not window.combo_rtt_chip.isEnabled()
        connect = Mock()
        notice = Mock()
        monkeypatch.setattr(window.controller, "connect_rtt", connect)
        monkeypatch.setattr(ProgrammerPanel, "busy", property(lambda self: True))
        monkeypatch.setattr(QMessageBox, "information", notice)
        window._toggle_rtt_connect()
        connect.assert_not_called()
        notice.assert_called_once()
        assert "烧录" in notice.call_args.args[2]
    finally:
        monkeypatch.undo()
        window.close()
        app.removeEventFilter(window)
        window.deleteLater()
        app.processEvents()


def test_rtt_ui_tcp_connect_and_disconnect(server):
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication
    from servoscope.ui.main_window import MainWindow
    app = QApplication.instance() or QApplication([])
    window = MainWindow()
    try:
        window.combo_proto.setCurrentIndex(window.combo_proto.findData("justfloat"))
        window.combo_rtt_mode.setCurrentIndex(1)
        window.spin_rtt_port.setValue(server.port)
        window._toggle_rtt_connect()
        peer = server.accept()
        peer.sendall(justfloat_frame([1.] * 8))
        wait_until(lambda: window.controller.ring_buffer.size == 1)
        assert window.controller.transport_mode == "rtt_tcp"
        assert window.btn_rtt_connect.text() == "断开 RTT"
        assert window.btn_connect.text() == "连接串口"
        assert not window.combo_proto.isEnabled()
        worker = window.controller.transport._rx_thread
        window._toggle_rtt_connect()
        assert not worker.is_alive() and window.combo_proto.isEnabled()
        assert window.btn_rtt_connect.text() == "连接 RTT"
    finally:
        window.close()
        app.removeEventFilter(window)
        window.deleteLater()
        app.processEvents()


def test_controller_justfloat_rate_override_is_optional(server):
    ctrl = ServoController()
    ctrl.set_protocol("justfloat")
    ctrl.protocol.sample_rate_hz = 12345
    try:
        ctrl.connect_rtt("tcp", port=server.port)
        server.accept()
        assert ctrl.protocol.sample_rate_hz == 12345
        ctrl.disconnect()
        server.close_peer()
        ctrl.connect_rtt("tcp", port=server.port, sample_rate_hz=0)
        server.accept()
        assert ctrl.protocol.sample_rate_hz is None
    finally:
        ctrl.disconnect()


def test_controller_native_disconnect_cancels_full_down_buffer(monkeypatch):
    import servoscope.core.controller as module
    probe = MockJLink()
    probe.zero_write = True
    monkeypatch.setattr(module, "JLinkRttTransport", lambda **kw: JLinkRttTransport(**kw, jlink_factory=lambda: probe))
    ctrl = ServoController()
    ctrl.set_protocol("g491")
    ctrl.connect_rtt()
    worker, receiver = ctrl._native_thread, ctrl.transport._rx_thread
    wait_until(lambda: any(c[0] == "write" for c in probe.calls))
    started = time.monotonic()
    ctrl.disconnect()
    assert time.monotonic() - started < .5
    assert probe.closed and not worker.is_alive() and not receiver.is_alive()
    assert ctrl.transport is None and ctrl._native_thread is None


def test_batched_reception_rate_uses_frame_count(monkeypatch):
    import servoscope.core.controller as module
    ctrl = ServoController()
    frames = [DefaultBinaryProtocol.encode_telemetry_hs(i * 50, MotorState.IDLE, 0, 20., (0.,) * 8) for i in range(200)]
    monkeypatch.setattr(module.time, "perf_counter", lambda: 10.)
    ctrl._on_rx_bytes(b"".join(frames[:100]))
    monkeypatch.setattr(module.time, "perf_counter", lambda: 10.005)
    ctrl._on_rx_bytes(b"".join(frames[100:]))
    assert ctrl.axes[ctrl.focused_id].rx_hz == pytest.approx(20000.)


def test_tcp_selects_segger_data_channel_before_binary_stream(server):
    tr = TcpRttTransport(port=server.port, channel=1, rtt_address=0x20005B74)
    tr.connect()
    peer = server.accept()
    try:
        assert peer.recv(256) == b'$$SEGGER_TELNET_ConfigStr=RTTCh;1;SetRTTAddr;0x20005B74;$$'
        tr.send(b'\xaa\x55')
        assert peer.recv(2) == b'\xaa\x55'
    finally:
        tr.disconnect()
