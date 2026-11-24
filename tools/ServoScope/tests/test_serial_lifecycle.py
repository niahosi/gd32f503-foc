import threading
import time
from types import SimpleNamespace

import pytest

from servoscope.transport.serial_transport import SerialTransport


class FakeSerial:
    def __init__(self, setup_error=False, tx_error=False):
        self.is_open = True
        self.closed = 0
        self.setup_error = setup_error
        self.tx_error = tx_error
        self.rx_error = threading.Event()
        self.cancelled = threading.Event()

    def reset_input_buffer(self):
        if self.setup_error: raise OSError("掉电导致缓冲区初始化失败")
    def reset_output_buffer(self): pass
    @property
    def in_waiting(self):
        if self.rx_error.is_set(): raise OSError("USB 设备已拔出")
        return 0
    def read(self, size):
        self.cancelled.wait(.005)
        return b""
    def write(self, data):
        if self.tx_error: raise OSError("USB 写入失败")
        return len(data)
    def cancel_read(self): self.cancelled.set()
    def close(self):
        self.is_open = False
        self.closed += 1
        self.cancelled.set()


def install(monkeypatch, fake):
    import servoscope.transport.serial_transport as module
    monkeypatch.setattr(module, "serial", SimpleNamespace(Serial=lambda **kw: fake))
    tr = SerialTransport("TEST")
    return tr


def test_failed_open_cleanup(monkeypatch):
    ser = FakeSerial(setup_error=True)
    tr = install(monkeypatch, ser)
    with pytest.raises(OSError): tr.connect()
    assert not tr.is_connected and ser.closed == 1
    tr.disconnect()
    assert ser.closed == 1


def test_receive_failure_releases_port(monkeypatch):
    ser = FakeSerial()
    tr = install(monkeypatch, ser)
    errors = []
    tr.set_callbacks(lambda data: None, errors.append)
    tr.connect()
    ser.rx_error.set()
    limit = time.monotonic() + 1
    while tr.is_connected and time.monotonic() < limit: time.sleep(.005)
    tr.disconnect()
    assert not tr.is_connected and ser.closed == 1 and errors
    replacement = FakeSerial()
    import servoscope.transport.serial_transport as module
    monkeypatch.setattr(module, "serial", SimpleNamespace(Serial=lambda **kw: replacement))
    tr.connect()
    assert tr.is_connected
    tr.disconnect()
    assert replacement.closed == 1


def test_transmit_failure_releases_port(monkeypatch):
    ser = FakeSerial(tx_error=True)
    tr = install(monkeypatch, ser)
    errors = []
    tr.set_callbacks(lambda data: None, errors.append)
    tr.connect()
    tr.send(b"123")
    assert not tr.is_connected and errors
    tr.disconnect()
    assert ser.closed == 1
