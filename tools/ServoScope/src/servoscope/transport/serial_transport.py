from __future__ import annotations

import threading
import time
from typing import Any

from .base import BaseTransport

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover
    serial = None  # type: ignore[assignment]
    list_ports = None  # type: ignore[assignment]


def list_serial_ports() -> list[tuple[str, str]]:
    """Return list of (device, description) for available serial ports."""
    if list_ports is None:
        return []
    result: list[tuple[str, str]] = []
    for p in list_ports.comports():
        desc = p.description or p.device
        result.append((p.device, f"{p.device} - {desc}"))
    return sorted(result, key=lambda x: x[0])


class SerialTransport(BaseTransport):
    """Non-blocking threaded serial transport using pyserial."""

    def __init__(self, port: str, baudrate: int = 921600, timeout: float = 0.02) -> None:
        super().__init__()
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self._ser: Any = None
        self._stop_evt = threading.Event()
        self._rx_thread: threading.Thread | None = None
        self._tx_lock = threading.RLock()

    @property
    def is_connected(self) -> bool:
        return self._ser is not None and bool(self._ser.is_open)

    def connect(self) -> None:
        if serial is None:
            raise RuntimeError("pyserial is not installed. Run `pip install pyserial`.")
        if self.is_connected:
            return
        try:
            self._ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=self.timeout,
                write_timeout=0.2,
            )
            self._ser.reset_input_buffer()
            self._ser.reset_output_buffer()
            self._stop_evt.clear()
            self._rx_thread = threading.Thread(
                target=self._rx_loop, name=f"SerialRX-{self.port}", daemon=True
            )
            self._rx_thread.start()
        except Exception:
            self.disconnect()
            raise

    def _close_serial(self) -> None:
        # 错误路径也必须释放 COM；先清引用，使界面及时知道连接已失效。
        with self._tx_lock:
            ser, self._ser = self._ser, None
            if ser is not None:
                ser.close()

    def _fail(self, message: str) -> None:
        self._stop_evt.set()
        try:
            self._close_serial()
        except Exception as exc:
            message += f"；关闭串口失败：{exc}"
        if self._error_callback:
            self._error_callback(message)

    def disconnect(self) -> None:
        self._stop_evt.set()
        ser = self._ser
        if ser is not None:
            try:
                ser.cancel_read()
            except (AttributeError, OSError):
                pass
        thread = self._rx_thread
        if thread is not None and thread is not threading.current_thread() and thread.is_alive():
            thread.join(timeout=0.5)
        self._rx_thread = None
        try:
            self._close_serial()
        except Exception as exc:
            if self._error_callback:
                self._error_callback(f"关闭串口失败：{exc}")

    def send(self, data: bytes) -> None:
        if not data:
            return
        failure = None
        with self._tx_lock:
            ser = self._ser
            if ser is None or not ser.is_open:
                return
            try:
                written = ser.write(data)
                if written != len(data):
                    raise OSError("串口写入不完整")
            except Exception as exc:
                failure = f"串口发送失败，连接已释放：{exc}"
        if failure:
            self._fail(failure)

    def _rx_loop(self) -> None:
        while not self._stop_evt.is_set():
            ser = self._ser
            if ser is None or not ser.is_open:
                break
            try:
                waiting = ser.in_waiting
                chunk = ser.read(waiting if waiting > 0 else 1)
                if chunk and self._rx_callback:
                    self._rx_callback(chunk)
            except Exception as exc:
                if not self._stop_evt.is_set():
                    self._fail(f"串口接收失败，连接已释放：{exc}")
                break
