"""SEGGER RTT 字节流传输；探针依赖只在直连时加载。"""
from __future__ import annotations

import inspect
import math
import socket
import threading
import time

from .base import BaseTransport


def _positive(value, label):
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"{label}必须是正有限数")


class _RttTransport(BaseTransport):
    """接收回调不持有 I/O 锁；清理只执行一次，不在错误回调中等待自己。"""

    def __init__(self):
        super().__init__()
        self._stop_evt = threading.Event()
        self._stop_evt.set()
        self._rx_thread: threading.Thread | None = None
        self._state_lock = threading.RLock()
        self._send_lock = threading.Lock()
        self._connected = False

    @property
    def is_connected(self) -> bool:
        return self._connected and not self._stop_evt.is_set()

    def _start_rx(self):
        self._connected = True
        self._rx_thread = threading.Thread(target=self._rx_loop, args=(self._stop_evt,),
                                           name=type(self).__name__ + "接收", daemon=True)
        self._rx_thread.start()

    def _fail(self, message, event):
        with self._state_lock:
            if event is not self._stop_evt or event.is_set():
                return
            event.set()
            self._connected = False
        cleanup_error = self._close_resource()
        if cleanup_error:
            message += "；释放资源失败：" + cleanup_error
        if self._error_callback:
            self._error_callback(message)

    def _rx_loop(self, event):
        try:
            while not event.is_set():
                data = self._read()
                if data:
                    if self._rx_callback and not event.is_set():
                        self._rx_callback(bytes(data))
                else:
                    event.wait(self._idle_interval)
        except Exception as exc:
            self._fail(f"RTT 接收失败，连接已释放：{exc}", event)

    def disconnect(self) -> None:
        with self._state_lock:
            self._stop_evt.set()
            self._connected = False
        # TCP shutdown 会唤醒 recv；探针的 read 是非阻塞接口，关闭与读写共用 I/O 锁。
        cleanup_error = self._close_resource()
        thread = self._rx_thread
        if thread is not None and thread is not threading.current_thread():
            thread.join()
        self._rx_thread = None
        if cleanup_error and self._error_callback:
            self._error_callback("释放 RTT 资源失败：" + cleanup_error)


class JLinkRttTransport(_RttTransport):
    """独占探针的 RTT 热挂载，默认不执行 reset/halt/go。"""

    def __init__(self, chip_name: str = "GD32F503CE", interface: str = "SWD",
                 speed_khz: int = 4000, serial_no: str = "", up_channel: int = 1,
                 down_channel: int = 1, rtt_address: int | None = None,
                 reset_on_connect: bool = False, poll_interval_s: float = .001,
                 read_chunk_size: int = 4096, *, jlink_factory=None,
                 ready_timeout_s: float = 2., write_timeout_s: float = 1.):
        super().__init__()
        if interface.upper() not in ("SWD", "JTAG"):
            raise ValueError("调试接口仅支持 SWD 或 JTAG")
        if not chip_name.strip():
            raise ValueError("请填写芯片型号")
        for value, label, minimum in ((speed_khz, "SWD速率", 5), (up_channel, "Up通道", 0),
                                       (down_channel, "Down通道", 0), (read_chunk_size, "读取块长度", 1)):
            if type(value) is not int or value < minimum:
                raise ValueError(f"{label}必须是至少 {minimum} 的整数")
        if rtt_address is not None and (type(rtt_address) is not int or not 0 <= rtt_address <= 0xFFFFFFFF):
            raise ValueError("RTT 控制块地址必须是 uint32 地址")
        if serial_no and (not serial_no.isdecimal() or int(serial_no) <= 0):
            raise ValueError("J-Link 序列号必须为正整数，可留空自动选择")
        for value, label in ((poll_interval_s, "轮询间隔"), (ready_timeout_s, "搜块超时"), (write_timeout_s, "写入超时")):
            _positive(value, label)
        self.chip_name, self.interface, self.speed_khz = chip_name, interface.upper(), speed_khz
        self.serial_no = serial_no
        self.up_channel, self.down_channel = up_channel, down_channel
        self.rtt_address, self.reset_on_connect = rtt_address, reset_on_connect
        self.poll_interval_s, self.read_chunk_size = poll_interval_s, read_chunk_size
        self.ready_timeout_s, self.write_timeout_s = ready_timeout_s, write_timeout_s
        self._idle_interval = poll_interval_s
        self._jlink_factory = jlink_factory
        self._jlink = None
        self._io_lock = threading.RLock()
        self._rtt_started = False

    def connect(self) -> None:
        if self.is_connected:
            return
        self.disconnect()
        self._stop_evt = threading.Event()
        try:
            factory = self._jlink_factory
            if factory is None:
                try:
                    import pylink
                except ImportError as exc:
                    raise RuntimeError("J-Link RTT 直连需要 pylink-square，请安装：python -m pip install 'pylink-square>=1.2.0'") from exc
                factory = pylink.JLink
            with self._io_lock:
                probe = self._jlink = factory()
                if self.serial_no:
                    probe.open(serial_no=int(self.serial_no))
                else:
                    probe.open()
                # SEGGER 接口常量：JTAG=0、SWD=1；注入 Mock 时无需导入 pylink。
                probe.set_tif(1 if self.interface == "SWD" else 0)
                probe.set_speed(self.speed_khz)
                # pylink 选择 Device 时会覆盖部分设置，必须在选择后、真正连接前禁止 RAM 初始化。
                original_command = probe.exec_command
                def attach_command(command):
                    result = original_command(command)
                    if str(command).startswith("Device =") and not self.reset_on_connect:
                        for option in ("ForceAttachTarget=1", "SetInitWorkRAMOnConnect=0",
                                       "SetSkipInitECCRAMOnConnect=1"):
                            if original_command(option) != 0:
                                raise RuntimeError(f"J-Link 不支持安全热挂载设置：{option}，请更新 J-Link 软件")
                    return result
                probe.exec_command = attach_command
                try:
                    parameters = inspect.signature(probe.connect).parameters
                    accepts_kwargs = any(p.kind == p.VAR_KEYWORD for p in parameters.values())
                    has_reset = "reset" in parameters or accepts_kwargs
                    kwargs = {"speed": self.speed_khz} if "speed" in parameters or accepts_kwargs else {}
                    if has_reset:
                        probe.connect(self.chip_name, **kwargs, reset=self.reset_on_connect)
                    else:
                        probe.connect(self.chip_name, **kwargs)
                        if self.reset_on_connect:
                            probe.reset(halt=False)
                finally:
                    probe.exec_command = original_command
                # 即使 rtt_start 部分执行后失败，关闭时也尝试 rtt_stop。
                self._rtt_started = True
                probe.rtt_start(block_address=self.rtt_address)
            deadline = time.monotonic() + self.ready_timeout_s
            last_error = "指定 Up/Down 通道尚未配置"
            while True:
                try:
                    with self._io_lock:
                        ready = (probe.rtt_get_num_up_buffers() > self.up_channel and
                                 probe.rtt_get_num_down_buffers() > self.down_channel)
                    if ready:
                        break
                except Exception as exc:
                    last_error = str(exc)
                if time.monotonic() >= deadline:
                    raise TimeoutError(f"RTT 控制块未就绪或通道不存在（{self.ready_timeout_s:g}s）；检查固件、Up/Down 通道或手填控制块地址。{last_error}")
                self._stop_evt.wait(min(.01, self.poll_interval_s))
                if self._stop_evt.is_set():
                    raise RuntimeError("RTT 连接已取消")
            self._start_rx()
        except Exception as exc:
            self._fail(f"J-Link RTT 连接失败：{exc}", self._stop_evt)
            raise RuntimeError(f"J-Link RTT 连接失败：{exc}") from exc

    def _read(self):
        with self._io_lock:
            if self._jlink is None:
                return b""
            return self._jlink.rtt_read(self.up_channel, self.read_chunk_size)

    def send(self, data: bytes) -> None:
        if not data:
            return
        event = self._stop_evt
        try:
            with self._send_lock:
                if not self.is_connected:
                    raise OSError("RTT 未连接")
                offset = 0
                deadline = time.monotonic() + self.write_timeout_s
                while offset < len(data):
                    if event.is_set():
                        raise OSError("RTT 连接已断开")
                    chunk = data[offset:offset + self.read_chunk_size]
                    with self._io_lock:
                        if self._jlink is None:
                            raise OSError("探针已释放")
                        written = self._jlink.rtt_write(self.down_channel, list(chunk))
                    if type(written) is not int or not 0 <= written <= len(chunk):
                        raise OSError("RTT 返回非法写入长度")
                    offset += written
                    if written:
                        deadline = time.monotonic() + self.write_timeout_s
                    elif time.monotonic() >= deadline:
                        raise TimeoutError("RTT Down 缓冲无空闲空间，写入超时；命令不会重新发送")
                    else:
                        event.wait(self.poll_interval_s)
        except Exception as exc:
            self._fail(f"RTT 发送失败，连接已释放：{exc}", event)

    def _close_resource(self):
        errors = []
        with self._io_lock:
            probe, self._jlink = self._jlink, None
            started, self._rtt_started = self._rtt_started, False
            if probe is not None:
                try:
                    if started:
                        probe.rtt_stop()
                except Exception as exc:
                    errors.append(str(exc))
                finally:
                    try:
                        probe.close()
                    except Exception as exc:
                        errors.append(str(exc))
        return "；".join(errors)


class TcpRttTransport(_RttTransport):
    """连接已有 RTT Server，不占用探针、不依赖 pylink-square。"""

    def __init__(self, host: str = "127.0.0.1", port: int = 19021, timeout: float = .05,
                 *, channel: int | None = None, rtt_address: int | None = None):
        super().__init__()
        if not host.strip() or type(port) is not int or not 1 <= port <= 65535:
            raise ValueError("请填写合法 TCP 地址和 1～65535 端口")
        _positive(timeout, "TCP超时")
        if channel is not None and (type(channel) is not int or not 0 <= channel <= 255):
            raise ValueError("RTT网络通道必须为0～255整数")
        if rtt_address is not None and (type(rtt_address) is not int or not 0 <= rtt_address <= 0xFFFFFFFF):
            raise ValueError("RTT控制块地址必须为uint32地址")
        self.channel, self.rtt_address = channel, rtt_address
        self.host, self.port, self.timeout = host, port, timeout
        self._socket = None
        self._idle_interval = 0.

    def connect(self) -> None:
        if self.is_connected:
            return
        self.disconnect()
        self._stop_evt = threading.Event()
        try:
            sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
            self._socket = sock
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(self.timeout)
            if self.channel is not None:
                # SEGGER 要求在建连100ms内选择通道；不让二进制数据落到默认终端通道0。
                config = f"$$SEGGER_TELNET_ConfigStr=RTTCh;{self.channel};"
                if self.rtt_address is not None:
                    config += f"SetRTTAddr;0x{self.rtt_address:08X};"
                sock.sendall((config + "$$").encode("ascii"))
            self._start_rx()
        except Exception as exc:
            self._fail(f"RTT TCP 连接失败：{exc}", self._stop_evt)
            raise RuntimeError(f"RTT TCP 连接失败：{exc}") from exc

    def _read(self):
        sock = self._socket
        if sock is None:
            return b""
        try:
            data = sock.recv(4096)
        except socket.timeout:
            return b""
        if data == b"":
            raise ConnectionError("RTT TCP 服务端已断开")
        return data

    def send(self, data: bytes) -> None:
        if not data:
            return
        event = self._stop_evt
        try:
            with self._send_lock:
                sock = self._socket
                if not self.is_connected or sock is None:
                    raise OSError("RTT TCP 未连接")
                sock.sendall(data)
        except Exception as exc:
            self._fail(f"RTT TCP 发送失败，连接已释放：{exc}", event)

    def _close_resource(self):
        with self._state_lock:
            sock, self._socket = self._socket, None
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            finally:
                try:
                    sock.close()
                except OSError as exc:
                    return str(exc)
        return ""
