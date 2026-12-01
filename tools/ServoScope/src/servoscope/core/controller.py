from __future__ import annotations

from servoscope.protocol.f503_rtt import F503RttProtocol
from collections import deque
from dataclasses import dataclass, field, replace
import copy
import math
import threading
import time

from servoscope.protocol import (
    AckFrame,
    BaseProtocol,
    ControlMode,
    DefaultBinaryProtocol,
    MotorState,
    PROTOCOL_REGISTRY,
    ParamResponse,
    ProtocolStats,
    SystemCommand,
    TelemetryFrame,
    TriggerCaptureFrame,
    TriggerEdge,
)
from servoscope.transport import (BaseTransport, MockMotorTransport, SerialTransport,
                                  JLinkRttTransport, TcpRttTransport)
from servoscope.protocol.justfloat import JustFloatProtocol
from servoscope.transport.mock_transport import MockNativeBusTransport
from servoscope.protocol.g491 import G491Protocol

from .param_manager import ParamManager
from .ring_buffer import TelemetryRingBuffer
from .signal_gen import ExcitationGenerator, SignalConfig


@dataclass(slots=True)
class DeviceSnapshot:
    connected: bool = False
    is_mock: bool = False
    state: MotorState = MotorState.IDLE
    fault: int = 0
    vbus: float = float("nan")
    temperature_c: float = float("nan")
    rx_hz: float = 0.0
    stats: ProtocolStats | None = None
    reply_age_s: float = float("inf")
    hand_restart_required: bool = False
    hand_broadcast: bool = False

    device_id: int = 0
    online: bool = False
    latest_channels: tuple[float, ...] = (float("nan"),) * 8


@dataclass
class AxisContext:
    """每轴状态由控制器锁保护；波形缓冲具有自己的锁。"""

    device_id: int
    param_manager: ParamManager
    ring_buffer: TelemetryRingBuffer = field(default_factory=TelemetryRingBuffer)
    enabled: bool = True
    online: bool = False
    snapshot: DeviceSnapshot = field(default_factory=DeviceSnapshot)
    latest_channels: tuple[float, ...] = (float("nan"),) * 8
    timeout_streak: int = 0
    next_probe_time: float = 0.0
    latest_target: bytes | None = None
    last_reply: float = 0.0
    rx_hz: float = 0.0

    def __post_init__(self):
        if self.ring_buffer.num_channels < len(self.param_manager.channels):
            self.ring_buffer = TelemetryRingBuffer(max(8, len(self.param_manager.channels)))
        self.snapshot.device_id = self.device_id


class ServoController:
    """Qt-independent central orchestrator connecting Transport, Protocol, RingBuffer, and ParamManager.

    Incoming bytes arrive on the transport's worker thread and update lock-protected state/buffers.
    The UI polls snapshots and queued events at a fixed 30~50Hz timer rate to prevent Qt event flooding.
    """

    def __init__(self, param_manager: ParamManager | None = None) -> None:
        self._lock = threading.RLock()
        self.focused_id = 3
        self.axes: dict[int, AxisContext] = {3: AxisContext(3, param_manager or ParamManager())}
        self._bus_lock = threading.Lock()
        self._priority_queue: deque[bytes] = deque()
        self._axis_cursor = 0
        self.request_timeout_s = 0.04
        self.min_frame_interval_s = 0.0015
        self.offline_probe_interval_s = 1.0
        self._scanning = False
        self.estop_epoch = 0
        self._excitation_ids: list[int] = [3]
        self.signal_gen = ExcitationGenerator()
        self.protocol: BaseProtocol = DefaultBinaryProtocol()
        self.transport: BaseTransport | None = None
        self._transport_mode = "disconnected"

        self._state = MotorState.IDLE
        self._fault = 0
        self._vbus = 0.0
        self._temp_c = 0.0
        self._current_mode = ControlMode.DISABLED
        self._current_target = 0.0

        # Rate estimation
        self._rx_rate_count = 0
        self._rx_rate_t0 = time.perf_counter()
        self._rx_hz = 0.0

        # Thread-safe queues polled by UI
        self._log_queue: deque[tuple[str, str]] = deque(maxlen=500)
        self._param_updates: deque[ParamResponse] = deque(maxlen=256)
        self._trigger_captures: deque[TriggerCaptureFrame] = deque(maxlen=16)

        # Excitation worker
        self._sig_thread: threading.Thread | None = None
        self._sig_stop = threading.Event()
        self._native_queue: deque[bytes] = deque()
        self._native_stop = threading.Event()
        self._native_reply = threading.Event()
        self._native_pending: tuple[int, int, int | None] | None = None
        self._native_thread: threading.Thread | None = None
        self.device_id = 3
        self._last_reply = 0.0
        self._hand_restart_required = False
        self._hand_device_id = self.focused_id
        self._hand_requested: int | None = None
        self._hand_acknowledged = False
        self._hand_broadcast = False
        self._native_poll_paused = False
        self.pos_limit_enabled: bool = False
        self.pos_limit_min: float = 0.0
        self.pos_limit_max: float = 500.0

    @property
    def state_lock(self):
        """需要原子访问轴上下文或参数表时使用；持锁期间不得等待工作线程。"""
        return self._lock

    @property
    def device_id(self) -> int:
        return self.focused_id

    @device_id.setter
    def device_id(self, value: int) -> None:
        if value == self.focused_id:
            return
        if not self.is_connected and len(self.axes) == 1:
            self.set_active_ids([value])
        else:
            self.add_axis(value)
        self.set_focused_axis(value)

    @property
    def ring_buffer(self) -> TelemetryRingBuffer:
        return self.axes[self.focused_id].ring_buffer

    @property
    def param_manager(self) -> ParamManager:
        return self.axes[self.focused_id].param_manager

    @staticmethod
    def _validate_id(device_id: int) -> None:
        if type(device_id) is not int or not 1 <= device_id <= 254:
            raise ValueError("节点 ID 必须为 1～254")

    def _sync_active_ids(self) -> None:
        if isinstance(self.protocol, G491Protocol):
            self.protocol.device_id = self.focused_id
            self.protocol.active_ids = set(self.axes)

    def add_axis(self, device_id: int) -> None:
        self._validate_id(device_id)
        with self._lock:
            if device_id not in self.axes:
                pm = copy.deepcopy(self.param_manager)
                for meta in pm.params.values():
                    meta.synced = False
                    meta.device_value = meta.edit_value = meta.default
                self.axes[device_id] = AxisContext(device_id, pm)
            self._sync_active_ids()

    def remove_axis(self, device_id: int) -> None:
        with self._lock:
            if device_id not in self.axes:
                return
            if len(self.axes) == 1:
                raise ValueError("至少保留一个节点")
            del self.axes[device_id]
            if self.focused_id == device_id:
                self.focused_id = next(iter(self.axes))
            self._native_queue = deque(f for f in self._native_queue if f[3] != device_id)
            self._sync_active_ids()

    def set_active_ids(self, ids: list[int]) -> None:
        ids = list(dict.fromkeys(ids))
        if not ids:
            raise ValueError("至少选择一个节点")
        for device in ids:
            self._validate_id(device)
        with self._lock:
            for device in ids:
                self.add_axis(device)
            self.focused_id = self.focused_id if self.focused_id in ids else ids[0]
            for device in list(self.axes):
                if device not in ids:
                    self.remove_axis(device)
            self._sync_active_ids()

    def set_axis_enabled(self, device_id: int, enabled: bool) -> None:
        with self._lock:
            self.axes[device_id].enabled = bool(enabled)

    def set_focused_axis(self, device_id: int) -> None:
        with self._lock:
            if device_id not in self.axes:
                raise KeyError(device_id)
            self.focused_id = device_id
            self._sync_active_ids()

    def get_active_ids(self) -> list[int]:
        with self._lock:
            return list(self.axes)

    def get_axis_buffers(self) -> dict[int, TelemetryRingBuffer]:
        with self._lock:
            return {i: a.ring_buffer for i, a in self.axes.items()}

    def _axis_send(self, method, *args, device_id: int | None = None) -> bool:
        device_id = self.focused_id if device_id is None else device_id
        with self._lock:
            if device_id not in self.axes:
                raise KeyError(device_id)
            if isinstance(self.protocol, G491Protocol):
                return self._encode_send(lambda: method(*args, device_id=device_id))
            if len(self.axes) > 1:
                raise ValueError("该协议无总线 ID；多轴请使用原生协议或多轴 Mock")
            return self._encode_send(method, *args)

    @property
    def is_connected(self) -> bool:
        return self.transport is not None and self.transport.is_connected

    @property
    def is_mock(self) -> bool:
        return isinstance(self.transport, (MockMotorTransport, MockNativeBusTransport)) and self.is_connected

    @property
    def data_origin(self) -> str:
        if self.is_mock:
            return "simulation"
        return "device" if self.is_connected else "disconnected"

    @property
    def data_origin_description(self) -> str:
        return {
            "simulation": "通用模型演示：本地计算数据，非F503参数，非实机测量",
            "device": "设备通信回读：仅已成功回读的参数有效，不代表已完成电机参数辨识",
            "disconnected": "未连接设备：未读取项只有模板默认值；会话缓存也不是当前实测",
        }[self.data_origin]

    @property
    def is_rtt(self) -> bool:
        return self.transport_mode in ("rtt_jlink", "rtt_tcp")

    @property
    def transport_mode(self) -> str:
        """实时连接方式；异常断线后立即返回 disconnected。"""
        return self._transport_mode if self.is_connected else "disconnected"

    def connect_rtt(self, mode: str = "jlink", *, chip_name: str = "GD32F503CE",
                    speed_khz: int = 4000, serial_no: str = "", up_channel: int = 1,
                    down_channel: int = 1, rtt_address: int | None = None,
                    host: str = "127.0.0.1", port: int = 19021,
                    sample_rate_hz: float | None = None) -> None:
        """管理线程调用；原生协议复用调度器，其余协议仅接收固件推流。"""
        if mode not in ("jlink", "tcp"):
            raise ValueError("RTT 模式必须为 jlink 或 tcp")
        if sample_rate_hz is not None and (not math.isfinite(sample_rate_hz) or sample_rate_hz < 0):
            raise ValueError("采样率必须为有限非负数")
        if not isinstance(self.protocol, G491Protocol) and len(self.axes) > 1:
            raise ValueError("当前推流协议不含设备 ID，请仅保留一个轴或使用 G491 原生协议")
        if mode == "tcp" and isinstance(self.protocol, F503RttProtocol) and up_channel != down_channel:
            raise ValueError("F503 RTT网络连接的上下行通道必须相同")
        # 先检查构造参数，再释放旧连接，避免无效输入打断当前会话。
        tr = (JLinkRttTransport(chip_name=chip_name, speed_khz=speed_khz, serial_no=serial_no,
                               up_channel=up_channel, down_channel=down_channel,
                               rtt_address=rtt_address, reset_on_connect=False)
              if mode == "jlink" else TcpRttTransport(host=host, port=port,
                  **({"channel": up_channel, "rtt_address": rtt_address} if isinstance(self.protocol, F503RttProtocol) else {})))
        self.disconnect()
        with self._lock:
            if isinstance(self.protocol, JustFloatProtocol) and sample_rate_hz is not None:
                self.protocol.sample_rate_hz = sample_rate_hz
            self.protocol.reset()
            self._sync_active_ids()
            self._last_reply = 0.
            self._hand_restart_required = False
            self._hand_requested = None
            self._hand_acknowledged = False
            self._hand_broadcast = False
            self._native_poll_paused = False
            self._scanning = False
            for device, axis in self.axes.items():
                if device == self.focused_id:
                    axis.ring_buffer = TelemetryRingBuffer(max(8, len(axis.param_manager.channels)), capacity=200_000)
                else:
                    axis.ring_buffer.clear()
                axis.online = False
                axis.last_reply = 0.
                axis.rx_hz = 0.
                axis.timeout_streak = 0
                axis.next_probe_time = 0.
                axis.latest_channels = (float("nan"),) * 8
                axis.snapshot = DeviceSnapshot(device_id=device)
            self.transport = tr
            self._transport_mode = "rtt_" + mode
        tr.set_callbacks(on_rx=self._on_rx_bytes, on_error=self._on_transport_error)
        try:
            tr.connect()
            if not tr.is_connected:
                raise OSError("RTT 连接后立即断开，请检查目标与服务端")
            self._reset_rate_meter()
            if isinstance(self.protocol, G491Protocol):
                for device in self.get_active_ids():
                    for meta in self.axes[device].param_manager.ordered_params():
                        self.read_param(meta.param_id, device)
                self._native_stop.clear()
                self._native_thread = threading.Thread(target=self._native_loop, name="RTT原生协议轮询", daemon=True)
                self._native_thread.start()
            elif isinstance(self.protocol, F503RttProtocol):
                self._native_stop.clear()
                self._native_thread = threading.Thread(target=self._rtt_debug_loop, name="F503调试心跳", daemon=True)
                self._native_thread.start()
                self.read_all_params()
            self._push_log("INFO", f"已连接 RTT {mode}；协议 {self.protocol.name}；默认不复位目标")
        except Exception:
            self.disconnect()
            raise

    def _rtt_debug_loop(self):
        # 只有界面线程仍刷新且遥测新鲜时续租；卡死、暂停内核或断线后由下位机停止。
        while not self._native_stop.is_set() and self.is_connected:
            with self._lock:
                now = time.perf_counter()
                axis = self.axes[self.focused_id]
                fresh = axis.last_reply and now - axis.last_reply < .3
                ui_alive = now - getattr(self, "_ui_alive_at", now) < .3
                if fresh and ui_alive:
                    self._encode_send(self.protocol.encode_heartbeat)
            self._native_stop.wait(.1)

    def touch_debug_ui(self):
        self._ui_alive_at = time.perf_counter()

    def set_protocol(self, key: str) -> None:
        if self.is_connected:
            raise RuntimeError("请先断开串口再切换协议")
        cls = PROTOCOL_REGISTRY.get(key)
        if cls is None:
            raise KeyError(f"Unknown protocol: {key}")
        with self._lock:
            self.protocol = cls()
            from .param_manager import default_config_path
            path = (default_config_path().with_name("f503_rtt.yaml") if key == "f503_rtt" else
                    default_config_path().with_name("o30i.yaml") if key == "g491" else default_config_path())
            for axis in self.axes.values():
                axis.param_manager = ParamManager(path)
            self._sync_active_ids()
        self._push_log("INFO", f"Protocol switched to {self.protocol.name}")

    def connect_serial(self, port: str, baudrate: int) -> None:
        if not isinstance(self.protocol, G491Protocol) and len(self.axes) > 1:
            raise ValueError("该协议不含总线 ID；请使用原生协议，或只保留单轴")
        self.disconnect()
        self.protocol.reset()
        self._last_reply = 0.0
        self._hand_restart_required = False
        self._hand_requested = None
        self._hand_acknowledged = False
        self._hand_broadcast = False
        self._native_poll_paused = False
        self._state = MotorState.UNKNOWN
        self._fault = 0
        if isinstance(self.protocol, G491Protocol):
            self.protocol.device_id = self.device_id
        for axis in self.axes.values():
            axis.ring_buffer.clear()
            axis.online = False
            axis.last_reply = 0.0
            axis.timeout_streak = 0
            axis.next_probe_time = 0.0
            axis.latest_channels = (float("nan"),) * 8
            axis.snapshot = DeviceSnapshot(device_id=axis.device_id)
        self._sync_active_ids()
        tr = SerialTransport(port=port, baudrate=baudrate)
        tr.set_callbacks(on_rx=self._on_rx_bytes, on_error=self._on_transport_error)
        try:
            tr.connect()
            if not tr.is_connected:
                raise OSError("串口在打开后立即断开，请检查 USB 连接")
        except Exception:
            tr.disconnect()
            raise
        self.transport = tr
        self._transport_mode = "serial"
        self._reset_rate_meter()
        if isinstance(self.protocol, G491Protocol):
            for device_id in self.get_active_ids():
                for meta in self.axes[device_id].param_manager.ordered_params():
                    self.read_param(meta.param_id, device_id)
            self._native_stop.clear()
            self._native_thread = threading.Thread(target=self._native_loop,
                                                   name="O30i串口轮询", daemon=True)
            self._native_thread.start()
            self._push_log("INFO", "原生串口：多轴应答驱动轮询；时间为主机收包时间，位置为整数 rad，电流为 |Iq|。")
        self._push_log("INFO", f"Connected serial {port} @ {baudrate} bps ({self.protocol.name})")

    def connect_mock(self, telemetry_hz: float = 1000.0, add_noise: bool = True,
                     active_ids: list[int] | None = None, native: bool = False) -> None:
        self.disconnect()
        if active_ids is not None:
            self.set_active_ids(active_ids)
        if native or len(self.axes) > 1:
            if not isinstance(self.protocol, G491Protocol):
                self.set_protocol("g491")
            self.protocol = G491Protocol(self.device_id, set(self.axes))
            self.protocol.reset()
            self._hand_restart_required = False
            self._hand_broadcast = False
            self._hand_requested = None
            self._native_poll_paused = False
            tr = MockNativeBusTransport(self.get_active_ids(), add_noise=add_noise)
            tr.set_callbacks(on_rx=self._on_rx_bytes, on_error=self._on_transport_error)
            self.transport = tr
            self._transport_mode = "mock"
            for axis in self.axes.values():
                axis.ring_buffer.clear()
                axis.online = False
                axis.last_reply = 0.0
                axis.timeout_streak = 0
                axis.next_probe_time = 0.0
                axis.snapshot = DeviceSnapshot(device_id=axis.device_id)
            tr.connect()
            for device_id in self.get_active_ids():
                self.read_param(0x20, device_id)
            self._native_stop.clear()
            self._native_thread = threading.Thread(target=self._native_loop, name="多轴仿真总线", daemon=True)
            self._native_thread.start()
            return
        self._hand_restart_required = False
        self._hand_broadcast = False
        self._native_poll_paused = False
        for axis in self.axes.values():
            axis.last_reply = 0.0
            axis.online = False
        # 单轴保留原有完整三环二进制仿真。
        if type(self.protocol) is not DefaultBinaryProtocol:
            self.set_protocol("default_binary")
        else:
            self.protocol.reset()
        self.ring_buffer.clear()
        tr = MockMotorTransport(telemetry_hz=telemetry_hz, add_noise=add_noise)
        tr.set_callbacks(on_rx=self._on_rx_bytes, on_error=self._on_transport_error)
        tr.connect()
        self.transport = tr
        self._transport_mode = "mock"
        self._reset_rate_meter()
        self._push_log("INFO", f"Connected Mock Servo Simulator @ {telemetry_hz:.0f} Hz")
        # Auto-read all parameters so UI syncs with virtual servo immediately
        self.read_all_params()

    def disconnect(self) -> None:
        self.stop_excitation()
        if isinstance(self.protocol, F503RttProtocol) and self.is_connected:
            self._encode_send(self.protocol.encode_control_target, ControlMode.DISABLED, 0.)
        self._native_stop.set()
        self._native_reply.set()
        rtt = self.transport is not None and self._transport_mode in ("rtt_jlink", "rtt_tcp")
        if rtt:
            # 先中止 Down 缓冲写入和 RX，再等原生轮询退出，不能只丢弃线程引用。
            self.transport.disconnect()
        if self._native_thread is not None:
            self._native_thread.join(timeout=None if rtt else 0.7)
            self._native_thread = None
        with self._lock:
            self._native_queue.clear()
            self._priority_queue.clear()
            for axis in self.axes.values():
                axis.latest_target = None
                axis.online = False
            self._native_pending = None
        if self.transport is not None:
            try:
                if not rtt:
                    self.transport.disconnect()
            finally:
                self.transport = None
                self._transport_mode = "disconnected"
            self._push_log("INFO", "Disconnected")

    # ------------------------------------------------------------------
    # Commands (Host -> Device)
    # ------------------------------------------------------------------
    def send_raw(self, data: bytes) -> None:
        if not data or not self.is_connected or self.transport is None:
            return
        if isinstance(self.protocol, G491Protocol):
            if (len(data) < 6 or data[:2] != b"\x55\xaa" or
                    len(data) != data[2] + 5 or (sum(data[2:-1]) & 255) != data[-1] or
                    data[4] not in (0x30, 0x31, 0x32) or
                    (data[4] != 0x30 and len(data) < 9)):
                raise ValueError("原生发送需要一条完整的 55 AA 请求帧和正确累加校验")
            if data[3] == 0xFF and not G491Protocol.is_broadcast_hand(data):
                raise ValueError("广播只支持单独保存左右手，不能广播位置、查询或其他参数")
            with self._lock:
                if (self._hand_restart_required and data[4] == 0x32
                        and G491Protocol.request_key(data)[1] != 0x1A
                        and not (G491Protocol.request_key(data)[1] == 0x20 and data[7:9] == b"\x00\x00")):
                    raise ValueError("手别修改后请先复位重连，再写入命令")
                if data[3] != 255 and data[3] not in self.axes:
                    raise ValueError("发送 ID 不在激活节点集合中")
                if G491Protocol.request_key(data) == (0x32, 0x29):
                    if self._hand_restart_required:
                        raise ValueError("手别修改后请先复位重连")
                    self.axes[data[3]].latest_target = data
                    return
                if len(self._native_queue) >= max(256, len(self.axes) * 64):
                    self._push_log("WARN", "串口命令队列已满，本次命令未发送")
                    return
                self._native_queue.append(data)
        else:
            self.transport.send(data)

    def _next_native_frame(self) -> bytes | None:
        """每轴每轮最多一个事务；停机队列越过探活退避。"""
        if self._priority_queue:
            return self._priority_queue.popleft()
        if self._scanning:
            return None
        if self._native_queue and G491Protocol.is_broadcast_hand(self._native_queue[0]):
            return self._native_queue.popleft()
        ids = list(self.axes)
        now = time.perf_counter()
        for _ in ids:
            device = ids[self._axis_cursor % len(ids)]
            self._axis_cursor += 1
            axis = self.axes[device]
            if axis.timeout_streak >= 3 and now < axis.next_probe_time:
                continue
            if axis.timeout_streak >= 3:
                axis.next_probe_time = now + self.offline_probe_interval_s
                # 离线时只探活，不发积压运动或参数命令。
                if axis.enabled and not self._native_poll_paused:
                    return self.protocol.encode_status(device)
                continue
            if axis.latest_target is not None:
                frame, axis.latest_target = axis.latest_target, None
                return frame
            for frame in self._native_queue:
                if frame[3] == device:
                    self._native_queue.remove(frame)
                    return frame
            if axis.enabled and not self._native_poll_paused:
                return self.protocol.encode_status(device)
        return None

    def _native_transaction(self, frame: bytes, timeout_s: float) -> bool:
        """调用者持有总线锁；等待时释放状态锁，允许串口线程解析。"""
        broadcast = G491Protocol.is_broadcast_hand(frame)
        with self._lock:
            self._native_pending = None if broadcast else G491Protocol.request_key_with_id(frame)
            self._native_reply.clear()
            self.transport.send(frame)
            if broadcast:
                self._native_poll_paused = True
                self._push_log("INFO", "左右手广播已发送，不等待应答；自动轮询暂停，请统一复位验证。")
        received = True if broadcast else self._native_reply.wait(timeout_s)
        with self._lock:
            self._native_pending = None
            axis = self.axes.get(frame[3])
            if axis is not None and not received and not self._native_stop.is_set():
                axis.timeout_streak += 1
                if axis.timeout_streak >= 3:
                    axis.online = False
                    axis.latest_target = None
                    axis.next_probe_time = time.perf_counter() + self.offline_probe_interval_s
                self._push_log("WARN", f"ID {frame[3]} 设备应答超时；命令不自动重发")
        return received

    def _native_loop(self) -> None:
        while not self._native_stop.is_set() and self.is_connected:
            try:
                with self._bus_lock:
                    with self._lock:
                        frame = self._next_native_frame()
                    if frame is not None:
                        self._native_transaction(frame, self.request_timeout_s)
                interval = self.min_frame_interval_s if frame is not None else .005
                # Windows 的 Event.wait 短等待可能按系统时钟粒度放大；使用Python高精度短睡眠。
                if frame is not None and 0 <= interval <= .005:
                    time.sleep(interval)
                else:
                    self._native_stop.wait(interval)
            except Exception as exc:
                self._push_log("ERROR", f"串口轮询失败：{exc}")
                break

    def scan_bus(self, candidate_ids: list[int], timeout_s: float = .05) -> list[int]:
        if not isinstance(self.protocol, G491Protocol) or not self.is_connected:
            raise ValueError("请先连接原生串口或多轴 Mock")
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("扫描超时必须为正数")
        ids = list(dict.fromkeys(candidate_ids))
        for device in ids:
            self._validate_id(device)
        if self._hand_restart_required:
            raise ValueError("手别修改后请先复位重连，再扫描")
        with self._lock:
            if self._scanning:
                raise RuntimeError("总线扫描正在进行")
            self._scanning = True
        found = []
        try:
            with self._bus_lock:
                with self._lock:
                    saved_ids = self.protocol.active_ids
                    self.protocol.active_ids = set(ids) | set(self.axes)
                for device in ids:
                    if self._native_stop.is_set() or not self.is_connected:
                        break
                    # 扫描期间也优先处理新到的全局停机。
                    while True:
                        with self._lock:
                            urgent = self._priority_queue.popleft() if self._priority_queue else None
                        if urgent is None:
                            break
                        self._native_transaction(urgent, self.request_timeout_s)
                    if self._native_transaction(self.protocol.encode_status(device), timeout_s):
                        found.append(device)
        finally:
            with self._lock:
                self.protocol.active_ids = saved_ids if 'saved_ids' in locals() else set(self.axes)
                self._scanning = False
        return found

    def _encode_send(self, method, *args) -> bool:
        if not self.is_connected:
            self._push_log("WARN", "请先连接串口")
            return False
        try:
            with self._lock:
                frame = method(*args)
            self.send_raw(frame)
            return True
        except (ValueError, NotImplementedError) as exc:
            self._push_log("WARN", str(exc))
            return False

    def estop(self) -> None:
        with self._lock:
            self.estop_epoch += 1
        self.stop_excitation()
        self._current_mode = ControlMode.DISABLED
        self._current_target = 0.0
        with self._lock:
            self._native_queue.clear()
            self._priority_queue.clear()
            for device, axis in self.axes.items():
                axis.latest_target = None
                if isinstance(self.protocol, G491Protocol):
                    self._priority_queue.append(self.protocol.encode_system_command(SystemCommand.ESTOP_DISABLE, device_id=device))
            if isinstance(self.protocol, G491Protocol):
                for device in self.axes:
                    self._priority_queue.append(self.protocol.encode_param_read(0x20, device))
            else:
                self._encode_send(self.protocol.encode_system_command, SystemCommand.ESTOP_DISABLE)
        self._push_log("WARN", "已请求限流归零停机；需收到设备应答，不能替代硬件急停。")

    def enable_motor(self, device_id: int | None = None) -> None:
        if self._hand_restart_required:
            self._push_log("WARN", "请先复位电机并按新 ID 重连，再恢复限流。")
            return
        if self._axis_send(self.protocol.encode_system_command, SystemCommand.ENABLE, device_id=device_id):
            if isinstance(self.protocol, G491Protocol):
                self.read_param(0x20, device_id)
            self._push_log("INFO", "已请求恢复限流，原位置目标仍有效")

    def calibrate_motor(self) -> None:
        self.stop_excitation()
        if self._encode_send(self.protocol.encode_system_command, SystemCommand.CALIBRATE_MOTOR_ENCODER):
            self._push_log("INFO", "已请求电机/编码器校准")

    def clear_fault(self) -> None:
        if self._encode_send(self.protocol.encode_system_command, SystemCommand.CLEAR_FAULT):
            self._push_log("INFO", "已请求清故障")

    def save_flash(self) -> None:
        if self._encode_send(self.protocol.encode_system_command, SystemCommand.SAVE_TO_FLASH):
            self._push_log("INFO", "已请求保存位置P、速度PI到Flash；电流PI和轨迹参数目前只保留在RAM")

    def set_position_limits(self, enabled: bool, min_rad: float, max_rad: float) -> None:
        """配置单轴位置指令软限位（所有手动下发与波形激励均受此约束）。"""
        lo, hi = (min_rad, max_rad) if min_rad <= max_rad else (max_rad, min_rad)
        self.pos_limit_enabled = bool(enabled)
        self.pos_limit_min = float(lo)
        self.pos_limit_max = float(hi)

    def clamp_position_target(self, target: float) -> float:
        if not self.pos_limit_enabled:
            return target
        return max(self.pos_limit_min, min(self.pos_limit_max, target))

    def set_control_target(self, mode: ControlMode, target: float, device_id: int | None = None) -> bool:
        if self._hand_restart_required and mode != ControlMode.DISABLED:
            self._push_log("WARN", "手别已请求修改，请复位电机并按新 ID 重新连接后再发送位置。")
            return False
        if mode == ControlMode.POSITION and self.pos_limit_enabled:
            clamped = self.clamp_position_target(target)
            if isinstance(self.protocol, G491Protocol):
                clamped = float(round(clamped))
            if clamped != target:
                self._push_log(
                    "WARN",
                    f"位置目标 {target:g} 超出软限位 [{self.pos_limit_min:g}, {self.pos_limit_max:g}]，已限幅为 {clamped:g}",
                )
            target = clamped
        if isinstance(self.protocol, G491Protocol) and mode == ControlMode.VELOCITY:
            self._axis_send(self.protocol.encode_param_write, 0x25, 2, device_id=device_id)
        if self._axis_send(self.protocol.encode_control_target, mode, target, device_id=device_id):
            self._current_mode = mode
            self._current_target = float(target)
            return True
        return False

    def read_param(self, param_id: int, device_id: int | None = None) -> None:
        self._axis_send(self.protocol.encode_param_read, param_id, device_id=device_id)

    def read_all_params(self) -> None:
        for meta in self.param_manager.ordered_params():
            self.read_param(meta.param_id)

    def set_hand(self, hand: int, broadcast: bool = False) -> None:
        if not broadcast:
            self.write_param(0x1A, hand)
            return
        if not self.is_connected or not isinstance(self.protocol, G491Protocol):
            self._push_log("WARN", "请先连接电机原生串口")
            return
        try:
            frame = self.protocol.encode_hand(hand, True)
        except ValueError as exc:
            self._push_log("WARN", str(exc))
            return
        self.stop_excitation()
        with self._lock:
            self._native_queue.clear()
            for axis in self.axes.values():
                axis.latest_target = None
            self._hand_requested = None
            self._hand_acknowledged = False
            self._hand_restart_required = True
            self._hand_broadcast = True
            self.send_raw(frame)
        self._push_log("INFO", "已排队广播到本串口可到达的所有电机；没有单机应答，需统一复位验证。")

    def write_param(self, param_id: int, value: float) -> None:
        if isinstance(self.protocol, G491Protocol) and self._hand_restart_required and param_id != 0x1A:
            self._push_log("WARN", "手别修改后请先复位并按新 ID 重连，再修改其他参数。")
            return
        if isinstance(self.protocol, G491Protocol) and param_id == 0x1A:
            if not self.is_connected:
                self._push_log("WARN", "请先连接串口再保存左右手")
                return
            self.stop_excitation()
            with self._lock:
                self._native_queue.clear()
                for axis in self.axes.values():
                    axis.latest_target = None
                self._hand_device_id = self.focused_id
                self._hand_requested = int(value)
                self._hand_acknowledged = False
                self._hand_broadcast = False
                self._native_poll_paused = False
                self._hand_restart_required = True
            self._push_log("INFO", "保存手别会停机，当前仍使用旧 ID 应答；读回成功后请复位电机。")
        clamped = self.param_manager.set_edit_value(param_id, value)
        if self._encode_send(self.protocol.encode_param_write, param_id, clamped):
            if isinstance(self.protocol, G491Protocol):
                self.read_param(param_id)

    def write_modified_params(self) -> int:
        dirty = self.param_manager.dirty_params()
        for meta in dirty:
            self.write_param(meta.param_id, meta.edit_value)
        if dirty:
            self._push_log("INFO", f"Sent {len(dirty)} modified parameter(s)")
        return len(dirty)

    def arm_trigger_scope(
        self,
        channel_index: int,
        edge: TriggerEdge,
        threshold: float,
        sample_count: int = 512,
    ) -> None:
        self._encode_send(self.protocol.encode_trigger_arm,
                          channel_index, edge, threshold, sample_count)
        self._push_log(
            "INFO",
            f"Trigger Scope armed: CH{channel_index} {edge.name} @ {threshold:.3f} ({sample_count} pts)",
        )

    # ------------------------------------------------------------------
    # Excitation Signal Generator (50Hz command stream)
    # ------------------------------------------------------------------
    def start_excitation(self, mode: ControlMode, config: SignalConfig, device_ids: list[int] | None = None) -> None:
        if self._hand_restart_required:
            self._push_log("WARN", "请先复位电机并按新 ID 重连，再启动位置激励。")
            return
        self.stop_excitation()
        self._excitation_ids = list(device_ids) if device_ids is not None else [self.focused_id]
        for device in self._excitation_ids:
            if device not in self.axes:
                raise KeyError(device)
        if mode not in self.protocol.capabilities.supported_modes:
            raise ValueError("当前模式未支持，请补充协议或切 Mock 模式")
        self._current_mode = mode
        self.signal_gen.start(time.perf_counter(), config)
        self._sig_stop.clear()
        self._sig_thread = threading.Thread(
            target=self._excitation_loop, args=(mode,), name="ExcitationGen", daemon=True
        )
        self._sig_thread.start()
        self._push_log(
            "INFO",
            f"Excitation started: {config.waveform.value} amp={config.amplitude} "
            f"offset={config.offset} f={config.frequency_hz}Hz ({mode.name})",
        )

    def stop_excitation(self) -> None:
        self.signal_gen.stop()
        self._sig_stop.set()
        if self._sig_thread is not None and self._sig_thread.is_alive() and self._sig_thread is not threading.current_thread():
            self._sig_thread.join(timeout=0.3)
        self._sig_thread = None

    def _excitation_loop(self, mode: ControlMode) -> None:
        epoch = self.estop_epoch
        while not self._sig_stop.is_set() and self.signal_gen.active and self.is_connected:
            val = self.signal_gen.evaluate(time.perf_counter())
            if isinstance(self.protocol, G491Protocol):
                val = float(round(val))
            with self._lock:
                if self._sig_stop.is_set() or epoch != self.estop_epoch:
                    break
                ids = [i for i in self._excitation_ids if i in self.axes]
                self.set_multi_targets({i: val for i in ids}, mode)
            self._sig_stop.wait(0.02)  # 50 Hz setpoint update

    # ------------------------------------------------------------------
    # RX Callbacks & UI Polling
    # ------------------------------------------------------------------
    def _on_rx_bytes(self, data: bytes) -> None:
        with self._lock:
            events = self.protocol.feed(data)
            if isinstance(self.protocol, G491Protocol) and self._native_pending in self.protocol.reply_keys_with_id:
                self._native_reply.set()
            now = time.perf_counter()
            previous_replies = {device: axis.last_reply for device, axis in self.axes.items()}
            batch_counts: dict[int, int] = {}
            for ev in events:
                device = getattr(ev, "device_id", 0) or self.focused_id
                axis = self.axes.get(device)
                if axis is None:
                    continue
                if isinstance(ev, (TelemetryFrame, ParamResponse, AckFrame)):
                    axis.online = True
                    axis.timeout_streak = 0
                    axis.next_probe_time = 0.0
                if isinstance(ev, TelemetryFrame):
                    self._last_reply = now
                    self._state = ev.state
                    self._fault = ev.fault
                    self._vbus = ev.vbus
                    self._temp_c = ev.temperature_c
                    axis.ring_buffer.append(ev.timestamp_s, ev.channels)
                    batch_counts[device] = batch_counts.get(device, 0) + 1
                    axis.last_reply = now
                    axis.latest_channels = ev.channels
                    axis.snapshot = DeviceSnapshot(state=ev.state, fault=ev.fault, vbus=ev.vbus,
                                                   temperature_c=ev.temperature_c, device_id=device)
                    self._rx_rate_count += 1
                elif isinstance(ev, ParamResponse):
                    if ev.ok:
                        axis.param_manager.apply_device_value(ev.param_id, ev.value)
                    self._param_updates.append(ev)
                    if (isinstance(self.protocol, G491Protocol) and ev.param_id == 0x1A
                            and device == self._hand_device_id and self._hand_requested is not None and self._hand_acknowledged):
                        if ev.ok and ev.value == self._hand_requested:
                            self._log_queue.append((self._ts_str(),
                                f"[INFO] 手别已保存并读回：{'左手' if ev.value else '右手'}。"
                                "请复位电机后选择对应 ID 重连；ID 映射为 3↔19、7↔15、11不变。"))
                        else:
                            self._log_queue.append((self._ts_str(), "[WARN] 手别读回与请求不一致，请检查后重新保存。"))
                        self._hand_requested = None
                elif isinstance(ev, TriggerCaptureFrame):
                    self._trigger_captures.append(ev)
                    self._log_queue.append(
                        (
                            self._ts_str(),
                            f"[INFO] Trigger capture received: CH{ev.channel_index}, "
                            f"{len(ev.samples)} pts @ {ev.sample_rate_hz:.0f} Hz",
                        )
                    )
                elif isinstance(ev, AckFrame):
                    if (isinstance(self.protocol, G491Protocol) and
                            self._native_pending == (device, 0x32, 0x1A) and ev.status == 0):
                        self._hand_acknowledged = True
                    if ev.status != 0:
                        self._log_queue.append(
                            (self._ts_str(), f"[WARN] Command 0x{ev.cmd_id:02X} NACK ({ev.status})")
                        )

            # RTT 一次读取可能包含数百帧；按整批计数估算吞吐，避免同批 dt=0 产生虚假 MHz。
            for device, count in batch_counts.items():
                previous = previous_replies[device]
                if previous and now > previous:
                    axis = self.axes[device]
                    rate = count / (now - previous)
                    axis.rx_hz = rate if not axis.rx_hz else .9 * axis.rx_hz + .1 * rate
            dt = now - self._rx_rate_t0
            if dt >= 0.5:
                self._rx_hz = self._rx_rate_count / dt
                self._rx_rate_count = 0
                self._rx_rate_t0 = now

    def _on_transport_error(self, msg: str) -> None:
        self._push_log("ERROR", msg)

    def _reset_rate_meter(self) -> None:
        with self._lock:
            self._rx_rate_count = 0
            self._rx_rate_t0 = time.perf_counter()
            self._rx_hz = 0.0

    def _ts_str(self) -> str:
        return time.strftime("%H:%M:%S")

    def _push_log(self, level: str, message: str) -> None:
        with self._lock:
            self._log_queue.append((self._ts_str(), f"[{level}] {message}"))

    def get_snapshot(self, device_id: int | None = None) -> DeviceSnapshot:
        with self._lock:
            axis = self.axes[self.focused_id if device_id is None else device_id]
            age = time.perf_counter() - axis.last_reply if axis.last_reply else float("inf")
            return replace(axis.snapshot, connected=self.is_connected, is_mock=self.is_mock,
                           online=axis.online and self.is_connected and age < max(1., self.offline_probe_interval_s * 2),
                           device_id=axis.device_id, latest_channels=axis.latest_channels,
                           rx_hz=axis.rx_hz if self.is_connected and age < 1 else 0.,
                           reply_age_s=age, stats=replace(self.protocol.stats),
                           hand_restart_required=self._hand_restart_required,
                           hand_broadcast=self._hand_broadcast)

    def set_multi_targets(self, targets: dict[int, float], mode: ControlMode = ControlMode.POSITION) -> None:
        # 先校验整组，避免中途失败时仅部分轴接受目标。
        with self._lock:
            for device, value in targets.items():
                if device not in self.axes:
                    raise KeyError(device)
                if not math.isfinite(value):
                    raise ValueError("目标必须为有限数")
                if isinstance(self.protocol, G491Protocol):
                    self.protocol.encode_control_target(mode, value, device)
            for device, value in targets.items():
                self.set_control_target(mode, value, device)

    def enable_all_axes(self) -> None:
        for device in self.get_active_ids():
            self.enable_motor(device)

    def zero_all_targets(self) -> None:
        self.set_multi_targets({i: 0.0 for i in self.get_active_ids()})

    def stop_axis(self, device_id: int) -> None:
        with self._lock:
            self._excitation_ids = [i for i in self._excitation_ids if i != device_id]
            self.axes[device_id].latest_target = None
            self._native_queue = deque(f for f in self._native_queue if f[3] != device_id)
            if isinstance(self.protocol, G491Protocol):
                self._priority_queue.appendleft(self.protocol.encode_system_command(SystemCommand.ESTOP_DISABLE, device_id=device_id))
                self._priority_queue.append(self.protocol.encode_param_read(0x20, device_id))
            else:
                self._axis_send(self.protocol.encode_system_command, SystemCommand.ESTOP_DISABLE, device_id=device_id)

    def zero_position(self) -> None:
        if self._hand_restart_required:
            self._push_log("WARN", "手别修改后请先复位重连")
            return
        self._axis_send(self.protocol.encode_zero_position)

    def start_param_identification(self) -> None:
        self._encode_send(self.protocol.encode_param_id_start)

    def start_cogging_calibration(self) -> None:
        self._encode_send(self.protocol.encode_cogging_calib)

    def trajectory_move(self, target_pos: float, max_vel: float, max_accel: float) -> None:
        if self._hand_restart_required:
            return
        self._encode_send(self.protocol.encode_trajectory_move, target_pos, max_vel, max_accel)

    def drain_logs(self) -> list[tuple[str, str]]:
        with self._lock:
            items = list(self._log_queue)
            self._log_queue.clear()
            return items

    def drain_param_updates(self) -> list[ParamResponse]:
        with self._lock:
            items = list(self._param_updates)
            self._param_updates.clear()
            return items

    def drain_trigger_captures(self) -> list[TriggerCaptureFrame]:
        with self._lock:
            items = list(self._trigger_captures)
            self._trigger_captures.clear()
            return items

    def get_snapshots(self) -> dict[int, DeviceSnapshot]:
        with self._lock:
            return {i: self.get_snapshot(i) for i in self.axes}

    def get_comparison_data(self, dimension: str, device_ids: list[int], window_s: float = 5.) -> dict:
        output = {}
        buffers = self.get_axis_buffers()
        for device in device_ids:
            if device not in buffers:
                continue
            t, data = buffers[device].get_window(window_s)
            channel = {"position": 6, "velocity": 4, "current": 1}.get(dimension)
            values = data[5] - data[6] if dimension == "error" else data[channel] if channel is not None else None
            if values is None:
                raise ValueError("未知对比维度")
            output[device] = t, values
        return output
