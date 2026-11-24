from __future__ import annotations

from collections import deque
from dataclasses import dataclass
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
from servoscope.transport import BaseTransport, MockMotorTransport, SerialTransport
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
    vbus: float = 0.0
    temperature_c: float = 0.0
    rx_hz: float = 0.0
    stats: ProtocolStats | None = None
    reply_age_s: float = float("inf")
    hand_restart_required: bool = False
    hand_broadcast: bool = False


class ServoController:
    """Qt-independent central orchestrator connecting Transport, Protocol, RingBuffer, and ParamManager.

    Incoming bytes arrive on the transport's worker thread and update lock-protected state/buffers.
    The UI polls snapshots and queued events at a fixed 30~50Hz timer rate to prevent Qt event flooding.
    """

    def __init__(self, param_manager: ParamManager | None = None) -> None:
        self.param_manager = param_manager or ParamManager()
        self.ring_buffer = TelemetryRingBuffer(
            num_channels=max(8, len(self.param_manager.channels)),
            capacity=60_000,
        )
        self.signal_gen = ExcitationGenerator()
        self.protocol: BaseProtocol = DefaultBinaryProtocol()
        self.transport: BaseTransport | None = None

        self._lock = threading.RLock()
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
        self._native_pending: tuple[int, int | None] | None = None
        self._native_thread: threading.Thread | None = None
        self.device_id = 3
        self._last_reply = 0.0
        self._hand_restart_required = False
        self._hand_requested: int | None = None
        self._hand_acknowledged = False
        self._hand_broadcast = False
        self._native_poll_paused = False

    @property
    def is_connected(self) -> bool:
        return self.transport is not None and self.transport.is_connected

    @property
    def is_mock(self) -> bool:
        return isinstance(self.transport, MockMotorTransport) and self.is_connected

    def set_protocol(self, key: str) -> None:
        if self.is_connected:
            raise RuntimeError("请先断开串口再切换协议")
        cls = PROTOCOL_REGISTRY.get(key)
        if cls is None:
            raise KeyError(f"Unknown protocol: {key}")
        with self._lock:
            self.protocol = cls()
        self._push_log("INFO", f"Protocol switched to {self.protocol.name}")

    def connect_serial(self, port: str, baudrate: int) -> None:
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
        self.ring_buffer.clear()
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
        self._reset_rate_meter()
        if isinstance(self.protocol, G491Protocol):
            self.read_all_params()
            self._native_stop.clear()
            self._native_thread = threading.Thread(target=self._native_loop,
                                                   name="O30i串口轮询", daemon=True)
            self._native_thread.start()
            self._push_log("INFO", "原生串口：50 Hz 状态轮询；时间为主机收包时间，位置为整数 rad，电流为 |Iq|。")
        self._push_log("INFO", f"Connected serial {port} @ {baudrate} bps ({self.protocol.name})")

    def connect_mock(self, telemetry_hz: float = 1000.0, add_noise: bool = True) -> None:
        self.disconnect()
        # Mock motor always speaks DefaultBinaryProtocol
        if not isinstance(self.protocol, DefaultBinaryProtocol):
            self.protocol = DefaultBinaryProtocol()
        else:
            self.protocol.reset()
        self.ring_buffer.clear()
        tr = MockMotorTransport(telemetry_hz=telemetry_hz, add_noise=add_noise)
        tr.set_callbacks(on_rx=self._on_rx_bytes, on_error=self._on_transport_error)
        tr.connect()
        self.transport = tr
        self._reset_rate_meter()
        self._push_log("INFO", f"Connected Mock Servo Simulator @ {telemetry_hz:.0f} Hz")
        # Auto-read all parameters so UI syncs with virtual servo immediately
        self.read_all_params()

    def disconnect(self) -> None:
        self.stop_excitation()
        self._native_stop.set()
        self._native_reply.set()
        if self._native_thread is not None:
            self._native_thread.join(timeout=0.7)
            self._native_thread = None
        with self._lock:
            self._native_queue.clear()
            self._native_pending = None
        if self.transport is not None:
            try:
                self.transport.disconnect()
            finally:
                self.transport = None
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
                # 未发出的位置目标只留最新一条，避免拖动时积压旧运动。
                if G491Protocol.request_key(data) == (0x32, 0x29):
                    self._native_queue = deque(frame for frame in self._native_queue
                        if G491Protocol.request_key(frame) != (0x32, 0x29))
                if len(self._native_queue) >= 256:
                    self._push_log("WARN", "串口命令队列已满，本次命令未发送")
                    return
                self._native_queue.append(data)
        else:
            self.transport.send(data)

    def _native_loop(self) -> None:
        while not self._native_stop.is_set() and self.is_connected:
            try:
                broadcast = False
                with self._lock:
                    frame = (self._native_queue.popleft() if self._native_queue else
                             None if self._native_poll_paused else self.protocol.encode_status())
                    if frame is not None:
                        broadcast = G491Protocol.is_broadcast_hand(frame)
                        self._native_pending = None if broadcast else G491Protocol.request_key(frame)
                        self._native_reply.clear()
                        self.transport.send(frame)
                        if not self.is_connected:
                            raise OSError("串口已断开，未确认请求发送")
                        if broadcast:
                            self._native_poll_paused = True
                if frame is None:
                    self._native_stop.wait(.02)
                    continue
                if broadcast:
                    self._push_log("INFO", "左右手广播已发送，不等待应答，也不宣称全部保存成功。"
                                   "请统一复位，再逐个按新 ID 读取手别验证。")
                    self._native_stop.wait(.15)
                elif not self._native_reply.wait(.35) and not self._native_stop.is_set():
                    self._push_log("WARN", "设备应答超时；命令不自动重发，请核对端口、ID 和接线")
                with self._lock:
                    self._native_pending = None
                self._native_stop.wait(.02)
            except Exception as exc:
                self._push_log("ERROR", f"串口轮询失败：{exc}")
                break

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
        self.stop_excitation()
        self._current_mode = ControlMode.DISABLED
        self._current_target = 0.0
        with self._lock:
            self._native_queue.clear()
            self._encode_send(self.protocol.encode_system_command, SystemCommand.ESTOP_DISABLE)
            if isinstance(self.protocol, G491Protocol):
                self.read_param(0x20)
        self._push_log("WARN", "已请求限流归零停机；需收到设备应答，不能替代硬件急停。")

    def enable_motor(self) -> None:
        if self._hand_restart_required:
            self._push_log("WARN", "请先复位电机并按新 ID 重连，再恢复限流。")
            return
        if self._encode_send(self.protocol.encode_system_command, SystemCommand.ENABLE):
            if isinstance(self.protocol, G491Protocol):
                self.read_param(0x20)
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
            self._push_log("INFO", "已请求保存三环增益到 Flash")

    def set_control_target(self, mode: ControlMode, target: float) -> None:
        if self._hand_restart_required and mode != ControlMode.DISABLED:
            self._push_log("WARN", "手别已请求修改，请复位电机并按新 ID 重新连接后再发送位置。")
            return
        if self._encode_send(self.protocol.encode_control_target, mode, target):
            self._current_mode = mode
            self._current_target = float(target)

    def read_param(self, param_id: int) -> None:
        self._encode_send(self.protocol.encode_param_read, param_id)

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
    def start_excitation(self, mode: ControlMode, config: SignalConfig) -> None:
        if self._hand_restart_required:
            self._push_log("WARN", "请先复位电机并按新 ID 重连，再启动位置激励。")
            return
        self.stop_excitation()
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
        if self._sig_thread is not None and self._sig_thread.is_alive():
            self._sig_thread.join(timeout=0.3)
        self._sig_thread = None

    def _excitation_loop(self, mode: ControlMode) -> None:
        while not self._sig_stop.is_set() and self.signal_gen.active and self.is_connected:
            val = self.signal_gen.evaluate(time.perf_counter())
            self.set_control_target(mode, val)
            self._sig_stop.wait(0.02)  # 50 Hz setpoint update

    # ------------------------------------------------------------------
    # RX Callbacks & UI Polling
    # ------------------------------------------------------------------
    def _on_rx_bytes(self, data: bytes) -> None:
        with self._lock:
            events = self.protocol.feed(data)
            if isinstance(self.protocol, G491Protocol) and self._native_pending in self.protocol.reply_keys:
                self._native_reply.set()
            now = time.perf_counter()
            for ev in events:
                if isinstance(ev, TelemetryFrame):
                    self._last_reply = now
                    self._state = ev.state
                    self._fault = ev.fault
                    self._vbus = ev.vbus
                    self._temp_c = ev.temperature_c
                    self.ring_buffer.append(ev.timestamp_s, ev.channels)
                    self._rx_rate_count += 1
                elif isinstance(ev, ParamResponse):
                    if ev.ok:
                        self.param_manager.apply_device_value(ev.param_id, ev.value)
                    self._param_updates.append(ev)
                    if (isinstance(self.protocol, G491Protocol) and ev.param_id == 0x1A
                            and self._hand_requested is not None and self._hand_acknowledged):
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
                            self._native_pending == (0x32, 0x1A) and ev.status == 0):
                        self._hand_acknowledged = True
                    if ev.status != 0:
                        self._log_queue.append(
                            (self._ts_str(), f"[WARN] Command 0x{ev.cmd_id:02X} NACK ({ev.status})")
                        )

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

    def get_snapshot(self) -> DeviceSnapshot:
        with self._lock:
            s = self.protocol.stats
            stats_copy = ProtocolStats(
                rx_frames=s.rx_frames,
                rx_bytes=s.rx_bytes,
                crc_errors=s.crc_errors,
                dropped_bytes=s.dropped_bytes,
                tx_frames=s.tx_frames,
                tx_bytes=s.tx_bytes,
            )
            return DeviceSnapshot(
                connected=self.is_connected,
                is_mock=self.is_mock,
                state=self._state,
                fault=self._fault,
                vbus=self._vbus,
                temperature_c=self._temp_c,
                rx_hz=self._rx_hz if self.is_connected and time.perf_counter() - self._last_reply < 1 else 0.0,
                reply_age_s=time.perf_counter() - self._last_reply if self._last_reply else float("inf"),
                stats=stats_copy,
                hand_restart_required=self._hand_restart_required,
                hand_broadcast=self._hand_broadcast,
            )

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
