"""O30i 5 路蜗轮蜗杆磨合与手动找零核心引擎（仅位置环/速度环，无主观判定）。"""
import csv
import struct
import time
from dataclasses import dataclass, replace
from threading import Event, Lock, Thread


STATUS, READ, WRITE = 0x30, 0x31, 0x32
ZERO, HAND, CURR_LIM, VEL_LIM = 0x18, 0x1A, 0x20, 0x22
CTRL_MODE, VEL_TGT, POS_TGT = 0x25, 0x28, 0x29

RIGHT_IDS = (3, 7, 11, 15, 19)
LEFT_IDS = RIGHT_IDS[::-1]

POS_TOLERANCE_RAD = 6
MIN_POS_RAD = -1200
MAX_POS_RAD = 1200
MAX_CURR_MA = 1000
MAX_VEL_RAD_S = 1800
IDLE_AVG_WINDOW = 10


class SerialProtocol:
    """USART1 经典协议收发器（55 AA / AA 55，线程安全）。"""

    def __init__(self, port, timeout=0.05):
        self.port = port
        self.timeout = timeout
        self.lock = Lock()

    def _exchange(self, device_id, cmd, data=b"", cancel=None):
        body = bytes((len(data) + 1, device_id, cmd)) + data
        packet = b"\x55\xaa" + body + bytes((sum(body) & 0xFF,))
        with self.lock:
            if cancel is not None and cancel.is_set():
                return None
            if self.port.write(packet) != len(packet):
                raise OSError("串口写入不完整")
            deadline = time.monotonic() + self.timeout
            buf = bytearray()
            while time.monotonic() < deadline:
                buf.extend(self.port.read(max(1, min(128, getattr(self.port, "in_waiting", 0)))))
                while (offset := buf.find(b"\xaa\x55")) >= 0:
                    del buf[:offset]
                    if len(buf) < 5:
                        break
                    length, reply_id, reply_cmd = buf[2:5]
                    if length != {STATUS: 15, READ: 5, WRITE: 15}.get(reply_cmd):
                        del buf[0]
                        continue
                    size = length + 5
                    if len(buf) < size:
                        break
                    if sum(buf[2:size - 1]) & 0xFF != buf[size - 1]:
                        del buf[0]
                        continue
                    payload = bytes(buf[5:size - 1])
                    del buf[:size]
                    if (reply_id, reply_cmd) == (device_id, cmd) and (
                        cmd == STATUS or payload[:2] == data[:2]
                    ):
                        return payload
                else:
                    buf[:] = b"\xaa" if buf.endswith(b"\xaa") else b""
            raise TimeoutError(f"ID {device_id} 应答超时（0x{cmd:02X}）")

    def status(self, device_id, cancel=None):
        """查询单路实时状态，返回 (位置rad, 电流mA, 转速rpm, 原始故障码)。"""
        data = self._exchange(device_id, STATUS, cancel=cancel)
        if data is not None:
            position, current, rpm = struct.unpack_from("<hHh", data, 4)
            return position, current, rpm, data[13]
        return None

    def read_register(self, device_id, address):
        """读取单个 16 位寄存器。"""
        data = self._exchange(device_id, READ, struct.pack("<HB", address, 1))
        code = "<h" if address in (VEL_TGT, POS_TGT, 0x2A) else "<H"
        return struct.unpack_from(code, data, 2)[0]

    def write_register(self, device_id, address, value, cancel=None):
        """写入单个 16 位寄存器。"""
        self._exchange(device_id, WRITE, struct.pack("<HH", address, value & 0xFFFF), cancel)


@dataclass(frozen=True)
class RunInSettings:
    """找零、手动控制与自动磨合参数（不含任何合格判定阈值）。"""

    homing_mode: str = "position"       # "position" 或 "velocity"
    homing_curr_ma: int = 350           # 自动寻负零限流 (mA)
    homing_vel_rad_s: int = 250         # 自动寻负零速度 (rad/s)
    homing_stroke_rad: int = 600        # 位置找零单次负向推进量 (rad)
    manual_curr_ma: int = 450           # 手动拖动/点动限流 (mA)，可调大至 1000 冲卡点
    manual_vel_rad_s: int = 300         # 手动位置速度上限 / 速度点动转速 (rad/s)
    run_min_rad: int = 20               # 磨合下限 / 找零后回退位 (rad)
    run_max_rad: int = 400              # 默认磨合上限 (rad)，单路未设上限时生效
    run_vel_rad_s: int = 600            # 磨合速度 (rad/s)
    run_curr_ma: int = 500              # 磨合限流 (mA)
    dwell_ms: int = 200                 # 两端停顿时间 (ms)
    target_cycles: int = 50             # 目标次数；0 表示无限循环直到手动停止

    def __post_init__(self):
        if (
            self.homing_mode not in ("position", "velocity")
            or not (1 <= self.homing_curr_ma <= MAX_CURR_MA)
            or not (1 <= self.manual_curr_ma <= MAX_CURR_MA)
            or not (1 <= self.run_curr_ma <= MAX_CURR_MA)
            or not (1 <= self.homing_vel_rad_s <= MAX_VEL_RAD_S)
            or not (1 <= self.manual_vel_rad_s <= MAX_VEL_RAD_S)
            or not (1 <= self.run_vel_rad_s <= MAX_VEL_RAD_S)
            or not (10 <= self.homing_stroke_rad <= MAX_POS_RAD * 2)
            or not (MIN_POS_RAD <= self.run_min_rad <= MAX_POS_RAD)
            or not (MIN_POS_RAD <= self.run_max_rad <= MAX_POS_RAD)
            or self.run_max_rad <= self.run_min_rad + 2 * POS_TOLERANCE_RAD
            or self.dwell_ms < 0
            or self.target_cycles < 0
        ):
            raise ValueError("参数超出允许范围")


@dataclass
class Motor:
    """单路电机客观遥测与运行状态。"""

    device_id: int
    online: bool = False
    state: str = "未连"
    position_rad: int | None = None
    current_ma: int | None = None
    avg_current_ma: float | None = None
    rpm: int | None = None
    fault: int = 0
    zeroed: bool = False
    upper_limit_rad: int | None = None
    cycles: int = 0
    error: str = ""
    phase: str = ""
    target: int = 0
    since: float = 0.0
    still_since: float | None = None
    still_min: int = 0
    still_max: int = 0
    high_current_since: float | None = None
    current_sum: int = 0
    samples: int = 0
    idle_window: tuple = ()


class RunInEngine:
    """5 路电机手动找零、自动寻负零与往复磨合调度器。"""

    def __init__(self, port, settings=None, *, clock=time.monotonic, timeout=0.05):
        self.protocol = SerialProtocol(port, timeout)
        self.settings = settings or RunInSettings()
        self.clock = clock
        self.motors = {device_id: Motor(device_id) for device_id in RIGHT_IDS}
        self.hand = None
        self.selected_ids = set(RIGHT_IDS)
        self._cancel = Event()
        self._thread = None
        self._active_settings = self.settings

    @property
    def device_ids(self):
        return LEFT_IDS if self.hand == "left" else RIGHT_IDS

    @property
    def busy(self):
        return any(motor.phase for motor in self.motors.values()) or (
            self._thread is not None and self._thread.is_alive()
        )

    def _get_motor(self, device_id):
        if device_id not in self.motors:
            raise ValueError(f"未知电机 ID: {device_id}")
        return self.motors[device_id]

    def _apply_telemetry(self, motor, pos, current, rpm, fault, *, update_idle_avg=True):
        motor.online = True
        motor.position_rad = pos
        motor.current_ma = current
        motor.rpm = rpm
        motor.fault = fault
        if update_idle_avg:
            window = (*motor.idle_window[-(IDLE_AVG_WINDOW - 1):], current)
            motor.idle_window = window
            motor.avg_current_ma = sum(window) / len(window)

    def scan(self):
        """扫描 5 路电机在线状态并自动识别左右手。"""
        if self.busy:
            raise RuntimeError("请先停止当前自动任务后再扫描")
        self.hand = None
        for motor in self.motors.values():
            try:
                reply = self.protocol.status(motor.device_id)
            except OSError:
                motor.online = False
                motor.state = "未连"
                motor.error = ""
                motor.fault = 0
                motor.position_rad = motor.current_ma = motor.avg_current_ma = motor.rpm = None
                motor.idle_window = ()
                continue
            pos, current, rpm, fault = reply
            self._apply_telemetry(motor, pos, current, rpm, fault, update_idle_avg=True)
            motor.state = "故障" if fault else "就绪"
            motor.error = f"故障 0x{fault:02X}" if fault else ""
            if self.hand is None:
                try:
                    hand = self.protocol.read_register(motor.device_id, HAND)
                except OSError:
                    continue
                self.hand = {0: "right", 1: "left"}.get(hand)
        return self.hand

    def refresh_status(self):
        """空闲时轻轮询刷新在线电机实时位置、电流、均值和故障码。"""
        if self.busy:
            return
        for device_id in self.device_ids:
            motor = self.motors[device_id]
            if not motor.online:
                continue
            try:
                reply = self.protocol.status(device_id)
            except OSError:
                motor.online = False
                motor.state = "未连"
                motor.error = "通信中断"
                continue
            if reply is None:
                continue
            pos, current, rpm, fault = reply
            self._apply_telemetry(motor, pos, current, rpm, fault, update_idle_avg=True)
            if fault:
                motor.state = "故障"
                motor.error = f"故障 0x{fault:02X}"
            else:
                motor.state = "就绪"
                if motor.error.startswith("故障 "):
                    motor.error = ""

    def snapshot(self):
        """返回按当前左右手顺序排列的 5 路状态只读快照。"""
        return tuple(replace(self.motors[device_id]) for device_id in self.device_ids)

    # ------------------------------------------------------------------
    # 手动位置环 / 速度环 / 定零 / 设上限（严禁直接写 Iq）
    # ------------------------------------------------------------------

    def move_position(self, device_id, target_rad, curr_lim_ma=None, vel_lim_rad_s=None):
        """手动位置环移动（-1200 ~ +1200 rad），仅使用位置闭环。"""
        if self.busy:
            raise RuntimeError("自动任务运行中，请先停止后再手动控制")
        target = int(target_rad)
        if not (MIN_POS_RAD <= target <= MAX_POS_RAD):
            raise ValueError(f"目标位置超出范围（{MIN_POS_RAD} ~ {MAX_POS_RAD} rad）")
        curr = self.settings.manual_curr_ma if curr_lim_ma is None else int(curr_lim_ma)
        vel = self.settings.manual_vel_rad_s if vel_lim_rad_s is None else int(vel_lim_rad_s)
        if not (1 <= curr <= MAX_CURR_MA) or not (1 <= vel <= MAX_VEL_RAD_S):
            raise ValueError("限流或速度超出允许范围")
        motor = self._get_motor(device_id)
        self.protocol.write_register(device_id, VEL_LIM, vel)
        self.protocol.write_register(device_id, CURR_LIM, curr)
        self.protocol.write_register(device_id, CTRL_MODE, 0)
        self.protocol.write_register(device_id, POS_TGT, target)
        motor.target = target
        motor.error = ""

    def move_velocity(self, device_id, vel_rad_s, curr_lim_ma=None):
        """手动速度环运行/点动（-1800 ~ +1800 rad/s），仅使用速度闭环。"""
        if self.busy:
            raise RuntimeError("自动任务运行中，请先停止后再手动控制")
        vel = int(vel_rad_s)
        if not (-MAX_VEL_RAD_S <= vel <= MAX_VEL_RAD_S):
            raise ValueError(f"目标速度超出范围（{-MAX_VEL_RAD_S} ~ {MAX_VEL_RAD_S} rad/s）")
        curr = self.settings.manual_curr_ma if curr_lim_ma is None else int(curr_lim_ma)
        if not (1 <= curr <= MAX_CURR_MA):
            raise ValueError("限流超出允许范围")
        motor = self._get_motor(device_id)
        self.protocol.write_register(device_id, CURR_LIM, curr)
        self.protocol.write_register(device_id, CTRL_MODE, 2)
        self.protocol.write_register(device_id, VEL_TGT, vel)
        motor.target = vel
        motor.error = ""

    def stop_velocity(self, device_id):
        """速度环刹停（写 VEL_TGT=0），不卸力。"""
        self._get_motor(device_id)
        self.protocol.write_register(device_id, CTRL_MODE, 2)
        self.protocol.write_register(device_id, VEL_TGT, 0)

    def cut_power(self, device_id):
        """单路卸力（写 CURR_LIM=0）。"""
        motor = self._get_motor(device_id)
        error = self._cut_power(motor)
        if error:
            motor.error = error
            raise OSError(error)
        if not motor.fault:
            motor.state = "就绪"

    def set_zero(self, device_id):
        """手动定零：向单路发送 0x18=1，将当前机械位置设为 0 rad。"""
        if self.busy:
            raise RuntimeError("自动任务运行中，请先停止后再定零")
        motor = self._get_motor(device_id)
        self.protocol.write_register(device_id, ZERO, 1)
        motor.zeroed = True
        motor.error = ""
        try:
            reply = self.protocol.status(device_id)
            if reply is not None:
                self._apply_telemetry(motor, *reply, update_idle_avg=True)
                motor.state = "故障" if motor.fault else "就绪"
        except OSError:
            pass

    def set_zero_many(self, device_ids=None):
        """同时定零：对指定列表（默认已勾选在线电机）逐路发送 0x18=1。"""
        if self.busy:
            raise RuntimeError("自动任务运行中，请先停止后再定零")
        targets = self._resolve_targets(device_ids)
        for motor in targets:
            self.set_zero(motor.device_id)

    def set_upper_limit(self, device_id, limit_rad=None):
        """记录单路磨合上限；未传值时取当前实测位置。"""
        motor = self._get_motor(device_id)
        value = motor.position_rad if limit_rad is None else int(limit_rad)
        if value is None:
            raise ValueError("当前位置未知，请先扫描电机")
        if not (MIN_POS_RAD <= value <= MAX_POS_RAD):
            raise ValueError(f"上限超出范围（{MIN_POS_RAD} ~ {MAX_POS_RAD} rad）")
        motor.upper_limit_rad = value

    # ------------------------------------------------------------------
    # 自动寻负零（支持单路分别找零 / 多路同时找零）与自动往复磨合
    # ------------------------------------------------------------------

    def _resolve_targets(self, device_ids):
        ids = self.device_ids if device_ids is None else tuple(device_ids)
        selected = [
            self.motors[i]
            for i in ids
            if i in self.motors and self.motors[i].online
            and (device_ids is not None or i in self.selected_ids)
        ]
        if not selected:
            raise ValueError("请勾选至少一路在线电机")
        return selected

    def _motor_run_upper(self, motor, settings):
        if motor.upper_limit_rad is not None and (
            motor.upper_limit_rad > settings.run_min_rad + 2 * POS_TOLERANCE_RAD
        ):
            return motor.upper_limit_rad
        return settings.run_max_rad

    def start_homing(self, device_ids=None, *, background=True):
        """启动负向自动找零；传单个 [id] 为单路找零，传 None 为勾选多路同时找零。"""
        self._start("home", device_ids, background)

    def start_run_in(self, device_ids=None, *, background=True):
        """启动自动往复磨合（支持人工定零后直接开始，不强制自动找零）。"""
        self._start("run", device_ids, background)

    def _start(self, operation, device_ids, background):
        if self.busy:
            raise RuntimeError("已有自动任务正在执行")
        selected = self._resolve_targets(device_ids)
        self._active_settings = self.settings
        self._cancel.clear()
        for motor in selected:
            motor.phase = operation
            motor.error = ""
            motor.cycles = 0
            motor.current_sum = 0
            motor.samples = 0
            motor.still_since = motor.high_current_since = None
            if operation == "home":
                motor.zeroed = False
                motor.state = "寻零中"
            else:
                motor.state = "磨合中"
        if background:
            self._thread = Thread(target=self._loop, daemon=True)
            self._thread.start()

    def _loop(self):
        while any(motor.phase for motor in self.motors.values()) and not self._cancel.is_set():
            self.poll_once()
            self._cancel.wait(0.02)

    def _write(self, motor, address, value):
        self.protocol.write_register(motor.device_id, address, value, self._cancel)

    def _move(self, motor, phase, target):
        velocity = self._active_settings.homing_mode == "velocity" and phase == "negative"
        if phase in ("negative", "park", "approach"):
            self._write(motor, CTRL_MODE, 2 if velocity else 0)
        self._write(motor, VEL_TGT if velocity else POS_TGT, target)
        motor.phase = phase
        motor.target = target
        motor.since = self.clock()
        motor.still_since = motor.high_current_since = None

    def _cut_power(self, motor):
        try:
            self.protocol.write_register(motor.device_id, CURR_LIM, 0)
        except OSError:
            motor.online = False
            return "停机未确认"
        return ""

    def emergency_stop(self):
        """紧急停止：取消自动任务并对所有在线/活动电机写 CURR_LIM=0 卸力。"""
        self._cancel.set()
        active = {motor.device_id for motor in self.motors.values() if motor.phase}
        ids = [i for i in self.device_ids if self.motors[i].online or i in active]
        for device_id in ids:
            motor = self.motors[device_id]
            was_online = motor.online
            error = self._cut_power(motor)
            if error and (was_online or motor.phase):
                motor.state = "故障"
                motor.error = error
        if self._thread is not None:
            self._thread.join()
            self._thread = None
        for device_id in active:
            motor = self.motors[device_id]
            motor.phase = ""
            if motor.state != "故障":
                motor.state = "就绪"

    def stop(self):
        self.emergency_stop()

    @staticmethod
    def _at_limit(motor, now, pos, current, rpm):
        if abs(rpm) >= 50:
            motor.still_since = motor.high_current_since = None
            return False
        if motor.still_since is None or max(motor.still_max, pos) - min(motor.still_min, pos) >= 2:
            motor.still_since, motor.still_min, motor.still_max = now, pos, pos
        else:
            motor.still_min = min(motor.still_min, pos)
            motor.still_max = max(motor.still_max, pos)
        if current >= 220:
            if motor.high_current_since is None:
                motor.high_current_since = now
        else:
            motor.high_current_since = None
        return any(
            start is not None and now - start >= 0.2
            for start in (motor.still_since, motor.high_current_since)
        )

    def poll_once(self):
        """推进一轮活动电机状态机；关闭后台线程时可用于单元测试步进。"""
        for device_id in self.device_ids:
            motor = self.motors[device_id]
            if self._cancel.is_set():
                return
            if not motor.phase:
                continue
            try:
                reply = self.protocol.status(motor.device_id, self._cancel)
                if reply is not None:
                    self._advance(motor, *reply)
            except (OSError, ValueError) as exc:
                if not self._cancel.is_set():
                    error = self._cut_power(motor)
                    if isinstance(exc, OSError):
                        motor.online = False
                    motor.phase = ""
                    motor.state = "故障"
                    motor.error = f"{exc}，{error}" if error else str(exc)

    def _advance(self, motor, pos, current, rpm, fault):
        self._apply_telemetry(motor, pos, current, rpm, fault, update_idle_avg=(motor.phase not in ("up", "down")))
        if fault:
            raise ValueError(f"故障 0x{fault:02X}")
        s = self._active_settings
        phase = motor.phase
        now = self.clock()

        if phase == "home":
            self._write(motor, CURR_LIM, 0)
            self._write(motor, VEL_LIM, s.homing_vel_rad_s)
            neg_target = (
                -s.homing_vel_rad_s
                if s.homing_mode == "velocity"
                else max(MIN_POS_RAD, pos - s.homing_stroke_rad)
            )
            self._move(motor, "negative", neg_target)
            self._write(motor, CURR_LIM, s.homing_curr_ma)
            motor.since = self.clock()
        elif phase == "negative":
            timeout_s = max(10.0, s.homing_stroke_rad / s.homing_vel_rad_s + 5.0)
            if now - motor.since > timeout_s:
                raise ValueError("寻负限位超时")
            if not self._at_limit(motor, now, pos, current, rpm):
                return
            self._write(motor, ZERO, 1)
            motor.zeroed = True
            park_pos = max(0, s.run_min_rad)
            if park_pos > POS_TOLERANCE_RAD:
                self._move(motor, "park", park_pos)
            else:
                self._write(motor, CURR_LIM, 0)
                motor.phase = ""
                motor.state = "就绪"
        elif phase == "run":
            self._write(motor, CURR_LIM, 0)
            self._write(motor, VEL_LIM, s.run_vel_rad_s)
            self._move(motor, "approach", s.run_min_rad)
            self._write(motor, CURR_LIM, s.run_curr_ma)
            motor.since = self.clock()
        elif phase in ("wait_high", "wait_low"):
            if now - motor.since >= s.dwell_ms / 1000.0:
                if phase == "wait_high":
                    self._move(motor, "down", s.run_min_rad)
                elif s.target_cycles > 0 and motor.cycles >= s.target_cycles:
                    self._write(motor, CURR_LIM, 0)
                    motor.phase = ""
                    motor.state = "就绪"
                else:
                    self._move(motor, "up", self._motor_run_upper(motor, s))
        else:
            if now - motor.since > 15.0:
                raise ValueError("单程超时（15 秒）")
            if phase in ("up", "down"):
                motor.current_sum += current
                motor.samples += 1
                motor.avg_current_ma = motor.current_sum / motor.samples
            if abs(pos - motor.target) > POS_TOLERANCE_RAD or abs(rpm) >= 50:
                return
            if phase == "park":
                self._write(motor, CURR_LIM, 0)
                motor.phase = ""
                motor.state = "就绪"
            elif phase == "approach":
                self._move(motor, "up", self._motor_run_upper(motor, s))
            elif phase == "up":
                motor.phase = "wait_high"
                motor.since = now
            else:
                self._record_cycle(motor)
                motor.phase = "wait_low"
                motor.since = now

    @staticmethod
    def _record_cycle(motor):
        motor.avg_current_ma = motor.current_sum / max(motor.samples, 1)
        motor.current_sum = 0
        motor.samples = 0
        motor.cycles += 1

    def export_csv(self, path):
        """仅导出客观运行数据，不含主观合格判定列。"""
        with open(path, "w", newline="", encoding="utf-8-sig") as file:
            writer = csv.writer(file)
            writer.writerow((
                "电机 ID",
                "状态",
                "实时位置 (rad)",
                "已设上限 (rad)",
                "实时电流 (mA)",
                "电流均值 (mA)",
                "实时转速 (rpm)",
                "完成次数",
                "故障码",
                "备注",
            ))
            for motor in self.snapshot():
                avg_str = "" if motor.avg_current_ma is None else f"{motor.avg_current_ma:.1f}"
                fault_str = f"0x{motor.fault:02X}" if motor.fault else "0x00"
                writer.writerow((
                    motor.device_id,
                    motor.state,
                    motor.position_rad,
                    motor.upper_limit_rad,
                    motor.current_ma,
                    avg_str,
                    motor.rpm,
                    motor.cycles,
                    fault_str,
                    motor.error,
                ))
