"""不依赖 Qt 的伺服测试台、采集护栏与工程报告。"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field, is_dataclass
from pathlib import Path
import threading
import time
import math
import numpy as np

from servoscope.protocol import ControlMode, MotorState
from .analysis import (analyze_step_response, analyze_tracking_error, extract_sine_phasor,
                       summarize_bode, fit_friction_model, identify_inertia_and_friction,
                       analyze_cogging_map)
from .signal_gen import SignalConfig, WaveformType


@dataclass
class SafetyLimits:
    peak_current_a: float = 5.0
    tracking_error: float = 100.0
    telemetry_timeout_s: float = .5


@dataclass
class StepTestConfig:
    device_ids: list[int] = field(default_factory=list)
    origin: float = 0.0
    amplitude: float = 5.0
    settle_s: float = .5
    duration_s: float = 2.0
    max_overshoot_pct: float = 30.0
    max_steady_error: float = .2
    max_settling_s: float = 2.0
    safety: SafetyLimits = field(default_factory=SafetyLimits)
    mode: ControlMode = ControlMode.POSITION


@dataclass
class EnduranceConfig:
    device_ids: list[int] = field(default_factory=list)
    point_a: float = 0.0
    point_b: float = 5.0
    cycles: int = 10
    dwell_s: float = 1.0
    endpoint_tolerance: float = .2
    safety: SafetyLimits = field(default_factory=SafetyLimits)


@dataclass
class BodeTestConfig:
    device_ids: list[int] = field(default_factory=list)
    mode: ControlMode = ControlMode.VELOCITY
    frequencies_hz: list[float] = field(default_factory=lambda: [0.5, 1., 2., 5., 10.])
    amplitude: float = 5.0
    offset: float = 0.0
    settle_cycles: int = 2
    measure_cycles: int = 4
    safety: SafetyLimits = field(default_factory=SafetyLimits)


@dataclass
class IdentificationConfig:
    device_ids: list[int] = field(default_factory=list)
    kind: str = "inertia"
    speed: float = 10.0
    frequency_hz: float = .5
    duration_s: float = 10.0
    torque_constant: float | None = None
    safety: SafetyLimits = field(default_factory=SafetyLimits)


@dataclass
class TestResult:
    name: str
    passed: bool
    axes: dict[int, dict] = field(default_factory=dict)
    status: str = "完成"
    metadata: dict = field(default_factory=dict)


class TestCancelled(RuntimeError):
    """用户取消或全局停机。"""


class ServoTestRunner:
    """同一实例只运行一个任务；回调在工作线程执行，Qt 层必须使用信号转发。"""

    def __init__(self, controller, on_progress=None) -> None:
        self.controller = controller
        self.on_progress = on_progress or (lambda progress, status: None)
        self.result: TestResult | None = None
        self.results: list[TestResult] = []
        self._cancel = threading.Event()
        self._state_lock = threading.Lock()
        self._thread: threading.Thread | None = None
        self.running = False
        self._ids: list[int] = []
        self._limits = SafetyLimits()
        self._estop_epoch = 0
        self._checked_times: dict[int, float] = {}

    def cancel(self) -> None:
        self._cancel.set()
        if self.running:
            self.controller.estop()

    def join(self, timeout: float | None = None) -> bool:
        worker = self._thread
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout)
        return not self.running

    def start(self, test: str, config) -> threading.Thread:
        with self._state_lock:
            if self.running:
                raise RuntimeError("测试正在运行")
            self.running = True
            self._cancel.clear()
            self._thread = threading.Thread(target=self._execute, args=(test, config),
                                            name="伺服自动测试", daemon=True)
            self._thread.start()
            return self._thread

    def run(self, test: str, config) -> TestResult:
        with self._state_lock:
            if self.running:
                raise RuntimeError("测试正在运行")
            self.running = True
            self._cancel.clear()
        return self._execute(test, config)

    def run_step(self, config: StepTestConfig) -> TestResult:
        return self.run("step", config)

    def run_endurance(self, config: EnduranceConfig) -> TestResult:
        return self.run("endurance", config)

    def run_bode(self, config: BodeTestConfig) -> TestResult:
        return self.run("bode", config)

    def run_identification(self, config: IdentificationConfig) -> TestResult:
        return self.run("identification", config)

    def _execute(self, test, config) -> TestResult:
        moving = False
        origin = self.controller.data_origin
        source_description = self.controller.data_origin_description
        try:
            operations = {"step": self._step, "endurance": self._endurance,
                          "bode": self._bode, "identification": self._identification}
            if test not in operations:
                raise ValueError("未知测试")
            self._ids = list(config.device_ids or [self.controller.focused_id])
            if len(set(self._ids)) != len(self._ids) or any(i not in self.controller.get_active_ids() for i in self._ids):
                raise ValueError("测试节点必须为激活集合内的不重复 ID")
            self._limits = config.safety
            if any(not math.isfinite(v) or v <= 0 for v in asdict(self._limits).values()):
                raise ValueError("护栏阈值必须是正有限数")
            self._estop_epoch = self.controller.estop_epoch
            self._checked_times = {}
            self._preflight(test, config)
            self._test_mode = (getattr(config, "mode", ControlMode.POSITION) if test in ("step", "bode") else ControlMode.POSITION if test == "endurance" else ControlMode.VELOCITY)
            moving = True
            self._check()
            self.controller.stop_excitation()
            self.result = operations[test](config)
            self.result.metadata = {"config": asdict(config), "protocol": self.controller.protocol.name,
                                    "time_basis": "芯片微秒采样时标" if self.controller.protocol.name == "F503 单轴 RTT 调试" else "主机应答时间；群控为总线顺序发送，不保证物理同步"}
            self.on_progress(1., self.result.status)
        except Exception as exc:
            if moving:
                self.controller.estop()
            self.result = TestResult(test, False, status=str(exc))
            self.on_progress(0., str(exc))
        finally:
            if moving:
                # 测试结束后停机，防止正弦/往复保持最后的运动命令。
                self.controller.estop()
            with self._state_lock:
                self.running = False
        self.result.metadata.setdefault("data_source", origin)
        self.result.metadata.setdefault("source_description", source_description)
        self.result.metadata.setdefault("is_simulation", origin == "simulation")
        self.results.append(self.result)
        return self.result

    def _preflight(self, test, cfg):
        if not self.controller.is_connected:
            raise ValueError("请先连接设备或启动 Mock")
        if self.controller.get_snapshot().hand_restart_required:
            raise ValueError("手别修改后请先复位重连")
        if self.controller.get_snapshot().state == MotorState.CALIBRATING:
            raise ValueError("设备正在校准，请等校准完成、状态回到停机后再开始测试")
        caps = self.controller.protocol.capabilities
        mode = cfg.mode if test in ("step", "bode") else ControlMode.POSITION if test == "endurance" else ControlMode.VELOCITY
        if mode not in caps.supported_modes:
            raise ValueError("当前协议不支持所需模式，请补充协议或切 Mock 模式")
        if test == "identification" and not caps.supports_signed_iq:
            raise ValueError("该辨识需要有符号 Iq，请补充协议或切 Mock 模式")
        if test == "step":
            if not all(math.isfinite(v) for v in (cfg.origin, cfg.amplitude, cfg.settle_s, cfg.duration_s)) or cfg.amplitude == 0 or cfg.settle_s <= 0 or cfg.duration_s <= 0:
                raise ValueError("阶跃参数非法")
            self._validate_target(cfg.origin, mode)
            self._validate_target(cfg.origin + cfg.amplitude, mode)
        elif test == "endurance":
            if type(cfg.cycles) is not int or cfg.cycles <= 0 or not math.isfinite(cfg.dwell_s) or cfg.dwell_s <= 0:
                raise ValueError("往复次数和驻留时间必须为正")
            self._validate_target(cfg.point_a, mode)
            self._validate_target(cfg.point_b, mode)
        elif test == "bode":
            if not cfg.frequencies_hz or any(not math.isfinite(f) or f <= 0 or f >= 20 for f in cfg.frequencies_hz):
                raise ValueError("扫频需为 0～20Hz，受 50Hz 主机激励更新限制")
            if cfg.measure_cycles < 2 or cfg.settle_cycles < 0 or not math.isfinite(cfg.amplitude) or cfg.amplitude <= 0:
                raise ValueError("扫频幅值必须为正，至少采集两个周期")
            if mode == ControlMode.DISABLED:
                raise ValueError("停机模式无法扫频")
        elif test == "identification":
            if cfg.kind not in ("friction", "inertia", "cogging") or not math.isfinite(cfg.speed) or cfg.speed <= 0 or not math.isfinite(cfg.duration_s) or cfg.duration_s <= 0:
                raise ValueError("辨识类型、速度或时长非法")

    def _validate_target(self, value, mode):
        if not math.isfinite(value):
            raise ValueError("目标不是有限数")
        if mode == ControlMode.POSITION and not self.controller.protocol.capabilities.supports_float_position:
            if value != round(value) or not -32768 <= value <= 32767:
                raise ValueError("原生位置测试必须使用 int16 整数 rad")

    def _check(self):
        if self._cancel.is_set() or self.controller.estop_epoch != self._estop_epoch:
            raise TestCancelled("测试已取消/全局停机")
        for device in self._ids:
            snapshot = self.controller.get_snapshot(device)
            if not snapshot.connected or not snapshot.online or snapshot.reply_age_s > self._limits.telemetry_timeout_s:
                raise RuntimeError(f"ID {device} 遥测掉线，测试停机")
            channels = snapshot.latest_channels
            if snapshot.fault:
                raise RuntimeError(f"ID {device} 上报故障 {snapshot.fault}")
            if not math.isfinite(channels[1]) or not math.isfinite(channels[5]) or not math.isfinite(channels[6]):
                raise RuntimeError(f"ID {device} 缺少安全监测数据")
            # 每次检查覆盖上次检查以来的全部样本，避免漏掉两次检查间的电流尖峰。
            t, data = self.controller.get_axis_buffers()[device].get_window(self._limits.telemetry_timeout_s)
            newer = t > self._checked_times.get(device, float(t[-1]) if t.size else float("inf"))
            current = data[1, newer] if np.any(newer) else np.asarray([channels[1]])
            ref_idx, fb_idx = {ControlMode.TORQUE_IQ: (0, 1), ControlMode.VELOCITY: (3, 4)}.get(getattr(self, "_test_mode", ControlMode.POSITION), (5, 6))
            error = data[ref_idx, newer] - data[fb_idx, newer] if np.any(newer) else np.asarray([channels[ref_idx] - channels[fb_idx]])
            if not np.all(np.isfinite(current)) or not np.all(np.isfinite(error)):
                raise RuntimeError(f"ID {device} 缺少安全监测数据")
            if t.size:
                self._checked_times[device] = float(t[-1])
            if np.max(np.abs(current)) > self._limits.peak_current_a:
                raise RuntimeError(f"ID {device} 电流越限")
            if np.max(np.abs(error)) > self._limits.tracking_error:
                raise RuntimeError(f"ID {device} 跟踪误差越限")

    def _wait(self, duration, progress=0., text="采集中"):
        deadline = time.perf_counter() + duration
        self.on_progress(progress, text)
        while time.perf_counter() < deadline:
            self._check()
            self._cancel.wait(min(.005, max(0., deadline - time.perf_counter())))
        self._check()

    def _targets(self, value, mode=ControlMode.POSITION):
        with self.controller.state_lock:
            self._check()
            self.controller.set_multi_targets({i: value for i in self._ids}, mode)

    def _marks(self):
        return {i: self.controller.get_axis_buffers()[i].get_all()[0][-1] for i in self._ids}

    def _data(self, device, mark):
        t, data = self.controller.get_axis_buffers()[device].get_all()
        take = t > mark
        if np.count_nonzero(take) < 10:
            raise ValueError(f"ID {device} 采集样本不足")
        return t[take], data[:, take]

    def _step(self, cfg):
        self._targets(cfg.origin, cfg.mode)
        marks = self._marks()
        self._wait(cfg.settle_s, .1, "归位与静置")
        self._targets(cfg.origin + cfg.amplitude, cfg.mode)
        self._wait(cfg.duration_s, .4, "阶跃采集")
        output = {}
        for device in self._ids:
            t, data = self._data(device, marks[device])
            ref_idx, fb_idx = {ControlMode.TORQUE_IQ: (0, 1), ControlMode.VELOCITY: (3, 4)}.get(cfg.mode, (5, 6))
            step = analyze_step_response(t, data[fb_idx], data[ref_idx])
            tracking = analyze_tracking_error(t, data[ref_idx], data[fb_idx], data[1])
            passed = (step.overshoot_pct <= cfg.max_overshoot_pct and step.steady_state_error is not None
                      and abs(step.steady_state_error) <= cfg.max_steady_error
                      and step.settling_time_s is not None and step.settling_time_s <= cfg.max_settling_s)
            output[device] = dict(step=asdict(step), tracking=asdict(tracking), passed=passed)
        return TestResult("阶跃响应", all(r["passed"] for r in output.values()), output)

    def _endurance(self, cfg):
        records = {i: [] for i in self._ids}
        for cycle in range(cfg.cycles):
            for endpoint, target in (("A", cfg.point_a), ("B", cfg.point_b)):
                self._targets(target)
                marks = self._marks()
                self._wait(cfg.dwell_s, (cycle + (endpoint == "B") * .5) / cfg.cycles,
                           f"往复 {cycle + 1}/{cfg.cycles}，端点 {endpoint}")
                for device in self._ids:
                    t, data = self._data(device, marks[device])
                    tail = max(3, len(t) // 5)
                    records[device].append(dict(cycle=cycle + 1, endpoint=endpoint,
                                                error=float(target - np.mean(data[6, -tail:])),
                                                peak_current_a=float(np.nanmax(np.abs(data[1])))))
        output = {}
        for device, rows in records.items():
            repeatability = {}
            for endpoint in ("A", "B"):
                errors = np.array([r["error"] for r in rows if r["endpoint"] == endpoint])
                repeatability[endpoint] = dict(range=float(np.ptp(errors)), std=float(np.std(errors)))
            passed = all(abs(r["error"]) <= cfg.endpoint_tolerance for r in rows)
            output[device] = dict(records=rows, repeatability=repeatability, passed=passed,
                                  peak_current_a=max(r["peak_current_a"] for r in rows))
        return TestResult("往复耐久", all(r["passed"] for r in output.values()), output)

    def _bode(self, cfg):
        points = {i: [] for i in self._ids}
        reference, feedback = {ControlMode.POSITION: (5, 6), ControlMode.VELOCITY: (3, 4),
                               ControlMode.TORQUE_IQ: (0, 1)}.get(cfg.mode, (None, None))
        if reference is None:
            raise ValueError("该模式没有可用的参考/反馈通道")
        for index, frequency in enumerate(cfg.frequencies_hz):
            self._check()
            signal = SignalConfig(WaveformType.SINE, cfg.amplitude, cfg.offset, frequency)
            self.controller.start_excitation(cfg.mode, signal, self._ids)
            self._wait(cfg.settle_cycles / frequency, index / len(cfg.frequencies_hz), f"扫频 {frequency:g} Hz 稳定")
            marks = self._marks()
            self._wait(cfg.measure_cycles / frequency, (index + .5) / len(cfg.frequencies_hz), "锁相采集")
            self.controller.stop_excitation()
            for device in self._ids:
                t, data = self._data(device, marks[device])
                points[device].append(extract_sine_phasor(t, data[reference], data[feedback], frequency))
        return TestResult("扫频 Bode", True, {i: asdict(summarize_bode(p)) for i, p in points.items()})

    def _identification(self, cfg):
        if cfg.kind == "friction":
            datasets = {i: [] for i in self._ids}
            speeds = [-cfg.speed, -cfg.speed / 2, cfg.speed / 2, cfg.speed]
            for index, speed in enumerate(speeds):
                self._targets(speed, ControlMode.VELOCITY)
                self._wait(cfg.duration_s / 4 * .7, index / 4, "摩擦辨识：等待速度稳定")
                marks = self._marks()
                self._wait(cfg.duration_s / 4 * .3, (index + .7) / 4, "摩擦辨识：采集稳态电流")
                for device in self._ids:
                    datasets[device].append(self._data(device, marks[device]))
            output = {}
            for device, segments in datasets.items():
                velocity = np.concatenate([data[4] for _, data in segments])
                current = np.concatenate([data[1] for _, data in segments])
                output[device] = asdict(fit_friction_model(velocity, current))
            return TestResult("实时摩擦辨识", True, output)
        if cfg.kind == "cogging":
            self._targets(cfg.speed, ControlMode.VELOCITY)
            self._wait(min(1., cfg.duration_s / 4), .1, "齿槽分析：等待匀速")
        else:
            signal = SignalConfig(WaveformType.SINE, cfg.speed, 0., cfg.frequency_hz)
            self.controller.start_excitation(ControlMode.VELOCITY, signal, self._ids)
        marks = self._marks()
        self._wait(cfg.duration_s, .2, "实时辨识采集")
        self.controller.stop_excitation()
        data = {i: self._data(i, marks[i]) for i in self._ids}
        return self.analyze_recent(cfg.kind, self._ids, torque_constant=cfg.torque_constant, datasets=data)

    def analyze_recent(self, kind: str, device_ids: list[int] | None = None, window_s: float = 10.,
                       torque_constant: float | None = None, datasets=None) -> TestResult:
        """纯离线分析，不下发运动；datasets 可传入示波器的暂停或导入波形。"""
        if not self.controller.protocol.capabilities.supports_signed_iq:
            raise ValueError("原生协议仅有 |Iq|，该辨识需要有符号 Iq；请补充协议或切 Mock 模式")
        ids = device_ids or [self.controller.focused_id]
        output = {}
        for device in ids:
            t, data = datasets[device] if datasets is not None else self.controller.get_axis_buffers()[device].get_window(window_s)
            if kind == "friction":
                # 摩擦项应在准稳态速度上拟合，排除加速电流。
                if len(t) < 20:
                    raise ValueError("摩擦分析样本不足")
                acceleration = np.gradient(data[4].astype(float), t)
                mask = np.isfinite(acceleration) & (np.abs(acceleration) <= np.nanpercentile(np.abs(acceleration), 25))
                result = fit_friction_model(data[4, mask], data[1, mask])
            elif kind == "inertia":
                result = identify_inertia_and_friction(t, data[4], data[1], torque_constant)
            elif kind == "cogging":
                result = analyze_cogging_map(data[6], data[1])
            else:
                raise ValueError("请选择 friction / inertia / cogging")
            output[device] = asdict(result)
        result = TestResult("离线" + kind, True, output, metadata={"torque_constant": torque_constant,
            "data_source": "offline_unverified" if datasets is not None else self.controller.data_origin,
            "source_description": "离线输入：原始来源未核验，不自动认定为电机实测" if datasets is not None else self.controller.data_origin_description})
        if datasets is None:
            self.result = result
            self.results.append(result)
        return result

    def export_markdown_report(self, path) -> None:
        export_markdown_report(path, self.results)


def export_markdown_report(path, results) -> None:
    """递归输出指标和数据表，保留缺失值及失败原因。"""
    if isinstance(results, TestResult):
        results = [results]
    lines = ["# 伺服工程测试报告", "", "数据来源和时间基准见每项元数据；模型演示结果不作为实机性能或电机参数测量结论。", ""]
    def display(value):
        if isinstance(value, (float, np.floating)):
            return f"{value:.7g}" if math.isfinite(value) else "未提供"
        return str(value).replace("|", "\\|").replace("\n", " ")
    def render(value, level=3):
        if is_dataclass(value):
            value = asdict(value)
        if isinstance(value, np.ndarray):
            value = value.tolist()
        if isinstance(value, dict):
            scalar = {k: v for k, v in value.items() if not isinstance(v, (dict, list, np.ndarray))}
            if scalar:
                lines.extend(["| 指标 | 数值 |", "| --- | --- |"])
                lines.extend(f"| {display(k)} | {display(v)} |" for k, v in scalar.items())
                lines.append("")
            for k, v in value.items():
                if k not in scalar:
                    lines.extend(["#" * min(level, 6) + " " + display(k), ""])
                    render(v, level + 1)
        elif isinstance(value, list) and value and isinstance(value[0], dict):
            keys = list(value[0])
            lines.extend(["| " + " | ".join(keys) + " |", "| " + " | ".join(["---"] * len(keys)) + " |"])
            lines.extend("| " + " | ".join(display(row.get(k, "")) for k in keys) + " |" for row in value)
            lines.append("")
        else:
            lines.extend([display(value), ""])
    for result in results:
        lines.extend([f"## {result.name}：{'PASS' if result.passed else 'FAIL'}", "", result.status, ""])
        if result.metadata.get("data_source") == "simulation":
            lines.extend(["**模型演示结果：非实机测量，不代表当前F503或实际电机性能。**", ""])
        elif result.metadata.get("data_source") == "offline_unverified":
            lines.extend(["**离线输入数据来源未核验。**", ""])
        render({"测试配置": result.metadata, "各轴结果": result.axes})
    Path(path).write_text("\n".join(lines), encoding="utf-8")
