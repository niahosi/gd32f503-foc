"""伺服测试控件绑定；状态机、安全监测和算法均由核心模块执行。"""
from __future__ import annotations

from dataclasses import asdict
import json
from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QComboBox,
    QCheckBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QSpinBox,
    QSplitter,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)
from servoscope.protocol import ControlMode
from .中文界面 import translated_result
from servoscope.core.servo_tests import (
    BodeTestConfig,
    EnduranceConfig,
    IdentificationConfig,
    SafetyLimits,
    ServoTestRunner,
    StepTestConfig,
)


class ServoTestPanel(QWidget):
    progress = Signal(float, str)

    def __init__(self, controller, selected_ids=None, dataset_provider=None, parent=None):
        super().__init__(parent)
        self.controller = controller
        self.selected_ids = selected_ids or (lambda: [controller.focused_id])
        self.dataset_provider = dataset_provider
        self.runner = ServoTestRunner(controller, self.progress.emit)
        self._shown_result = None
        self._build_ui()
        self.progress.connect(self._progress)
        self.refresh()

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(6, 6, 6, 6)
        root.setSpacing(6)

        splitter = QSplitter(Qt.Orientation.Horizontal)

        # --- Left Column: Guardrails + Test Configs + Extensions + Actions ---
        left = QWidget()
        left.setMinimumWidth(400)
        left.setMaximumWidth(500)
        v_left = QVBoxLayout(left)
        v_left.setContentsMargins(0, 0, 4, 0)
        v_left.setSpacing(8)

        # Safety Guardrails Card
        safe_card = QFrame()
        safe_card.setObjectName("Card")
        v_safe = QVBoxLayout(safe_card)
        v_safe.setContentsMargins(10, 8, 10, 8)
        v_safe.setSpacing(6)

        lbl_safe = QLabel("测试安全护栏")
        lbl_safe.setObjectName("SectionTitle")
        v_safe.addWidget(lbl_safe)

        note = QLabel("默认只测试当前焦点轴；多轴主要用于实际工况观测。测试完成、取消或越限后自动停机。")
        note.setObjectName("MutedNote")
        note.setWordWrap(True)
        v_safe.addWidget(note)
        self.chk_group_test = QCheckBox("本次明确测试多路总控中勾选的轴")
        self.chk_group_test.setChecked(False)
        v_safe.addWidget(self.chk_group_test)

        grid_safe = QGridLayout()
        grid_safe.setSpacing(6)
        self.max_current = self._number(0.001, 1000, 1)
        self.max_error = self._number(0.001, 65535, 100)
        self.telemetry_timeout = self._number(0.05, 10, 0.5)
        for col, (title, widget) in enumerate(
            (
                ("电流上限 (A)", self.max_current),
                ("所测环路误差上限", self.max_error),
                ("遥测超时 (s)", self.telemetry_timeout),
            )
        ):
            lbl = QLabel(title)
            lbl.setObjectName("KpiTitle")
            grid_safe.addWidget(lbl, 0, col)
            grid_safe.addWidget(widget, 1, col)
        v_safe.addLayout(grid_safe)
        v_left.addWidget(safe_card)

        # Test Parameter Sub-Tabs
        self.test_tabs = QTabWidget()
        self._build_step()
        self._build_endurance()
        self._build_bode()
        self._build_identification()
        v_left.addWidget(self.test_tabs, 1)

        # Protocol Extended Commissioning Commands Card
        ext_card = QFrame()
        ext_card.setObjectName("Card")
        v_ext = QVBoxLayout(ext_card)
        v_ext.setContentsMargins(10, 8, 10, 8)
        v_ext.setSpacing(6)

        lbl_ext = QLabel("固件校准与操作")
        lbl_ext.setObjectName("SectionTitle")
        v_ext.addWidget(lbl_ext)

        ext_grid = QGridLayout()
        ext_grid.setSpacing(5)
        self.extension_buttons = []
        ext_defs = (
            ("机械记零", "supports_zero_position", self.controller.zero_position),
            ("电机/编码器校准", "supports_calibrate", self.controller.calibrate_motor),
            ("清故障", "supports_clear_fault", self.controller.clear_fault),
            ("固件参数辨识", "supports_param_id", self.controller.start_param_identification),
            ("齿槽校准", "supports_cogging_calib", self.controller.start_cogging_calibration),
        )
        for idx, (title, capability, action) in enumerate(ext_defs):
            button = QPushButton(title)
            button.clicked.connect(action)
            ext_grid.addWidget(button, idx // 3, idx % 3)
            self.extension_buttons.append((button, capability))
        v_ext.addLayout(ext_grid)
        v_left.addWidget(ext_card)

        # Run / Cancel / Export Action Strip
        actions = QHBoxLayout()
        actions.setSpacing(6)
        self.btn_run = QPushButton("开始当前测试")
        self.btn_run.setObjectName("primaryBtn")
        self.btn_cancel = QPushButton("取消并停机")
        self.btn_cancel.setObjectName("estopBtn")
        self.btn_export = QPushButton("导出报告 (.md)")
        self.btn_run.clicked.connect(self._start)
        self.btn_cancel.clicked.connect(self.runner.cancel)
        self.btn_export.clicked.connect(self._export)
        actions.addWidget(self.btn_run, 1)
        actions.addWidget(self.btn_cancel)
        actions.addWidget(self.btn_export)
        v_left.addLayout(actions)

        # --- Right Column: Verdict Banner + Progress + Structured Report Output ---
        right = QFrame()
        right.setObjectName("Card")
        v_right = QVBoxLayout(right)
        v_right.setContentsMargins(10, 10, 10, 10)
        v_right.setSpacing(8)

        lbl_out = QLabel("测试执行与报告")
        lbl_out.setObjectName("SectionTitle")
        v_right.addWidget(lbl_out)

        self.status = QLabel("等待测试 — 请在左侧选择测试项目并点击「开始当前测试」")
        self.status.setObjectName("VerdictBanner")
        self.status.setWordWrap(True)
        v_right.addWidget(self.status)

        self.progress_bar = QProgressBar()
        self.progress_bar.setRange(0, 100)
        self.progress_bar.setValue(0)
        v_right.addWidget(self.progress_bar)

        self.output = QPlainTextEdit()
        self.output.setReadOnly(True)
        self.output.setPlaceholderText("测试完成后，此处将展示逐轴量化指标与 JSON 详细结果，支持一键导出 Markdown 工程报告。")
        v_right.addWidget(self.output, 1)

        splitter.addWidget(left)
        splitter.addWidget(right)
        splitter.setSizes([450, 720])
        root.addWidget(splitter, 1)

    @staticmethod
    def _number(lo, hi, value):
        widget = QDoubleSpinBox()
        widget.setDecimals(3)
        widget.setRange(lo, hi)
        widget.setValue(value)
        return widget

    def _page(self, title):
        page = QWidget()
        form = QFormLayout(page)
        form.setContentsMargins(10, 10, 10, 10)
        form.setSpacing(7)
        self.test_tabs.addTab(page, title)
        return form

    def _build_step(self):
        form = self._page("阶跃评估")
        self.step_mode = QComboBox()
        for title, mode in (("位置阶跃（rad）", ControlMode.POSITION), ("速度阶跃（rad/s）", ControlMode.VELOCITY), ("电流阶跃（A）", ControlMode.TORQUE_IQ)):
            self.step_mode.addItem(title, mode)
        self.step_mode.setToolTip("参数单位跟随模式；误差护栏分别使用 rad、rad/s 或 A。先小幅值测试，电流不可超过1A。")
        form.addRow("测试环路", self.step_mode)
        self.step_origin = self._number(-32768, 32767, 0)
        self.step_amplitude = self._number(-32768, 32767, 5)
        self.step_settle = self._number(0.05, 3600, 0.5)
        self.step_duration = self._number(0.1, 3600, 2)
        self.step_overshoot = self._number(0, 1000, 30)
        self.step_error = self._number(0, 65535, 0.2)
        self.step_max_settling = self._number(0.01, 3600, 2)
        for title, widget in (
            ("初始给定（单位随环路）", self.step_origin),
            ("阶跃幅值（单位随环路）", self.step_amplitude),
            ("归位静置 (s)", self.step_settle),
            ("采集时长 (s)", self.step_duration),
            ("最大超调 (%)", self.step_overshoot),
            ("稳态误差容限（单位随环路）", self.step_error),
            ("调节时间容限 (s)", self.step_max_settling),
        ):
            form.addRow(title, widget)

        self.step_mode.currentIndexChanged.connect(self._step_mode_changed)

    def _step_mode_changed(self):
        mode = self.step_mode.currentData()
        limit, amplitude, error = {ControlMode.TORQUE_IQ: (1., .1, .01), ControlMode.VELOCITY: (1800., 10., .5)}.get(mode, (32767., 5., .2))
        self.step_origin.setRange(-limit, limit)
        self.step_amplitude.setRange(-limit, limit)
        self.step_origin.setValue(0)
        self.step_amplitude.setValue(amplitude)
        self.step_error.setValue(error)

    def _build_endurance(self):
        form = self._page("往复耐久")
        self.point_a = self._number(-32768, 32767, 0)
        self.point_b = self._number(-32768, 32767, 5)
        self.cycles = QSpinBox()
        self.cycles.setRange(1, 1000000)
        self.cycles.setValue(10)
        self.dwell = self._number(0.05, 3600, 1)
        self.endpoint_tolerance = self._number(0, 65535, 0.2)
        for title, widget in (
            ("A 点目标 (rad)", self.point_a),
            ("B 点目标 (rad)", self.point_b),
            ("往复轮数", self.cycles),
            ("端点驻留 (s)", self.dwell),
            ("端点容限 (rad)", self.endpoint_tolerance),
        ):
            form.addRow(title, widget)

    def _build_bode(self):
        form = self._page("扫频幅相")
        self.bode_mode = QComboBox()
        for title, mode in (
            ("速度环", ControlMode.VELOCITY),
            ("位置环", ControlMode.POSITION),
            ("电流环 (Torque Iq)", ControlMode.TORQUE_IQ),
        ):
            self.bode_mode.addItem(title, mode)
        self.frequencies = QLineEdit("0.5,1,2,5,10")
        self.bode_amplitude = self._number(0.01, 1000, 5)
        self.bode_offset = self._number(-1000, 1000, 0)
        self.bode_settle_cycles = QSpinBox()
        self.bode_settle_cycles.setRange(0, 100)
        self.bode_settle_cycles.setValue(2)
        self.bode_measure_cycles = QSpinBox()
        self.bode_measure_cycles.setRange(2, 100)
        self.bode_measure_cycles.setValue(4)
        for title, widget in (
            ("目标环路", self.bode_mode),
            ("频点 Hz (逗号分隔)", self.frequencies),
            ("激励幅值", self.bode_amplitude),
            ("直流偏置", self.bode_offset),
            ("稳定周期数", self.bode_settle_cycles),
            ("测量周期数", self.bode_measure_cycles),
        ):
            form.addRow(title, widget)

    def _build_identification(self):
        form = self._page("惯量/摩擦/齿槽")
        self.identification_kind = QComboBox()
        for title, key in (
            ("等效惯量与摩擦", "inertia"),
            ("库仑/粘滞摩擦", "friction"),
            ("齿槽空间阶次", "cogging"),
        ):
            self.identification_kind.addItem(title, key)
        self.identification_speed = self._number(0.1, 1000, 10)
        self.identification_frequency = self._number(0.01, 10, 0.5)
        self.identification_duration = self._number(0.1, 3600, 10)
        self.torque_constant = QLineEdit()
        self.torque_constant.setPlaceholderText("留空输出 J/Kt、B/Kt；填 Nm/A 换算 SI")
        self.offline_window = self._number(0.1, 3600, 10)
        for title, widget in (
            ("分析类型", self.identification_kind),
            ("速度幅值 (rad/s)", self.identification_speed),
            ("激励频率 (Hz)", self.identification_frequency),
            ("实时采集 (s)", self.identification_duration),
            ("转矩常数 Kt", self.torque_constant),
            ("离线时窗 (s)", self.offline_window),
        ):
            form.addRow(title, widget)
        self.btn_offline = QPushButton("离线分析当前测试轴最近波形")
        self.btn_scope_offline = QPushButton("离线分析单轴示波器当前数据 (含暂停/导入)")
        self.btn_offline.clicked.connect(lambda: self._offline(False))
        self.btn_scope_offline.clicked.connect(lambda: self._offline(True))
        form.addRow(self.btn_offline)
        form.addRow(self.btn_scope_offline)

    def _set_verdict_state(self, state: str, text: str) -> None:
        self.status.setText(text)
        if self.status.property("state") != state:
            self.status.setProperty("state", state)
            self.status.style().unpolish(self.status)
            self.status.style().polish(self.status)

    def _limits(self):
        return SafetyLimits(
            self.max_current.value(), self.max_error.value(), self.telemetry_timeout.value()
        )

    def _kt(self):
        return float(self.torque_constant.text()) if self.torque_constant.text().strip() else None

    def _test_ids(self):
        return self.selected_ids() if self.chk_group_test.isChecked() else [self.controller.focused_id]

    def _start(self):
        try:
            ids, safety = self._test_ids(), self._limits()
            if not ids:
                raise ValueError("请先在「多路总控」勾选至少一个测试轴")
            index = self.test_tabs.currentIndex()
            if index == 0:
                name = "step"
                cfg = StepTestConfig(
                    ids,
                    self.step_origin.value(),
                    self.step_amplitude.value(),
                    self.step_settle.value(),
                    self.step_duration.value(),
                    self.step_overshoot.value(),
                    self.step_error.value(),
                    self.step_max_settling.value(),
                    safety,
                    mode=self.step_mode.currentData(),
                )
            elif index == 1:
                name = "endurance"
                cfg = EnduranceConfig(
                    ids,
                    self.point_a.value(),
                    self.point_b.value(),
                    self.cycles.value(),
                    self.dwell.value(),
                    self.endpoint_tolerance.value(),
                    safety,
                )
            elif index == 2:
                name = "bode"
                cfg = BodeTestConfig(
                    ids,
                    self.bode_mode.currentData(),
                    [float(f.strip()) for f in self.frequencies.text().split(",")],
                    self.bode_amplitude.value(),
                    self.bode_offset.value(),
                    self.bode_settle_cycles.value(),
                    self.bode_measure_cycles.value(),
                    safety,
                )
            else:
                name = "identification"
                cfg = IdentificationConfig(
                    ids,
                    self.identification_kind.currentData(),
                    self.identification_speed.value(),
                    self.identification_frequency.value(),
                    self.identification_duration.value(),
                    self._kt(),
                    safety,
                )
            self._set_verdict_state("running", f"正在运行 { {'step': '阶跃响应', 'endurance': '往复耐久', 'bode': '扫频带宽', 'identification': '参数分析'}[name]}测试…")
            self.runner.start(name, cfg)
        except Exception as exc:
            self._set_verdict_state("fail", str(exc))

    def _offline(self, scope):
        try:
            if self.runner.running:
                raise ValueError("请先结束正在运行的测试")
            ids = [self.controller.focused_id] if scope else self._test_ids()
            datasets = {ids[0]: self.dataset_provider()} if scope and self.dataset_provider else None
            result = self.runner.analyze_recent(
                self.identification_kind.currentData(),
                ids,
                self.offline_window.value(),
                self._kt(),
                datasets,
            )
            if datasets is not None:
                self.runner.result = result
                self.runner.results.append(result)
            self._display(result)
        except Exception as exc:
            self._set_verdict_state("fail", str(exc))

    def _progress(self, progress, status):
        self.progress_bar.setValue(round(progress * 100))
        self._set_verdict_state("running", status)

    def _display(self, result):
        self._shown_result = result
        self.output.setPlainText(
            json.dumps(
                translated_result(asdict(result)),
                ensure_ascii=False,
                indent=2,
                default=lambda value: value.tolist(),
            )
        )
        prefix = "通过  " if result.passed else "不通过  "
        self._set_verdict_state("pass" if result.passed else "fail", prefix + result.status)

    def _export(self):
        path, _ = QFileDialog.getSaveFileName(
            self, "导出测试报告", "伺服测试报告.md", "报告文档 (*.md)"
        )
        if path:
            try:
                self.runner.export_markdown_report(path)
                self._set_verdict_state("pass", "报告已导出：" + path)
            except Exception as exc:
                self._set_verdict_state("fail", str(exc))

    def refresh(self):
        self.btn_run.setEnabled(not self.runner.running)
        self.btn_cancel.setEnabled(self.runner.running)
        for button, capability in self.extension_buttons:
            button.setEnabled(
                not self.runner.running
                and getattr(self.controller.protocol.capabilities, capability)
            )
        if (
            not self.runner.running
            and self.runner.result is not None
            and self.runner.result is not self._shown_result
        ):
            self._display(self.runner.result)
