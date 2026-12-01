from __future__ import annotations

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFormLayout,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QScrollArea,
    QSlider,
    QVBoxLayout,
    QWidget,
)

from servoscope.core import ServoController, SignalConfig, WaveformType
from servoscope.protocol import ControlMode

from .foc_widgets import FocVectorDialWidget


class ControlPanel(QWidget):
    """ODrive-inspired ergonomic left control dock with segmented mode switch & FOC dial."""

    MODE_ITEMS = [
        ("停机", ControlMode.DISABLED, "", (0.0, 0.0)),
        ("位置三环", ControlMode.POSITION, "rad", (-32768.0, 32767.0)),
    ]

    SHORT_MODE_LABELS: dict[ControlMode, str] = {
        ControlMode.DISABLED: "停机",
        ControlMode.POSITION: "位置",
        ControlMode.VELOCITY: "速度",
        ControlMode.TORQUE_IQ: "电流",
        ControlMode.OPEN_LOOP_VOLTAGE: "电压",
    }

    def __init__(self, controller: ServoController, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.controller = controller
        self._slider_scale = 1.0
        self._syncing_slider = False
        self._mode_buttons: list[QPushButton] = []
        self._mode_btn_group = QButtonGroup(self)
        self._mode_btn_group.setExclusive(True)
        self._build_ui()

    def _build_ui(self) -> None:
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)

        container = QWidget()
        layout = QVBoxLayout(container)
        layout.setContentsMargins(4, 4, 6, 4)
        layout.setSpacing(8)

        # --- Card 1: ODrive Motion Control ---
        card_ctrl = QFrame()
        card_ctrl.setObjectName("Card")
        v_ctrl = QVBoxLayout(card_ctrl)
        v_ctrl.setContentsMargins(10, 8, 10, 10)
        v_ctrl.setSpacing(7)

        lbl_m = QLabel("运动控制")
        lbl_m.setObjectName("SectionTitle")
        v_ctrl.addWidget(lbl_m)

        # Keep combo_mode intact for smoke-test & programmatic selection; render ODrive segmented row
        self.combo_mode = QComboBox()
        for label, mode, _unit, _rng in self.MODE_ITEMS:
            self.combo_mode.addItem(label, mode)
        self.combo_mode.setCurrentIndex(1)
        self.combo_mode.currentIndexChanged.connect(self._on_mode_changed)
        self.combo_mode.setVisible(False)
        v_ctrl.addWidget(self.combo_mode)

        self._seg_layout = QGridLayout()
        self._seg_layout.setContentsMargins(0, 0, 0, 0)
        self._seg_layout.setSpacing(4)
        v_ctrl.addLayout(self._seg_layout)
        self._rebuild_mode_segments()

        # Target setpoint input
        row_target = QHBoxLayout()
        row_target.setSpacing(6)
        self.spin_target = QDoubleSpinBox()
        self.spin_target.setDecimals(0)
        self.spin_target.setRange(-32768.0, 32767.0)
        self.spin_target.setSingleStep(1.0)
        self.spin_target.setStyleSheet("font-size: 14px; font-weight: 700; padding: 5px 8px;")
        self.spin_target.valueChanged.connect(self._on_spin_changed)

        self.lbl_unit = QLabel("rad")
        self.lbl_unit.setObjectName("badge")
        self.lbl_unit.setFixedWidth(48)
        self.lbl_unit.setAlignment(Qt.AlignmentFlag.AlignCenter)
        row_target.addWidget(self.spin_target, 1)
        row_target.addWidget(self.lbl_unit)
        v_ctrl.addLayout(row_target)

        self.slider_target = QSlider(Qt.Orientation.Horizontal)
        self.slider_target.setRange(-10000, 10000)
        self.slider_target.valueChanged.connect(self._on_slider_changed)
        v_ctrl.addWidget(self.slider_target)

        # ODrive Precision Nudge Strip
        grid_nudge = QGridLayout()
        grid_nudge.setSpacing(4)
        nudges = [("-10", -10.0), ("-1", -1.0), ("0", 0.0), ("+1", 1.0), ("+10", 10.0)]
        for col, (text, delta) in enumerate(nudges):
            btn = QPushButton(text)
            btn.setObjectName("NudgeBtn")
            if delta == 0.0:
                btn.clicked.connect(lambda _chk=False: self._set_target_value(0.0, send=True))
            else:
                btn.clicked.connect(
                    lambda _chk=False, d=delta: self._set_target_value(
                        self.spin_target.value() + d, send=True
                    )
                )
            grid_nudge.addWidget(btn, 0, col)
        v_ctrl.addLayout(grid_nudge)

        self.chk_live_send = QCheckBox("拖动/调节时实时下发")
        self.chk_live_send.setChecked(False)
        v_ctrl.addWidget(self.chk_live_send)

        self.btn_send_target = QPushButton("下发目标指令")
        self.btn_send_target.setObjectName("primaryBtn")
        self.btn_send_target.clicked.connect(self._send_current_target)
        v_ctrl.addWidget(self.btn_send_target)

        # --- 指令位置软限位（防止手滑或激励越界撞击机械硬限位） ---
        lim_sep = QFrame()
        lim_sep.setFrameShape(QFrame.Shape.HLine)
        lim_sep.setStyleSheet("color: #243247;")
        v_ctrl.addWidget(lim_sep)

        self.chk_pos_limit = QCheckBox("启用位置指令软限位")
        self.chk_pos_limit.setChecked(True)
        self.chk_pos_limit.setToolTip("开启后，手动输入、拖动条和波形激励的位置目标都会被限制在下限～上限内。")
        self.chk_pos_limit.toggled.connect(self._on_pos_limit_changed)
        v_ctrl.addWidget(self.chk_pos_limit)

        row_lim = QHBoxLayout()
        row_lim.setSpacing(4)
        self.spin_pos_min = QDoubleSpinBox()
        self.spin_pos_min.setDecimals(0)
        self.spin_pos_min.setRange(-1200.0, 1200.0)
        self.spin_pos_min.setValue(0.0)
        self.spin_pos_min.setPrefix("下限:")
        self.spin_pos_min.valueChanged.connect(self._on_pos_limit_changed)

        self.spin_pos_max = QDoubleSpinBox()
        self.spin_pos_max.setDecimals(0)
        self.spin_pos_max.setRange(-1200.0, 1200.0)
        self.spin_pos_max.setValue(500.0)
        self.spin_pos_max.setPrefix("上限:")
        self.spin_pos_max.valueChanged.connect(self._on_pos_limit_changed)

        row_lim.addWidget(self.spin_pos_min, 1)
        row_lim.addWidget(self.spin_pos_max, 1)
        v_ctrl.addLayout(row_lim)

        row_zero = QHBoxLayout()
        row_zero.setSpacing(4)
        self.btn_set_zero = QPushButton("设为零位")
        self.btn_set_zero.setToolTip("发送 0x18=1，将当前机械位置设为 0 rad")
        self.btn_set_zero.clicked.connect(self.controller.zero_position)

        self.btn_capture_upper = QPushButton("设当前为上限")
        self.btn_capture_upper.setToolTip("读取当前实际位置并填入位置软限位上限")
        self.btn_capture_upper.clicked.connect(self._capture_current_as_upper)
        row_zero.addWidget(self.btn_set_zero, 1)
        row_zero.addWidget(self.btn_capture_upper, 1)
        v_ctrl.addLayout(row_zero)

        layout.addWidget(card_ctrl)

        # --- Card 2: Drive Actions & Hand Config ---
        card_sys = QFrame()
        card_sys.setObjectName("Card")
        v_sys = QVBoxLayout(card_sys)
        v_sys.setContentsMargins(10, 8, 10, 10)
        v_sys.setSpacing(7)

        lbl_sys = QLabel("驱动指令")
        lbl_sys.setObjectName("SectionTitle")
        v_sys.addWidget(lbl_sys)

        grid_sys = QGridLayout()
        grid_sys.setSpacing(5)

        btn_enable = self.btn_enable = QPushButton("恢复限流")
        btn_enable.setToolTip("恢复停机前读取到的非零限流；旧位置目标仍然有效。")
        btn_enable.setObjectName("successBtn")
        btn_enable.clicked.connect(lambda: self.controller.enable_motor())

        self.btn_calib = QPushButton("重新校准")
        self.btn_calib.clicked.connect(self.controller.calibrate_motor)
        self.btn_calib.setEnabled(False)
        self.btn_calib.setToolTip("固件上电自动校准；原生串口没有手动校准命令。")

        self.btn_clear_fault = QPushButton("清故障")
        self.btn_clear_fault.clicked.connect(self.controller.clear_fault)
        self.btn_clear_fault.setEnabled(False)
        self.btn_clear_fault.setToolTip("发送清故障指令（原生串口写 0x2F=0 停机并清除底层锁存故障）。")

        self.btn_mock_fault = QPushButton("注入过流故障")
        self.btn_mock_fault.setObjectName("warnBtn")
        self.btn_mock_fault.clicked.connect(self._inject_mock_fault)
        self.btn_mock_fault.setVisible(False)

        grid_sys.addWidget(btn_enable, 0, 0)
        grid_sys.addWidget(self.btn_calib, 0, 1)
        grid_sys.addWidget(self.btn_clear_fault, 1, 0)
        grid_sys.addWidget(self.btn_mock_fault, 1, 1)

        self.combo_hand = QComboBox()
        self.combo_hand.addItem("右手", 0)
        self.combo_hand.addItem("左手", 1)
        self.btn_hand = QPushButton("保存左右手")
        self.btn_hand.setToolTip("写入 Flash 后停机，复位电机后按新 ID 重连；不改变电机转向。")
        self.btn_hand.clicked.connect(
            lambda: self.controller.set_hand(
                self.combo_hand.currentData(), self.chk_hand_broadcast.isChecked()
            )
        )
        grid_sys.addWidget(self.combo_hand, 2, 0)
        grid_sys.addWidget(self.btn_hand, 2, 1)

        self.chk_hand_broadcast = QCheckBox("广播本总线全部电机")
        self.chk_hand_broadcast.setChecked(True)
        self.chk_hand_broadcast.setToolTip("取消勾选则只配置当前 ID；广播不回包，保存后统一复位，再按新 ID 分别读取验证。")
        grid_sys.addWidget(self.chk_hand_broadcast, 3, 0, 1, 2)
        v_sys.addLayout(grid_sys)
        layout.addWidget(card_sys)

        # --- Card 3: Excitation Signal Generator ---
        card_sig = QFrame()
        card_sig.setObjectName("Card")
        v_sig = QVBoxLayout(card_sig)
        v_sig.setContentsMargins(10, 8, 10, 10)
        v_sig.setSpacing(6)

        lbl_sig = QLabel("调参激励")
        lbl_sig.setObjectName("SectionTitle")
        v_sig.addWidget(lbl_sig)

        form = QFormLayout()
        form.setContentsMargins(0, 0, 0, 0)
        form.setSpacing(5)

        self.combo_wave = QComboBox()
        self.combo_wave.addItem("单次阶跃 ", WaveformType.STEP)
        self.combo_wave.addItem("周期方波 ", WaveformType.SQUARE)
        self.combo_wave.addItem("正弦波 ", WaveformType.SINE)
        self.combo_wave.addItem("三角斜坡 ", WaveformType.RAMP)
        self.combo_wave.addItem("扫频正弦 ", WaveformType.CHIRP)
        self.combo_wave.setCurrentIndex(1)
        self.combo_wave.currentIndexChanged.connect(self._sync_chirp_fields)

        self.spin_amp = QDoubleSpinBox()
        self.spin_amp.setRange(0.001, 500.0)
        self.spin_amp.setDecimals(0)
        self.spin_amp.setValue(5.0)

        self.spin_offset = QDoubleSpinBox()
        self.spin_offset.setRange(-500.0, 500.0)
        self.spin_offset.setDecimals(0)
        self.spin_offset.setValue(0.0)

        self.spin_freq = QDoubleSpinBox()
        self.spin_freq.setRange(0.05, 20.0)
        self.spin_freq.setDecimals(2)
        self.spin_freq.setSingleStep(0.1)
        self.spin_freq.setValue(0.5)

        self.spin_end_freq = QDoubleSpinBox()
        self.spin_end_freq.setRange(0.01, 20.0)
        self.spin_end_freq.setValue(10.0)
        self.spin_duration = QDoubleSpinBox()
        self.spin_duration.setRange(0.1, 3600.0)
        self.spin_duration.setValue(10.0)
        self.chk_log_chirp = QCheckBox("对数扫频")

        self._lbl_end_freq = QLabel("终频 (Hz):")
        self._lbl_duration = QLabel("时长 (s):")

        form.addRow("波形:", self.combo_wave)
        form.addRow("幅值:", self.spin_amp)
        form.addRow("偏置:", self.spin_offset)
        form.addRow("频率 (Hz):", self.spin_freq)
        form.addRow(self._lbl_end_freq, self.spin_end_freq)
        form.addRow(self._lbl_duration, self.spin_duration)
        form.addRow("", self.chk_log_chirp)
        v_sig.addLayout(form)

        row_sig_btn = QHBoxLayout()
        row_sig_btn.setSpacing(6)
        self.btn_sig_start = QPushButton("启动激励")
        self.btn_sig_start.setObjectName("primaryBtn")
        self.btn_sig_start.clicked.connect(self._start_excitation)

        self.btn_sig_stop = QPushButton("停止更新")
        self.btn_sig_stop.setToolTip("停止目标更新，电机保持最后一个位置目标。")
        self.btn_sig_stop.clicked.connect(self._stop_excitation)

        row_sig_btn.addWidget(self.btn_sig_start)
        row_sig_btn.addWidget(self.btn_sig_stop)
        v_sig.addLayout(row_sig_btn)
        layout.addWidget(card_sig)

        # --- Card 4: FOC Live Vector & Angle Mini Dial ---
        self.foc_dial = FocVectorDialWidget()
        layout.addWidget(self.foc_dial)
        layout.addStretch(1)

        scroll.setWidget(container)
        outer.addWidget(scroll)

        self._sync_chirp_fields()
        self._on_pos_limit_changed()
        self._on_mode_changed(self.combo_mode.currentIndex())

    def _rebuild_mode_segments(self) -> None:
        for btn in self._mode_buttons:
            self._mode_btn_group.removeButton(btn)
            self._seg_layout.removeWidget(btn)
            btn.deleteLater()
        self._mode_buttons.clear()

        current = self.combo_mode.currentIndex()
        cols = min(len(self.MODE_ITEMS), 3) if len(self.MODE_ITEMS) > 3 else max(1, len(self.MODE_ITEMS))
        for idx, (full_label, mode, _unit, _rng) in enumerate(self.MODE_ITEMS):
            btn = QPushButton(self.SHORT_MODE_LABELS.get(mode, full_label))
            btn.setObjectName("SegmentBtn")
            btn.setToolTip(full_label)
            btn.setCheckable(True)
            if mode == ControlMode.DISABLED:
                btn.setProperty("danger", "true")
            btn.setChecked(idx == current)
            btn.clicked.connect(lambda _chk=False, i=idx: self.combo_mode.setCurrentIndex(i))
            self._mode_btn_group.addButton(btn, idx)
            self._seg_layout.addWidget(btn, idx // cols, idx % cols)
            self._mode_buttons.append(btn)

    def _sync_chirp_fields(self) -> None:
        is_chirp = self.combo_wave.currentData() == WaveformType.CHIRP
        for w in (self._lbl_end_freq, self.spin_end_freq, self._lbl_duration, self.spin_duration, self.chk_log_chirp):
            w.setVisible(is_chirp)

    def update_foc_dial(
        self,
        id_fb: float,
        iq_fb: float,
        angle_rad: float,
        *,
        i_limit: float = 5.0,
        pole_pairs: int = 7,
        signed_iq: bool = True,
    ) -> None:
        self.foc_dial.set_foc_state(
            id_fb,
            iq_fb,
            angle_rad,
            i_limit=i_limit,
            pole_pairs=pole_pairs,
            signed_iq=signed_iq,
        )

    def current_mode(self) -> ControlMode:
        return self.combo_mode.currentData()

    def set_mock_mode_visible(self, is_mock: bool) -> None:
        self.btn_mock_fault.setVisible(is_mock)
        self.btn_mock_fault.setEnabled(is_mock)

    def _on_pos_limit_changed(self, *_args) -> None:
        enabled = self.chk_pos_limit.isChecked()
        lo = self.spin_pos_min.value()
        hi = self.spin_pos_max.value()
        if lo > hi:
            lo, hi = hi, lo
        self.spin_pos_min.setEnabled(enabled)
        self.spin_pos_max.setEnabled(enabled)
        self.controller.set_position_limits(enabled, lo, hi)
        if self.current_mode() == ControlMode.POSITION:
            self._apply_position_range()

    def _capture_current_as_upper(self) -> None:
        snap = self.controller.get_snapshot()
        if snap.position is not None and snap.position == snap.position:
            val = max(-1200.0, min(1200.0, round(snap.position)))
            self.spin_pos_max.setValue(val)
            self.chk_pos_limit.setChecked(True)

    def _apply_position_range(self) -> None:
        if self.chk_pos_limit.isChecked():
            lo = min(self.spin_pos_min.value(), self.spin_pos_max.value())
            hi = max(self.spin_pos_min.value(), self.spin_pos_max.value())
        else:
            lo, hi = -1200.0, 1200.0
        self._syncing_slider = True
        cur = self.spin_target.value()
        self.spin_target.setRange(lo, hi)
        slider_lo = max(-10000, int(round(lo * self._slider_scale)))
        slider_hi = min(10000, int(round(hi * self._slider_scale)))
        self.slider_target.setRange(slider_lo, slider_hi)
        clamped = max(lo, min(hi, cur))
        self.spin_target.setValue(clamped)
        self.slider_target.setValue(int(round(clamped * self._slider_scale)))
        self._syncing_slider = False

    def _on_mode_changed(self, idx: int) -> None:
        if idx < 0 or idx >= len(self.MODE_ITEMS):
            return
        _label, mode, unit, (lo, hi) = self.MODE_ITEMS[idx]
        if 0 <= idx < len(self._mode_buttons):
            self._mode_buttons[idx].setChecked(True)
        self.lbl_unit.setText(unit if unit else "-")
        self.btn_send_target.setText(
            "下发停机指令" if mode == ControlMode.DISABLED else f"下发{self.SHORT_MODE_LABELS.get(mode, '')}目标"
        )
        if mode == ControlMode.POSITION:
            self._apply_position_range()
            return
        self._syncing_slider = True
        self.spin_target.setRange(lo, hi)
        slider_lo = max(-10000, int(lo * self._slider_scale))
        slider_hi = min(10000, int(hi * self._slider_scale))
        self.slider_target.setRange(slider_lo, slider_hi)
        self.spin_target.setValue(0.0)
        self.slider_target.setValue(0)
        self._syncing_slider = False

    def _on_spin_changed(self, val: float) -> None:
        if self._syncing_slider:
            return
        self._syncing_slider = True
        raw = int(round(val * self._slider_scale))
        raw = max(self.slider_target.minimum(), min(self.slider_target.maximum(), raw))
        self.slider_target.setValue(raw)
        self._syncing_slider = False
        if self.chk_live_send.isChecked():
            self._send_current_target()

    def _on_slider_changed(self, raw: int) -> None:
        if self._syncing_slider:
            return
        val = raw / self._slider_scale
        self._syncing_slider = True
        self.spin_target.setValue(val)
        self._syncing_slider = False
        if self.chk_live_send.isChecked():
            self._send_current_target()

    def _set_target_value(self, val: float, send: bool = False) -> None:
        self.spin_target.setValue(val)
        if send:
            self._send_current_target()

    def _send_current_target(self) -> None:
        self.controller.set_control_target(self.current_mode(), self.spin_target.value())

    def _start_excitation(self) -> None:
        mode = self.current_mode()
        if mode == ControlMode.DISABLED:
            mode = ControlMode.POSITION
            pos_idx = self.combo_mode.findData(ControlMode.POSITION)
            if pos_idx >= 0:
                self.combo_mode.setCurrentIndex(pos_idx)
        cfg = SignalConfig(
            waveform=self.combo_wave.currentData(),
            amplitude=self.spin_amp.value(),
            offset=self.spin_offset.value(),
            frequency_hz=self.spin_freq.value(),
            end_frequency_hz=self.spin_end_freq.value(),
            duration_s=self.spin_duration.value(),
            logarithmic=self.chk_log_chirp.isChecked(),
        )
        try:
            self.controller.start_excitation(mode, cfg)
        except (ValueError, RuntimeError) as exc:
            self.btn_sig_start.setToolTip(str(exc))

    def _stop_excitation(self) -> None:
        self.controller.stop_excitation()

    def _inject_mock_fault(self) -> None:
        from servoscope.transport import MockMotorTransport

        if isinstance(self.controller.transport, MockMotorTransport):
            self.controller.transport.inject_fault(0x0004)  # OVERCURRENT

    def refresh_capabilities(self) -> None:
        caps = self.controller.protocol.capabilities
        from servoscope.protocol.f503_rtt import F503RttProtocol
        debug = isinstance(self.controller.protocol, F503RttProtocol)
        self.btn_enable.setText("准备运行" if debug else "恢复限流")
        items = list(type(self).MODE_ITEMS)
        extras = [
            ("速度环", ControlMode.VELOCITY, "rad/s", (-1800.0, 1800.0) if debug else (-1000.0, 1000.0)),
            ("电流环", ControlMode.TORQUE_IQ, "A", (-1.0, 1.0) if debug else (-15.0, 15.0)),
            ("开环电压", ControlMode.OPEN_LOOP_VOLTAGE, "V", (-12.0, 12.0)),
        ]
        items = [item for item in items + extras if item[1] in caps.supported_modes]
        if getattr(self, "MODE_ITEMS") != items:
            previous = self.current_mode()
            self.MODE_ITEMS = items
            self.combo_mode.blockSignals(True)
            self.combo_mode.clear()
            for title, mode, _, _ in items:
                self.combo_mode.addItem(title, mode)
            self.combo_mode.setCurrentIndex(max(0, self.combo_mode.findData(previous)))
            self.combo_mode.blockSignals(False)
            self._rebuild_mode_segments()
            self._on_mode_changed(self.combo_mode.currentIndex())
        self.spin_target.setDecimals(3 if caps.supports_float_position else 0)
        self.spin_amp.setDecimals(3 if caps.supports_float_position else 0)
        self.spin_offset.setDecimals(3 if caps.supports_float_position else 0)
        self.btn_calib.setEnabled(caps.supports_calibrate)
        self.btn_clear_fault.setEnabled(caps.supports_clear_fault)
        self.btn_set_zero.setEnabled(caps.supports_zero_position)
        self.btn_hand.setEnabled(
            not caps.supports_float_position and ControlMode.POSITION in caps.supported_modes
        )
