from __future__ import annotations

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSlider,
    QVBoxLayout,
    QWidget,
)

from servoscope.core import ServoController, SignalConfig, WaveformType
from servoscope.protocol import ControlMode


class ControlPanel(QWidget):
    """Left dock panel: mode selector, target setpoint controls, calibration, and signal generator."""

    MODE_ITEMS = [
        ("停机（电流上限归零）", ControlMode.DISABLED, "", (0.0, 0.0)),
        ("位置三环", ControlMode.POSITION, "rad", (-32768.0, 32767.0)),
    ]

    def __init__(self, controller: ServoController, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.controller = controller
        self._slider_scale = 1.0
        self._syncing_slider = False
        self._build_ui()

    def _build_ui(self) -> None:
        layout = QVBoxLayout(self)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(8)

        # --- 1. Mode & Target Group ---
        grp_ctrl = QGroupBox("运动控制 (Motion Control)")
        v_ctrl = QVBoxLayout(grp_ctrl)

        self.combo_mode = QComboBox()
        for label, mode, _unit, _rng in self.MODE_ITEMS:
            self.combo_mode.addItem(label, mode)
        self.combo_mode.setCurrentIndex(1)  # Default to Velocity for fast testing
        self.combo_mode.currentIndexChanged.connect(self._on_mode_changed)
        v_ctrl.addWidget(QLabel("控制模式:"))
        v_ctrl.addWidget(self.combo_mode)

        row_target = QHBoxLayout()
        self.spin_target = QDoubleSpinBox()
        self.spin_target.setDecimals(0)
        self.spin_target.setRange(-100.0, 100.0)
        self.spin_target.setSingleStep(1.0)
        self.spin_target.valueChanged.connect(self._on_spin_changed)

        self.lbl_unit = QLabel("rad/s")
        self.lbl_unit.setFixedWidth(42)
        row_target.addWidget(self.spin_target, 1)
        row_target.addWidget(self.lbl_unit)
        v_ctrl.addWidget(QLabel("目标设定值:"))
        v_ctrl.addLayout(row_target)

        self.slider_target = QSlider(Qt.Orientation.Horizontal)
        self.slider_target.setRange(-10000, 10000)
        self.slider_target.valueChanged.connect(self._on_slider_changed)
        v_ctrl.addWidget(self.slider_target)

        self.chk_live_send = QCheckBox("拖动/调节时实时下发")
        self.chk_live_send.setChecked(False)
        v_ctrl.addWidget(self.chk_live_send)

        # Quick nudge buttons
        grid_nudge = QGridLayout()
        nudges = [("-10", -10.0), ("-1", -1.0), ("清零", 0.0), ("+1", 1.0), ("+10", 10.0)]
        for col, (text, delta) in enumerate(nudges):
            btn = QPushButton(text)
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

        self.btn_send_target = QPushButton("下发位置目标")
        self.btn_send_target.setObjectName("primaryBtn")
        self.btn_send_target.clicked.connect(self._send_current_target)
        v_ctrl.addWidget(self.btn_send_target)

        layout.addWidget(grp_ctrl)

        # --- 2. System Actions ---
        grp_sys = QGroupBox("驱动器指令 (Drive Actions)")
        grid_sys = QGridLayout(grp_sys)

        btn_enable = QPushButton("恢复限流")
        btn_enable.setToolTip("恢复停机前读取到的非零限流；旧位置目标仍然有效。")
        btn_enable.setObjectName("successBtn")
        btn_enable.clicked.connect(self.controller.enable_motor)

        btn_calib = QPushButton("重新校准")
        btn_calib.clicked.connect(self.controller.calibrate_motor)
        btn_calib.setEnabled(False)
        btn_calib.setToolTip("固件上电自动校准；原生串口没有手动校准命令。")

        btn_clear_fault = QPushButton("清故障（Ozone）")
        btn_clear_fault.clicked.connect(self.controller.clear_fault)
        btn_clear_fault.setEnabled(False)
        btn_clear_fault.setToolTip("请在 Ozone 停机并设置 axis.command.clear_errors=true。")

        self.btn_mock_fault = QPushButton("Mock 注入过流故障")
        self.btn_mock_fault.clicked.connect(self._inject_mock_fault)
        self.btn_mock_fault.setVisible(False)

        grid_sys.addWidget(btn_enable, 0, 0)
        grid_sys.addWidget(btn_calib, 0, 1)
        grid_sys.addWidget(btn_clear_fault, 1, 0)
        grid_sys.addWidget(self.btn_mock_fault, 1, 1)
        self.combo_hand = QComboBox()
        self.combo_hand.addItem("右手", 0)
        self.combo_hand.addItem("左手", 1)
        self.btn_hand = QPushButton("保存左右手")
        self.btn_hand.setToolTip("写入 Flash 后停机，复位电机后按新 ID 重连；不改变电机转向。")
        self.chk_hand_broadcast = QCheckBox("广播本总线全部电机（取消则只配置当前 ID）")
        self.chk_hand_broadcast.setChecked(True)
        self.chk_hand_broadcast.setToolTip("广播不回包，保存后统一复位，再按新 ID 分别读取验证。")
        self.btn_hand.clicked.connect(lambda: self.controller.set_hand(
            self.combo_hand.currentData(), self.chk_hand_broadcast.isChecked()))
        grid_sys.addWidget(self.combo_hand, 2, 0)
        grid_sys.addWidget(self.btn_hand, 2, 1)
        grid_sys.addWidget(self.chk_hand_broadcast, 3, 0, 1, 2)
        layout.addWidget(grp_sys)

        # --- 3. Excitation Generator ---
        grp_sig = QGroupBox("调参激励发生器 (Excitation)")
        form = QFormLayout(grp_sig)

        self.combo_wave = QComboBox()
        self.combo_wave.addItem("单次阶跃 (Step)", WaveformType.STEP)
        self.combo_wave.addItem("周期方波 (Square)", WaveformType.SQUARE)
        self.combo_wave.setCurrentIndex(1)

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

        form.addRow("波形类型:", self.combo_wave)
        form.addRow("幅值:", self.spin_amp)
        form.addRow("偏置:", self.spin_offset)
        form.addRow("频率 (Hz):", self.spin_freq)

        row_sig_btn = QHBoxLayout()
        self.btn_sig_start = QPushButton("启动激励")
        self.btn_sig_start.setObjectName("primaryBtn")
        self.btn_sig_start.clicked.connect(self._start_excitation)

        self.btn_sig_stop = QPushButton("停止更新")
        self.btn_sig_stop.setToolTip("停止目标更新，电机保持最后一个位置目标。")
        self.btn_sig_stop.clicked.connect(self._stop_excitation)

        row_sig_btn.addWidget(self.btn_sig_start)
        row_sig_btn.addWidget(self.btn_sig_stop)
        form.addRow(row_sig_btn)

        layout.addWidget(grp_sig)
        layout.addStretch(1)

        self._on_mode_changed(self.combo_mode.currentIndex())

    def current_mode(self) -> ControlMode:
        return self.combo_mode.currentData()

    def set_mock_mode_visible(self, is_mock: bool) -> None:
        self.btn_mock_fault.setEnabled(is_mock)

    def _on_mode_changed(self, idx: int) -> None:
        if idx < 0 or idx >= len(self.MODE_ITEMS):
            return
        _label, _mode, unit, (lo, hi) = self.MODE_ITEMS[idx]
        self.lbl_unit.setText(unit)
        self._syncing_slider = True
        self.spin_target.setRange(lo, hi)
        self.slider_target.setRange(int(lo * self._slider_scale), int(hi * self._slider_scale))
        self.spin_target.setValue(0.0)
        self.slider_target.setValue(0)
        self._syncing_slider = False

    def _on_spin_changed(self, val: float) -> None:
        if self._syncing_slider:
            return
        self._syncing_slider = True
        self.slider_target.setValue(int(round(val * self._slider_scale)))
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
            self.combo_mode.setCurrentIndex(1)
        cfg = SignalConfig(
            waveform=self.combo_wave.currentData(),
            amplitude=self.spin_amp.value(),
            offset=self.spin_offset.value(),
            frequency_hz=self.spin_freq.value(),
        )
        self.controller.start_excitation(mode, cfg)

    def _stop_excitation(self) -> None:
        self.controller.stop_excitation()

    def _inject_mock_fault(self) -> None:
        from servoscope.transport import MockMotorTransport

        if isinstance(self.controller.transport, MockMotorTransport):
            self.controller.transport.inject_fault(0x0004)  # OVERCURRENT
