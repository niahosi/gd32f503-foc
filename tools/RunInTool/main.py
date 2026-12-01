"""O30i 产线 5 路蜗轮蜗杆磨合与手动找零上位机（USART1 专用工业风 UI）。

特点：
1. 只展示客观数据（实时位置、实时电流、电流均值、转速、故障码），不做 PASS/FAIL 主观判定。
2. 全程仅走位置环 / 速度环，绝不直接下发 Iq；支持调大限流（最高 1000 mA）和 ±1200 rad 范围冲过卡点。
3. 支持五路分别找零（手动点动定零 / 单路自动找零）与同时找零（同时设为零位 / 同时自动找零）。
"""
from __future__ import annotations

import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports
from PySide6.QtCore import QEvent, QObject, Qt, QTimer
from PySide6.QtGui import QCloseEvent
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QFileDialog,
    QFrame,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QSlider,
    QSpinBox,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)

from run_in_core import (
    MAX_CURR_MA,
    MAX_POS_RAD,
    MAX_VEL_RAD_S,
    MIN_POS_RAD,
    Motor,
    RunInEngine,
    RunInSettings,
)

FINGER_NAMES = ("电机 1（拇指）", "电机 2（食指）", "电机 3（中指）", "电机 4（无名指）", "电机 5（小指）")

STYLESHEET = """
QMainWindow, QDialog {
    background-color: #090D14;
    color: #E6EDF3;
    font-family: "Segoe UI", "Microsoft YaHei UI", "Noto Sans CJK SC", sans-serif;
    font-size: 12px;
}
QWidget {
    color: #E6EDF3;
    background-color: transparent;
}
QFrame#TopBar, QFrame#ControlBar, QFrame#RunInBar {
    background-color: #111722;
    border: 1px solid #222E42;
    border-radius: 10px;
}
QFrame#AxisCard {
    background-color: #131B28;
    border: 1px solid #243247;
    border-radius: 12px;
}
QFrame#AxisCard[tone="active"] {
    border: 1px solid #38BDF8;
    background-color: #112136;
}
QFrame#AxisCard[tone="fault"] {
    border: 1px solid #F59E0B;
    background-color: #241B10;
}
QFrame#AxisCard[tone="offline"] {
    border: 1px solid #1C2536;
    background-color: #0E141E;
}
QFrame#MetricBox {
    background-color: #0C121C;
    border: 1px solid #1E2B3E;
    border-radius: 8px;
}
QLabel#Brand {
    font-family: "JetBrains Mono", Consolas, monospace;
    font-size: 15px;
    font-weight: 800;
    color: #38BDF8;
    letter-spacing: 0.6px;
}
QLabel#IdBadge {
    font-family: "JetBrains Mono", Consolas, monospace;
    font-size: 11px;
    font-weight: 700;
    padding: 2px 8px;
    border-radius: 9px;
    background-color: #1B273A;
    border: 1px solid #2D3F5B;
    color: #93C5FD;
}
QLabel#StatePill {
    font-size: 11px;
    font-weight: 700;
    padding: 3px 10px;
    border-radius: 9px;
    background-color: #1B2434;
    color: #94A3B8;
}
QLabel#StatePill[tone="ready"] {
    background-color: #123328;
    color: #34D399;
}
QLabel#StatePill[tone="active"] {
    background-color: #10324E;
    color: #7DD3FC;
}
QLabel#StatePill[tone="fault"] {
    background-color: #452908;
    color: #FCD34D;
}
QLabel#BigMetric {
    font-family: "JetBrains Mono", Consolas, monospace;
    font-size: 20px;
    font-weight: 800;
    color: #F8FAFC;
}
QLabel#CurrValue {
    font-family: "JetBrains Mono", Consolas, monospace;
    font-size: 15px;
    font-weight: 700;
    color: #38BDF8;
}
QLabel#AvgValue {
    font-family: "JetBrains Mono", Consolas, monospace;
    font-size: 15px;
    font-weight: 700;
    color: #A7F3D0;
}
QLabel#SubMetric {
    font-family: "JetBrains Mono", Consolas, monospace;
    font-size: 11px;
    color: #94A3B8;
}
QLabel#Muted {
    color: #7C8BA1;
    font-size: 11px;
}
QLabel#NoteBar {
    font-family: "JetBrains Mono", Consolas, monospace;
    font-size: 11px;
    padding: 4px 6px;
    border-radius: 6px;
    background-color: #0B1018;
    border: 1px solid #1C2738;
    color: #94A3B8;
}
QLabel#NoteBar[tone="warn"] {
    border-color: #B45309;
    color: #FCD34D;
    background-color: #24190B;
}
QSlider::groove:horizontal {
    height: 6px;
    border-radius: 3px;
    background: #1C2739;
}
QSlider::handle:horizontal {
    width: 14px;
    height: 14px;
    margin: -4px 0;
    border-radius: 7px;
    background: #38BDF8;
    border: 1px solid #BAE6FD;
}
QSlider::sub-page:horizontal {
    background: #0284C7;
    border-radius: 3px;
}
QPushButton {
    background-color: #1B2434;
    border: 1px solid #2D3B52;
    border-radius: 6px;
    padding: 5px 10px;
    font-weight: 600;
    color: #E6EDF3;
}
QPushButton:hover {
    background-color: #243146;
    border-color: #425674;
}
QPushButton:pressed {
    background-color: #0F172A;
}
QPushButton:disabled {
    background-color: #10151F;
    border-color: #1A2230;
    color: #4D5B70;
}
QPushButton#SmallBtn {
    padding: 4px 6px;
    font-size: 11px;
}
QPushButton#ZeroBtn {
    background-color: #16334A;
    border: 1px solid #0284C7;
    color: #BAE6FD;
    padding: 4px 6px;
    font-size: 11px;
}
QPushButton#ZeroBtn:hover {
    background-color: #1E4463;
}
QPushButton#JogVelBtn {
    background-color: #1D2B42;
    border: 1px solid #3B82F6;
    color: #DBEAFE;
    padding: 5px 8px;
    font-size: 11px;
}
QPushButton#JogVelBtn:pressed {
    background-color: #2563EB;
    color: #FFFFFF;
}
QPushButton#PrimaryBtn {
    background-color: #1D4ED8;
    border: 1px solid #3B82F6;
    color: #FFFFFF;
    font-size: 13px;
    font-weight: 700;
    padding: 7px 14px;
}
QPushButton#PrimaryBtn:hover {
    background-color: #2563EB;
}
QPushButton#SuccessBtn {
    background-color: #047857;
    border: 1px solid #10B981;
    color: #FFFFFF;
    font-size: 13px;
    font-weight: 700;
    padding: 7px 14px;
}
QPushButton#SuccessBtn:hover {
    background-color: #059669;
}
QPushButton#EstopBtn {
    background-color: #DC2626;
    border: 2px solid #F87171;
    border-radius: 8px;
    color: #FFFFFF;
    font-size: 13px;
    font-weight: 800;
    padding: 7px 16px;
}
QPushButton#EstopBtn:hover {
    background-color: #EF4444;
}
QComboBox, QSpinBox {
    background-color: #0B1018;
    border: 1px solid #25344B;
    border-radius: 6px;
    padding: 4px 6px;
    color: #F1F5F9;
}
QComboBox:focus, QSpinBox:focus {
    border-color: #38BDF8;
}
QCheckBox {
    spacing: 6px;
    font-weight: 600;
}
QCheckBox::indicator {
    width: 15px;
    height: 15px;
    border-radius: 4px;
    border: 1px solid #3B4E6B;
    background-color: #0B1018;
}
QCheckBox::indicator:checked {
    background-color: #0284C7;
    border-color: #38BDF8;
}
"""


def _repolish(widget: QWidget, prop: str, value: str) -> None:
    if widget.property(prop) == value:
        return
    widget.setProperty(prop, value)
    widget.style().unpolish(widget)
    widget.style().polish(widget)


class AxisCard(QFrame):
    """单路电机客观遥测 + 位置/速度手动控制 + 单路定零/自动找零卡片。"""

    def __init__(self, index: int, callbacks: dict) -> None:
        super().__init__()
        self.setObjectName("AxisCard")
        self.index = index
        self.device_id = 0
        self._cb = callbacks
        self._last_pos = 0
        self._last_slide_ts = 0.0

        layout = QVBoxLayout(self)
        layout.setContentsMargins(11, 10, 11, 10)
        layout.setSpacing(7)

        # 1. 头部：勾选 + 手指名称 + ID
        top = QHBoxLayout()
        top.setSpacing(6)
        self.chk_enable = QCheckBox(FINGER_NAMES[index])
        self.chk_enable.setChecked(True)
        self.chk_enable.toggled.connect(lambda checked: self._cb["toggle"](self.device_id, checked))
        self.lbl_id = QLabel("ID --")
        self.lbl_id.setObjectName("IdBadge")
        top.addWidget(self.chk_enable, 1)
        top.addWidget(self.lbl_id)
        layout.addLayout(top)

        # 2. 状态徽章
        self.lbl_state = QLabel("未连")
        self.lbl_state.setObjectName("StatePill")
        self.lbl_state.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(self.lbl_state)

        # 3. 客观位置与可编辑单路上限
        pos_row = QHBoxLayout()
        pos_row.setSpacing(4)
        self.lbl_pos = QLabel("-- rad")
        self.lbl_pos.setObjectName("BigMetric")
        self.spin_upper = QSpinBox()
        self.spin_upper.setRange(MIN_POS_RAD - 1, MAX_POS_RAD)
        self.spin_upper.setSpecialValueText("上限:默认")
        self.spin_upper.setPrefix("上限:")
        self.spin_upper.setValue(MIN_POS_RAD - 1)
        self.spin_upper.setMaximumWidth(96)
        self.spin_upper.setToolTip("该路独立磨合上限（可直接输入如 415/425/430，或点下方“设当前为上限”）")
        self.spin_upper.valueChanged.connect(self._on_upper_edited)
        pos_row.addWidget(self.lbl_pos)
        pos_row.addStretch(1)
        pos_row.addWidget(self.spin_upper)
        layout.addLayout(pos_row)

        # 4. 客观电流双列（实时值 / 均值，无好坏判定）
        metric_box = QFrame()
        metric_box.setObjectName("MetricBox")
        mb_l = QHBoxLayout(metric_box)
        mb_l.setContentsMargins(8, 6, 8, 6)
        mb_l.setSpacing(8)

        c1 = QVBoxLayout()
        c1.setSpacing(1)
        t1 = QLabel("实时电流")
        t1.setObjectName("Muted")
        self.lbl_curr = QLabel("-- mA")
        self.lbl_curr.setObjectName("CurrValue")
        c1.addWidget(t1)
        c1.addWidget(self.lbl_curr)

        c2 = QVBoxLayout()
        c2.setSpacing(1)
        t2 = QLabel("电流均值")
        t2.setObjectName("Muted")
        self.lbl_avg = QLabel("-- mA")
        self.lbl_avg.setObjectName("AvgValue")
        c2.addWidget(t2)
        c2.addWidget(self.lbl_avg)

        mb_l.addLayout(c1, 1)
        mb_l.addLayout(c2, 1)
        layout.addWidget(metric_box)

        # 5. 转速与磨合次数
        info_row = QHBoxLayout()
        self.lbl_rpm = QLabel("转速：-- rpm")
        self.lbl_rpm.setObjectName("SubMetric")
        self.lbl_cycles = QLabel("次数：0")
        self.lbl_cycles.setObjectName("SubMetric")
        info_row.addWidget(self.lbl_rpm)
        info_row.addStretch(1)
        info_row.addWidget(self.lbl_cycles)
        layout.addLayout(info_row)

        # 6. 手动位置拖动条（默认 0~500，可一键切换 -1200~+1200）
        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(0, 500)
        self.slider.setValue(0)
        self.slider.valueChanged.connect(self._on_slider_moved)
        self.slider.sliderReleased.connect(self._on_slider_released)
        layout.addWidget(self.slider)

        # 7. 任意目标位置输入（始终放宽到 -1200 ~ +1200 rad）
        tgt_row = QHBoxLayout()
        tgt_row.setSpacing(4)
        self.spin_target = QSpinBox()
        self.spin_target.setRange(MIN_POS_RAD, MAX_POS_RAD)
        self.spin_target.setSingleStep(10)
        self.spin_target.setSuffix(" rad")
        self.btn_go = QPushButton("走到")
        self.btn_go.setObjectName("SmallBtn")
        self.btn_go.clicked.connect(lambda: self._cb["move_pos"](self.device_id, self.spin_target.value()))
        tgt_row.addWidget(self.spin_target, 1)
        tgt_row.addWidget(self.btn_go)
        layout.addLayout(tgt_row)

        # 8. 点动区（按位置环 / 速度环切换）
        self.jog_stack = QStackedWidget()

        # Page 0: 位置步进点动
        pos_page = QWidget()
        pj_l = QHBoxLayout(pos_page)
        pj_l.setContentsMargins(0, 0, 0, 0)
        pj_l.setSpacing(4)
        for step in (-50, -10, 10, 50):
            btn = QPushButton(f"{step:+d}")
            btn.setObjectName("SmallBtn")
            btn.clicked.connect(lambda _, s=step: self._jog_position(s))
            pj_l.addWidget(btn, 1)
        self.jog_stack.addWidget(pos_page)

        # Page 1: 速度环按住点动（松手即发 VelTgt=0 刹停）
        vel_page = QWidget()
        vj_l = QHBoxLayout(vel_page)
        vj_l.setContentsMargins(0, 0, 0, 0)
        vj_l.setSpacing(4)
        self.btn_vel_neg = QPushButton("◀ 负转")
        self.btn_vel_neg.setObjectName("JogVelBtn")
        self.btn_vel_neg.pressed.connect(lambda: self._cb["vel_jog"](self.device_id, -1))
        self.btn_vel_neg.released.connect(lambda: self._cb["vel_stop"](self.device_id))

        self.btn_vel_stop = QPushButton("停")
        self.btn_vel_stop.setObjectName("SmallBtn")
        self.btn_vel_stop.clicked.connect(lambda: self._cb["vel_stop"](self.device_id))

        self.btn_vel_pos = QPushButton("正转 ▶")
        self.btn_vel_pos.setObjectName("JogVelBtn")
        self.btn_vel_pos.pressed.connect(lambda: self._cb["vel_jog"](self.device_id, 1))
        self.btn_vel_pos.released.connect(lambda: self._cb["vel_stop"](self.device_id))

        vj_l.addWidget(self.btn_vel_neg, 2)
        vj_l.addWidget(self.btn_vel_stop, 1)
        vj_l.addWidget(self.btn_vel_pos, 2)
        self.jog_stack.addWidget(vel_page)
        layout.addWidget(self.jog_stack)

        # 9. 单路定零 / 自动寻零 / 设上限 / 卸力
        cal_row1 = QHBoxLayout()
        cal_row1.setSpacing(4)
        self.btn_set_zero = QPushButton("设为零位")
        self.btn_set_zero.setObjectName("ZeroBtn")
        self.btn_set_zero.setToolTip("发送 0x18=1，将当前机械位置设为 0 rad")
        self.btn_set_zero.clicked.connect(lambda: self._cb["set_zero"](self.device_id))

        self.btn_auto_home = QPushButton("单路找零")
        self.btn_auto_home.setObjectName("SmallBtn")
        self.btn_auto_home.setToolTip("仅该路向负方向自动寻找机械零位")
        self.btn_auto_home.clicked.connect(lambda: self._cb["home_one"](self.device_id))
        cal_row1.addWidget(self.btn_set_zero, 1)
        cal_row1.addWidget(self.btn_auto_home, 1)
        layout.addLayout(cal_row1)

        cal_row2 = QHBoxLayout()
        cal_row2.setSpacing(4)
        self.btn_set_upper = QPushButton("设当前为上限")
        self.btn_set_upper.setObjectName("SmallBtn")
        self.btn_set_upper.clicked.connect(lambda: self._cb["set_upper"](self.device_id))

        self.btn_cut = QPushButton("卸力")
        self.btn_cut.setObjectName("SmallBtn")
        self.btn_cut.clicked.connect(lambda: self._cb["cut_power"](self.device_id))
        cal_row2.addWidget(self.btn_set_upper, 2)
        cal_row2.addWidget(self.btn_cut, 1)
        layout.addLayout(cal_row2)

        # 10. 客观备注栏（无 PASS/FAIL）
        self.lbl_note = QLabel("未连接")
        self.lbl_note.setObjectName("NoteBar")
        self.lbl_note.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl_note.setWordWrap(True)
        layout.addWidget(self.lbl_note)

        self._manual_controls = (
            self.slider,
            self.spin_target,
            self.btn_go,
            self.jog_stack,
            self.btn_set_zero,
            self.btn_auto_home,
            self.btn_set_upper,
            self.btn_cut,
            self.spin_upper,
        )

    def _on_upper_edited(self, value: int) -> None:
        if self.device_id == 0:
            return
        self._cb["edit_upper"](self.device_id, None if value < MIN_POS_RAD else value)

    def set_slider_range(self, lo: int, hi: int) -> None:
        self.slider.blockSignals(True)
        self.slider.setRange(lo, hi)
        self.slider.setValue(max(lo, min(hi, self._last_pos)))
        self.slider.blockSignals(False)

    def set_control_mode(self, mode: str) -> None:
        self.jog_stack.setCurrentIndex(1 if mode == "velocity" else 0)

    def _on_slider_moved(self, value: int) -> None:
        if not self.slider.isSliderDown():
            return
        self.spin_target.blockSignals(True)
        self.spin_target.setValue(value)
        self.spin_target.blockSignals(False)
        now = time.monotonic()
        if now - self._last_slide_ts >= 0.06:
            self._last_slide_ts = now
            self._cb["move_pos"](self.device_id, value)

    def _on_slider_released(self) -> None:
        val = self.slider.value()
        self.spin_target.setValue(val)
        self._cb["move_pos"](self.device_id, val)

    def _jog_position(self, delta: int) -> None:
        target = max(MIN_POS_RAD, min(MAX_POS_RAD, self._last_pos + delta))
        self.spin_target.setValue(target)
        self._cb["move_pos"](self.device_id, target)

    def update_motor(self, motor: Motor, target_cycles: int, selected: bool, busy: bool) -> None:
        self.device_id = motor.device_id
        self.lbl_id.setText(f"ID {motor.device_id}")
        self.chk_enable.blockSignals(True)
        self.chk_enable.setChecked(selected)
        self.chk_enable.blockSignals(False)

        self.lbl_state.setText(motor.state)
        if not motor.online:
            card_tone, pill_tone = "offline", "idle"
        elif motor.state == "故障" or motor.fault:
            card_tone, pill_tone = "fault", "fault"
        elif motor.state in ("寻零中", "磨合中"):
            card_tone, pill_tone = "active", "active"
        else:
            card_tone, pill_tone = "idle", "ready"
        _repolish(self, "tone", card_tone)
        _repolish(self.lbl_state, "tone", pill_tone)

        if motor.position_rad is not None:
            self._last_pos = motor.position_rad
            self.lbl_pos.setText(f"{motor.position_rad} rad")
            if not self.slider.isSliderDown():
                clamped = max(self.slider.minimum(), min(self.slider.maximum(), motor.position_rad))
                self.slider.blockSignals(True)
                self.slider.setValue(clamped)
                self.slider.blockSignals(False)
        else:
            self.lbl_pos.setText("-- rad")

        expected_upper = MIN_POS_RAD - 1 if motor.upper_limit_rad is None else motor.upper_limit_rad
        if not self.spin_upper.hasFocus() and self.spin_upper.value() != expected_upper:
            self.spin_upper.blockSignals(True)
            self.spin_upper.setValue(expected_upper)
            self.spin_upper.blockSignals(False)
        self.lbl_curr.setText("-- mA" if motor.current_ma is None else f"{motor.current_ma} mA")
        self.lbl_avg.setText(
            "-- mA" if motor.avg_current_ma is None else f"{motor.avg_current_ma:.0f} mA"
        )
        self.lbl_rpm.setText("转速：-- rpm" if motor.rpm is None else f"转速：{motor.rpm} rpm")
        cyc_str = f"{motor.cycles} 次" if target_cycles == 0 else f"{motor.cycles} / {target_cycles}"
        self.lbl_cycles.setText(f"次数：{cyc_str}")

        if motor.error:
            self.lbl_note.setText(motor.error)
            _repolish(self.lbl_note, "tone", "warn")
        elif not motor.online:
            self.lbl_note.setText("未检测到电机")
            _repolish(self.lbl_note, "tone", "")
        elif motor.zeroed:
            self.lbl_note.setText("已定零位 · 可拖动或磨合")
            _repolish(self.lbl_note, "tone", "")
        else:
            self.lbl_note.setText("在线 · 可手动找零/定零")
            _repolish(self.lbl_note, "tone", "")

        can_manual = motor.online and not busy
        for w in self._manual_controls:
            w.setEnabled(can_manual)


class RunInWindow(QMainWindow):
    """O30i 5 路蜗轮蜗杆磨合与手动找零主窗口。"""

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("O30i · 5 路蜗轮蜗杆磨合台 (USART1)")
        self.resize(1460, 740)
        self._serial: serial.Serial | None = None
        self.engine: RunInEngine | None = None
        self._detected_hand: str | None = None
        self._poll_tick = 0
        self._build_ui()
        self._refresh_ports()

        app = QApplication.instance()
        if app is not None:
            app.installEventFilter(self)

        self._timer = QTimer(self)
        self._timer.setInterval(80)
        self._timer.timeout.connect(self._on_tick)
        self._timer.start()

    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(12, 10, 12, 10)
        root.setSpacing(8)

        # 1. 顶部连接与急停栏
        top = QFrame()
        top.setObjectName("TopBar")
        top_l = QHBoxLayout(top)
        top_l.setContentsMargins(12, 8, 12, 8)
        top_l.setSpacing(8)

        brand = QLabel("O30i · 磨合台")
        brand.setObjectName("Brand")
        self.combo_port = QComboBox()
        self.combo_port.setMinimumWidth(200)
        btn_refresh = QPushButton("刷新")
        btn_refresh.clicked.connect(self._refresh_ports)

        self.combo_hand = QComboBox()
        self.combo_hand.addItem("左右手：自动识别", "auto")
        self.combo_hand.addItem("右手 (3→19)", "right")
        self.combo_hand.addItem("左手 (19→3)", "left")
        self.combo_hand.currentIndexChanged.connect(self._on_hand_changed)

        self.btn_connect = QPushButton("连接并扫描 5 路")
        self.btn_connect.setObjectName("PrimaryBtn")
        self.btn_connect.clicked.connect(self._toggle_connect)

        self.lbl_summary = QLabel("未连接 · 请插入 USART1 调试口（921600）")
        self.lbl_summary.setObjectName("Muted")

        self.btn_estop = QPushButton("全停卸力 [空格]")
        self.btn_estop.setObjectName("EstopBtn")
        self.btn_estop.clicked.connect(self._emergency_stop)

        top_l.addWidget(brand)
        top_l.addWidget(self.combo_port)
        top_l.addWidget(btn_refresh)
        top_l.addWidget(self.combo_hand)
        top_l.addWidget(self.btn_connect)
        top_l.addWidget(self.lbl_summary, 1)
        top_l.addWidget(self.btn_estop)
        root.addWidget(top)

        # 2. 五路电机卡片
        cards_row = QHBoxLayout()
        cards_row.setSpacing(8)
        callbacks = {
            "toggle": self._on_axis_toggled,
            "move_pos": self._manual_move_position,
            "vel_jog": self._manual_vel_jog,
            "vel_stop": self._manual_vel_stop,
            "set_zero": self._manual_set_zero,
            "home_one": self._start_homing_one,
            "set_upper": self._manual_set_upper,
            "edit_upper": self._manual_edit_upper,
            "cut_power": self._manual_cut_power,
        }
        self.cards: list[AxisCard] = []
        for idx in range(5):
            card = AxisCard(idx, callbacks)
            cards_row.addWidget(card, 1)
            self.cards.append(card)
        root.addLayout(cards_row, 1)

        # 3. 手动找零 / 冲卡点 / 批量定零控制条
        ctrl_bar = QFrame()
        ctrl_bar.setObjectName("ControlBar")
        cl = QHBoxLayout(ctrl_bar)
        cl.setContentsMargins(12, 8, 12, 8)
        cl.setSpacing(8)

        cl.addWidget(QLabel("控制/找零模式"))
        self.combo_mode = QComboBox()
        self.combo_mode.addItem("位置环（拖动/步进/位置找零）", "position")
        self.combo_mode.addItem("速度环（按住点动/速度找零）", "velocity")
        self.combo_mode.currentIndexChanged.connect(self._on_mode_changed)
        cl.addWidget(self.combo_mode)

        cl.addWidget(QLabel("手动限流"))
        self.spin_manual_curr = self._spin(50, MAX_CURR_MA, 450, " mA")
        self.spin_manual_curr.setToolTip("卡滞时可调大至 1000 mA，通过位置/速度环冲出卡点（不直接给 Iq）")
        cl.addWidget(self.spin_manual_curr)

        cl.addWidget(QLabel("手动/寻零速度"))
        self.spin_manual_vel = self._spin(50, MAX_VEL_RAD_S, 250, " rad/s")
        cl.addWidget(self.spin_manual_vel)

        cl.addWidget(QLabel("滑条范围"))
        self.combo_slider_range = QComboBox()
        self.combo_slider_range.addItem("0 ~ 500 rad（常规全行程）", (0, 500))
        self.combo_slider_range.addItem("-1200 ~ +1200 rad（宽范围冲卡）", (MIN_POS_RAD, MAX_POS_RAD))
        self.combo_slider_range.currentIndexChanged.connect(self._on_slider_range_changed)
        cl.addWidget(self.combo_slider_range)

        cl.addStretch(1)

        self.btn_zero_all = QPushButton("选中同时设为零位")
        self.btn_zero_all.setToolTip("对全部勾选的在线电机发送 0x18=1")
        self.btn_zero_all.clicked.connect(self._manual_set_zero_all)

        self.btn_home_all = QPushButton("选中同时自动找零")
        self.btn_home_all.setObjectName("PrimaryBtn")
        self.btn_home_all.clicked.connect(self._start_homing_all)

        cl.addWidget(self.btn_zero_all)
        cl.addWidget(self.btn_home_all)
        root.addWidget(ctrl_bar)

        # 4. 自动往复磨合条
        run_bar = QFrame()
        run_bar.setObjectName("RunInBar")
        rl = QHBoxLayout(run_bar)
        rl.setContentsMargins(12, 8, 12, 8)
        rl.setSpacing(8)

        rl.addWidget(QLabel("磨合范围"))
        self.spin_run_min = self._spin(MIN_POS_RAD, MAX_POS_RAD, 20, " rad")
        self.spin_run_max = self._spin(MIN_POS_RAD, MAX_POS_RAD, 400, " rad")
        rl.addWidget(self.spin_run_min)
        rl.addWidget(QLabel("~"))
        rl.addWidget(self.spin_run_max)

        rl.addWidget(QLabel("速度"))
        self.spin_run_vel = self._spin(50, MAX_VEL_RAD_S, 600, " rad/s")
        rl.addWidget(self.spin_run_vel)

        rl.addWidget(QLabel("限流"))
        self.spin_run_curr = self._spin(50, MAX_CURR_MA, 500, " mA")
        rl.addWidget(self.spin_run_curr)

        rl.addWidget(QLabel("停顿"))
        self.spin_dwell = self._spin(0, 5000, 200, " ms")
        rl.addWidget(self.spin_dwell)

        rl.addWidget(QLabel("次数(0=无限)"))
        self.spin_cycles = self._spin(0, 5000, 50, " 次")
        rl.addWidget(self.spin_cycles)

        rl.addStretch(1)

        self.btn_run = QPushButton("开始往复磨合")
        self.btn_run.setObjectName("SuccessBtn")
        self.btn_run.clicked.connect(self._start_run_in)

        self.btn_stop = QPushButton("停止并卸力")
        self.btn_stop.clicked.connect(self._emergency_stop)

        self.btn_export = QPushButton("导出 CSV")
        self.btn_export.clicked.connect(self._export_csv)

        rl.addWidget(self.btn_run)
        rl.addWidget(self.btn_stop)
        rl.addWidget(self.btn_export)
        root.addWidget(run_bar)

        self._sync_buttons()

    @staticmethod
    def _spin(lo: int, hi: int, val: int, suffix: str) -> QSpinBox:
        box = QSpinBox()
        box.setRange(lo, hi)
        box.setValue(val)
        box.setSuffix(suffix)
        return box

    def _current_settings(self) -> RunInSettings:
        return RunInSettings(
            homing_mode=str(self.combo_mode.currentData()),
            homing_curr_ma=self.spin_manual_curr.value(),
            homing_vel_rad_s=self.spin_manual_vel.value(),
            homing_stroke_rad=600,
            manual_curr_ma=self.spin_manual_curr.value(),
            manual_vel_rad_s=self.spin_manual_vel.value(),
            run_min_rad=self.spin_run_min.value(),
            run_max_rad=self.spin_run_max.value(),
            run_vel_rad_s=self.spin_run_vel.value(),
            run_curr_ma=self.spin_run_curr.value(),
            dwell_ms=self.spin_dwell.value(),
            target_cycles=self.spin_cycles.value(),
        )

    def _refresh_ports(self) -> None:
        current = self.combo_port.currentData()
        self.combo_port.clear()
        found = list(list_ports.comports())
        for p in found:
            self.combo_port.addItem(f"{p.device} ({p.description})", p.device)
        if not found:
            self.combo_port.addItem("未检测到串口", "")
        elif current:
            idx = self.combo_port.findData(current)
            if idx >= 0:
                self.combo_port.setCurrentIndex(idx)

    def _toggle_connect(self) -> None:
        if self.engine is not None:
            self._disconnect()
            return
        port_name = str(self.combo_port.currentData() or "").strip()
        if not port_name:
            QMessageBox.information(self, "未选择串口", "请先插入 USB-TTL 并点击刷新。")
            return
        try:
            self._serial = serial.Serial(
                port=port_name,
                baudrate=921600,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.02,
                write_timeout=0.2,
            )
            self.engine = RunInEngine(self._serial, self._current_settings())
            self._detected_hand = self.engine.scan()
            if self.combo_hand.currentData() in ("right", "left"):
                self.engine.hand = str(self.combo_hand.currentData())
            online_cnt = sum(1 for m in self.engine.snapshot() if m.online)
            hand_cn = {"right": "右手", "left": "左手"}.get(self.engine.hand or "", "未识别")
            self.lbl_summary.setText(f"已连接 {port_name} · {hand_cn} · 在线 {online_cnt}/5 路")
            self.btn_connect.setText("断开串口")
        except Exception as exc:
            self._disconnect()
            QMessageBox.critical(self, "连接失败", str(exc))
        self._refresh_cards()
        self._sync_buttons()

    def _disconnect(self) -> None:
        if self.engine is not None:
            try:
                self.engine.emergency_stop()
            except Exception:
                pass
            self.engine = None
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None
        self.btn_connect.setText("连接并扫描 5 路")
        self.lbl_summary.setText("未连接 · 请插入 USART1 调试口（921600）")
        self._sync_buttons()

    def _on_hand_changed(self) -> None:
        if self.engine is None or self.engine.busy:
            return
        choice = self.combo_hand.currentData()
        self.engine.hand = choice if choice in ("right", "left") else self._detected_hand
        self._refresh_cards()

    def _on_mode_changed(self) -> None:
        mode = str(self.combo_mode.currentData())
        for card in self.cards:
            card.set_control_mode(mode)

    def _on_slider_range_changed(self) -> None:
        lo, hi = self.combo_slider_range.currentData()
        for card in self.cards:
            card.set_slider_range(lo, hi)

    def _on_axis_toggled(self, device_id: int, checked: bool) -> None:
        if self.engine is None or device_id == 0:
            return
        if checked:
            self.engine.selected_ids.add(device_id)
        else:
            self.engine.selected_ids.discard(device_id)

    # ------------------------------------------------------------------
    # 单路手动操作与单路/批量找零
    # ------------------------------------------------------------------

    def _manual_move_position(self, device_id: int, target_rad: int) -> None:
        if self.engine is None or self.engine.busy:
            return
        try:
            self.engine.move_position(
                device_id,
                target_rad,
                curr_lim_ma=self.spin_manual_curr.value(),
                vel_lim_rad_s=self.spin_manual_vel.value(),
            )
        except Exception as exc:
            self.lbl_summary.setText(f"ID {device_id} 位置下发失败：{exc}")

    def _manual_vel_jog(self, device_id: int, direction: int) -> None:
        if self.engine is None or self.engine.busy:
            return
        try:
            vel = direction * self.spin_manual_vel.value()
            self.engine.move_velocity(device_id, vel, curr_lim_ma=self.spin_manual_curr.value())
        except Exception as exc:
            self.lbl_summary.setText(f"ID {device_id} 速度点动失败：{exc}")

    def _manual_vel_stop(self, device_id: int) -> None:
        if self.engine is None or self.engine.busy:
            return
        try:
            self.engine.stop_velocity(device_id)
        except Exception as exc:
            self.lbl_summary.setText(f"ID {device_id} 刹停失败：{exc}")

    def _manual_cut_power(self, device_id: int) -> None:
        if self.engine is None or self.engine.busy:
            return
        try:
            self.engine.cut_power(device_id)
        except Exception as exc:
            self.lbl_summary.setText(f"ID {device_id} 卸力失败：{exc}")
        self._refresh_cards()

    def _manual_set_zero(self, device_id: int) -> None:
        if self.engine is None or self.engine.busy:
            return
        try:
            self.engine.set_zero(device_id)
            self.lbl_summary.setText(f"ID {device_id} 已设为零位 (0x18=1)")
        except Exception as exc:
            QMessageBox.warning(self, "定零失败", str(exc))
        self._refresh_cards()

    def _manual_set_zero_all(self) -> None:
        if self.engine is None or self.engine.busy:
            return
        try:
            self.engine.set_zero_many()
            self.lbl_summary.setText("已对选中电机同时下发零位指令 (0x18=1)")
        except Exception as exc:
            QMessageBox.warning(self, "批量定零失败", str(exc))
        self._refresh_cards()

    def _manual_set_upper(self, device_id: int) -> None:
        if self.engine is None:
            return
        try:
            self.engine.set_upper_limit(device_id)
            m = self.engine.motors[device_id]
            self.lbl_summary.setText(f"ID {device_id} 磨合上限已记为 {m.upper_limit_rad} rad")
        except Exception as exc:
            QMessageBox.warning(self, "设上限失败", str(exc))
        self._refresh_cards()

    def _manual_edit_upper(self, device_id: int, value: int | None) -> None:
        if self.engine is None or device_id not in self.engine.motors:
            return
        if value is None:
            self.engine.motors[device_id].upper_limit_rad = None
            return
        try:
            self.engine.set_upper_limit(device_id, value)
        except Exception as exc:
            self.lbl_summary.setText(f"ID {device_id} 上限设置失败：{exc}")

    def _start_homing_one(self, device_id: int) -> None:
        if self.engine is None:
            return
        try:
            self.engine.settings = self._current_settings()
            self.engine.start_homing([device_id], background=True)
        except Exception as exc:
            QMessageBox.warning(self, "无法开始单路找零", str(exc))
        self._sync_buttons()

    def _start_homing_all(self) -> None:
        if self.engine is None:
            return
        try:
            self.engine.settings = self._current_settings()
            self.engine.start_homing(background=True)
        except Exception as exc:
            QMessageBox.warning(self, "无法开始同时找零", str(exc))
        self._sync_buttons()

    def _start_run_in(self) -> None:
        if self.engine is None:
            return
        try:
            self.engine.settings = self._current_settings()
            self.engine.start_run_in(background=True)
        except Exception as exc:
            QMessageBox.warning(self, "无法开始磨合", str(exc))
        self._sync_buttons()

    def _emergency_stop(self) -> None:
        if self.engine is not None:
            self.engine.emergency_stop()
        self._refresh_cards()
        self._sync_buttons()

    def _export_csv(self) -> None:
        if self.engine is None:
            return
        path, _ = QFileDialog.getSaveFileName(self, "导出磨合记录", "蜗轮蜗杆磨合记录.csv", "CSV (*.csv)")
        if path:
            self.engine.export_csv(Path(path))
            QMessageBox.information(self, "导出成功", f"已保存至：\n{path}")

    def _on_tick(self) -> None:
        if self.engine is None:
            return
        self._poll_tick += 1
        if not self.engine.busy and self._poll_tick % 2 == 0:
            self.engine.refresh_status()
        self._refresh_cards()

    def _refresh_cards(self) -> None:
        if self.engine is None:
            return
        motors = self.engine.snapshot()
        cycles = self.spin_cycles.value()
        busy = self.engine.busy
        for card, motor in zip(self.cards, motors):
            card.update_motor(motor, cycles, motor.device_id in self.engine.selected_ids, busy)
        self._sync_buttons()

    def _sync_buttons(self) -> None:
        connected = self.engine is not None
        busy = self.engine.busy if self.engine is not None else False
        self.combo_port.setEnabled(not connected)
        self.combo_hand.setEnabled(not busy)
        self.combo_mode.setEnabled(not busy)
        self.btn_zero_all.setEnabled(connected and not busy)
        self.btn_home_all.setEnabled(connected and not busy)
        self.btn_run.setEnabled(connected and not busy)
        self.btn_stop.setEnabled(connected)
        self.btn_export.setEnabled(connected and not busy)
        for w in (
            self.spin_run_min,
            self.spin_run_max,
            self.spin_run_vel,
            self.spin_run_curr,
            self.spin_dwell,
            self.spin_cycles,
        ):
            w.setEnabled(not busy)

    def eventFilter(self, watched: QObject, event: QEvent) -> bool:
        if event.type() == QEvent.Type.KeyPress and event.key() == Qt.Key.Key_Space:
            self._emergency_stop()
            return True
        return super().eventFilter(watched, event)

    def closeEvent(self, event: QCloseEvent) -> None:
        self._disconnect()
        super().closeEvent(event)


def main() -> int:
    app = QApplication(sys.argv)
    app.setStyleSheet(STYLESHEET)
    window = RunInWindow()
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
