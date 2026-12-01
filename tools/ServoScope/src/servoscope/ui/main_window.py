from __future__ import annotations

import math
from PySide6.QtCore import QEvent, QObject, Qt, QTimer, Signal
from PySide6.QtGui import QCloseEvent, QIntValidator
from PySide6.QtWidgets import (
    QApplication,
    QComboBox,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QSpinBox,
    QSplitter,
    QStatusBar,
    QTabWidget,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

from servoscope.core import ParamManager, ServoController
from servoscope.core.param_manager import default_config_path
from servoscope.protocol import MotorState, PROTOCOL_REGISTRY
from servoscope.transport import list_serial_ports

from .control_panel import ControlPanel
from .foc_widgets import KpiCard
from .multi_axis_panel import MultiAxisPanel
from .param_panel import ParamPanel
from .programmer_panel import ProgrammerPanel
from .scope_widget import ScopeWidget
from .servo_test_panel import ServoTestPanel
from .terminal_panel import TerminalPanel


class _EditableIdCombo(QComboBox):
    """可下拉选择也可手动输入设备 ID（1～254）的顶部栏组合框。"""

    valueChanged = Signal(int)

    def __init__(self, initial: int = 99, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setEditable(True)
        self.setInsertPolicy(QComboBox.InsertPolicy.NoInsert)
        self.setFixedWidth(92)
        self._value = initial
        edit = self.lineEdit()
        if edit is not None:
            edit.setValidator(QIntValidator(1, 254, self))
            edit.setPlaceholderText("ID 1~254")
            edit.editingFinished.connect(self._commit_text)
        self.set_choices([3, 7, 11, 15, 19, 99], current=initial)
        self.activated.connect(self._on_activated)

    def set_choices(self, ids: list[int], *, current: int | None = None, online: bool = False) -> None:
        target = self._value if current is None else current
        items = list(dict.fromkeys([*ids, target]))
        self.blockSignals(True)
        self.clear()
        suffix = " (在线)" if online else ""
        for dev in items:
            self.addItem(f"{dev}{suffix}", dev)
        idx = self.findData(target)
        if idx >= 0:
            self.setCurrentIndex(idx)
        else:
            self.setEditText(str(target))
        self._value = target
        self.blockSignals(False)

    def value(self) -> int:
        return self._value

    def setValue(self, val: int) -> None:
        val = max(1, min(254, int(val)))
        changed = val != self._value
        self._value = val
        self.blockSignals(True)
        idx = self.findData(val)
        if idx >= 0:
            self.setCurrentIndex(idx)
        else:
            self.setEditText(str(val))
        self.blockSignals(False)
        if changed:
            self.valueChanged.emit(val)

    def _on_activated(self, index: int) -> None:
        data = self.itemData(index)
        if data is not None:
            self.setValue(int(data))

    def _commit_text(self) -> None:
        raw = self.currentText().split()[0].strip()
        if raw.isdigit():
            self.setValue(int(raw))


class _DetachedScopeWindow(QMainWindow):
    """独立弹出的高精度示波器大窗口；关闭时自动无损停靠回主窗口。"""

    def __init__(self, on_dock) -> None:
        super().__init__()
        self._on_dock = on_dock
        self.setWindowTitle("ServoScope — 独立高精度示波器（空格急停有效）")
        self.resize(1440, 860)

    def closeEvent(self, event: QCloseEvent) -> None:
        self._on_dock()
        super().closeEvent(event)


class MainWindow(QMainWindow):
    """ServoScope Main Window — Logic 2 dark instrument shell + ODrive 3-rail workbench."""

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("ServoScope — 伺服 / FOC 电机调试上位机")
        self.resize(1600, 930)

        self.controller = ServoController(
            ParamManager(default_config_path().with_name("o30i.yaml"))
        )
        self.controller.set_protocol("g491")
        self._fault_blink = False
        self._detached_scope_win: _DetachedScopeWindow | None = None
        self._build_ui()
        self._refresh_ports()

        # Global Spacebar E-STOP filter (ignored only while typing inside text inputs)
        app = QApplication.instance()
        if app is not None:
            app.installEventFilter(self)

        # Fixed 40Hz UI refresh timer (prevents high-rate worker thread from flooding Qt event loop)
        self._ui_timer = QTimer(self)
        self._ui_timer.setInterval(25)
        self._ui_timer.timeout.connect(self._on_ui_tick)
        self._ui_timer.start()

        # Blink timer for FAULT alert
        self._blink_timer = QTimer(self)
        self._blink_timer.setInterval(400)
        self._blink_timer.timeout.connect(self._toggle_fault_blink)
        self._blink_timer.start()

    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QVBoxLayout(central)
        main_layout.setContentsMargins(8, 8, 8, 6)
        main_layout.setSpacing(6)

        # --- 1. Slim Logic 2 Top Instrument Bar ---
        top_frame = QFrame()
        top_frame.setObjectName("TopBar")
        top_bar = QHBoxLayout(top_frame)
        top_bar.setContentsMargins(10, 6, 10, 6)
        top_bar.setSpacing(6)

        brand = QLabel("SERVOSCOPE")
        brand.setStyleSheet(
            'font-family: "JetBrains Mono", Consolas, monospace; '
            "font-size: 13px; font-weight: 800; color: #38BDF8; letter-spacing: 1px; padding-right: 6px;"
        )

        self.combo_port = QComboBox()
        self.combo_port.setMinimumWidth(175)

        btn_refresh = QPushButton("刷新")
        btn_refresh.setToolTip("重新扫描可用串口")
        btn_refresh.clicked.connect(self._refresh_ports)

        self.combo_baud = QComboBox()
        self.combo_baud.setEditable(True)
        for b in ("115200", "460800", "921600", "2000000"):
            self.combo_baud.addItem(b)
        self.combo_baud.setCurrentText("921600")
        self.combo_baud.setFixedWidth(92)

        self.combo_proto = QComboBox()
        for key, protocol in PROTOCOL_REGISTRY.items():
            self.combo_proto.addItem({"g491": "G491/F503 原生串口", "f503_rtt": "F503 单轴 RTT 调试", "default_binary": "通用模型协议（演示，非F503）", "justfloat": "浮点推流（只读）"}.get(key, protocol.name), key)
        self.combo_proto.currentIndexChanged.connect(self._on_protocol_changed)

        self.combo_device_id = _EditableIdCombo(99)
        self.spin_device_id = self.combo_device_id
        self.combo_device_id.setToolTip("可直接下拉选择已扫描到的在线电机 ID，也可手动输入 1～254 回车切换")
        self.controller.device_id = 99
        self.combo_device_id.valueChanged.connect(self._device_id_changed)

        self.btn_connect = QPushButton("连接串口")
        self.btn_connect.setObjectName("primaryBtn")
        self.btn_connect.clicked.connect(self._toggle_serial_connect)

        self.btn_quick_upgrade = QPushButton("串口升级")
        self.btn_quick_upgrade.setToolTip("打开 USART1 高速串口升级（A5 5A · ~1 秒）")
        self.btn_quick_upgrade.clicked.connect(self._open_serial_upgrade)

        self.btn_mock = QPushButton("通用模型演示（非实机）")
        self.btn_mock.setObjectName("successBtn")
        self.btn_mock.setVisible(False)
        self.btn_mock.clicked.connect(self._toggle_mock_connect)

        self.btn_estop = QPushButton("全部停机 [空格]")
        self.btn_estop.setObjectName("estopBtn")
        self.btn_estop.clicked.connect(self.controller.estop)

        top_bar.addWidget(brand)
        top_bar.addWidget(QLabel("端口"))
        top_bar.addWidget(self.combo_port)
        top_bar.addWidget(btn_refresh)
        top_bar.addWidget(QLabel("波特"))
        top_bar.addWidget(self.combo_baud)
        top_bar.addWidget(QLabel("协议"))
        top_bar.addWidget(self.combo_proto)
        top_bar.addWidget(QLabel("ID"))
        top_bar.addWidget(self.spin_device_id)
        top_bar.addWidget(self.btn_connect)
        top_bar.addWidget(self.btn_quick_upgrade)
        top_bar.addWidget(self.btn_mock)
        top_bar.addStretch(1)
        top_bar.addWidget(self.btn_estop)
        main_layout.addWidget(top_frame)

        info_banner = QFrame()
        info_banner.setObjectName("InfoBanner")
        ib_l = QHBoxLayout(info_banner)
        ib_l.setContentsMargins(10, 4, 10, 4)
        ib_l.setSpacing(6)
        self.lbl_data_source = QLabel(self.controller.data_origin_description)
        self.lbl_data_source.setWordWrap(True)
        self.lbl_data_source.setStyleSheet("color: #CBD5E1; font-size: 11px;")
        ib_l.addWidget(self.lbl_data_source, 1)
        main_layout.addWidget(info_banner)

        # --- 2. Collapsible RTT High-Speed 通道 Drawer (default collapsed) ---
        self._build_rtt_controls(main_layout)

        # --- 3. Compact Instrument KPI Strip + Status Badges ---
        kpi_row = QHBoxLayout()
        kpi_row.setContentsMargins(0, 0, 0, 0)
        kpi_row.setSpacing(6)

        # Compact status & fault badge cluster
        status_card = QFrame()
        status_card.setObjectName("Card")
        status_card.setFixedHeight(54)
        st_v = QVBoxLayout(status_card)
        st_v.setContentsMargins(9, 4, 9, 4)
        st_v.setSpacing(3)

        st_top = QHBoxLayout()
        st_top.setSpacing(6)
        self.lbl_state = QLabel("状态：未连接")
        self.lbl_state.setObjectName("badge")
        self.lbl_rate = QLabel("接收： 0 Hz")
        self.lbl_rate.setObjectName("badge")
        st_top.addWidget(self.lbl_state)
        st_top.addWidget(self.lbl_rate)
        st_top.addStretch(1)

        st_bot = QHBoxLayout()
        st_bot.setSpacing(6)
        self.lbl_fault = QLabel("已上报故障：无（非完整故障集）")
        self.lbl_fault.setObjectName("badge")
        self.btn_quick_clear = QPushButton("清故障")
        self.btn_quick_clear.setVisible(False)
        self.btn_quick_clear.clicked.connect(self.controller.clear_fault)
        self.lbl_vbus = QLabel("母线： --.- V")
        self.lbl_vbus.setObjectName("KpiSub")
        self.lbl_temp = QLabel("温度： --.- °C")
        self.lbl_temp.setObjectName("KpiSub")
        st_bot.addWidget(self.lbl_fault)
        st_bot.addWidget(self.btn_quick_clear)
        st_bot.addWidget(self.lbl_vbus)
        st_bot.addWidget(self.lbl_temp)
        st_bot.addStretch(1)

        st_v.addLayout(st_top)
        st_v.addLayout(st_bot)
        kpi_row.addWidget(status_card, 2)

        # 4 tabular-monospace instrument KPI cards (zero jitter at 40Hz)
        self.kpi_pos = KpiCard("机械位置", "rad", max_abs=6.283, accent_color="#38BDF8")
        self.kpi_vel = KpiCard("机械速度", "rad/s", max_abs=120.0, accent_color="#10B981")
        self.kpi_iq = KpiCard("转矩电流", "A", max_abs=10.0, accent_color="#F59E0B")
        self.kpi_bus = KpiCard("母线 / 通信", "V / Hz", max_abs=48.0, accent_color="#A78BFA")
        for card in (self.kpi_pos, self.kpi_vel, self.kpi_iq, self.kpi_bus):
            kpi_row.addWidget(card, 1)

        main_layout.addLayout(kpi_row)

        # --- 4. Four Main Functional Tabs (fixed order per smoke-test contract) ---
        self.main_tabs = QTabWidget()

        # Tab 0: Single Axis Fine-Tuning (ODrive Left Dock + 3-Rail Scope + Logic 2 Right Activity Rail)
        single_axis = QWidget()
        single_layout = QVBoxLayout(single_axis)
        single_layout.setContentsMargins(6, 6, 6, 6)
        single_layout.setSpacing(6)

        focus_bar = QFrame()
        focus_bar.setObjectName("SubBar")
        fb_l = QHBoxLayout(focus_bar)
        fb_l.setContentsMargins(8, 4, 8, 4)
        fb_l.setSpacing(8)

        self.btn_toggle_ctrl = QPushButton("◧ 控制栏")
        self.btn_toggle_ctrl.setCheckable(True)
        self.btn_toggle_ctrl.setChecked(True)
        self.btn_toggle_ctrl.setObjectName("GhostBtn")

        lbl_f = QLabel("焦点轴:")
        lbl_f.setObjectName("SectionTitle")
        self.combo_focus = QComboBox()
        self.combo_focus.setFixedWidth(96)
        self.combo_focus.currentIndexChanged.connect(self._focus_changed)

        self._lbl_transport_pill = QLabel("连接：未连接")
        self._lbl_transport_pill.setObjectName("badge")

        info = QLabel(
            "原生串口 921600/8N1 · 位置单位整数 rad · 调试时请断开 G474 等另一控制端"
        )
        info.setObjectName("MutedNote")

        fb_l.addWidget(self.btn_toggle_ctrl)
        fb_l.addWidget(lbl_f)
        fb_l.addWidget(self.combo_focus)
        fb_l.addWidget(self._lbl_transport_pill)
        fb_l.addWidget(info, 1)
        single_layout.addWidget(focus_bar)

        # Horizontal body: Splitter(Control | 3-Rail Scope | Collapsible Drawer) + Logic 2 Activity Rail
        work_row = QHBoxLayout()
        work_row.setContentsMargins(0, 0, 0, 0)
        work_row.setSpacing(6)

        splitter = QSplitter(Qt.Orientation.Horizontal)

        self.control_panel = ControlPanel(self.controller)
        self.control_panel.setMinimumWidth(268)
        self.control_panel.setMaximumWidth(330)
        self.btn_toggle_ctrl.toggled.connect(self.control_panel.setVisible)

        self.scope_widget = ScopeWidget(self.controller)
        self.scope_widget.detach_toggled.connect(self._set_scope_detached)

        self._scope_host = QWidget()
        self._scope_host_layout = QVBoxLayout(self._scope_host)
        self._scope_host_layout.setContentsMargins(0, 0, 0, 0)
        self._scope_host_layout.setSpacing(0)
        self._scope_host_layout.addWidget(self.scope_widget)

        self._scope_placeholder = QFrame()
        self._scope_placeholder.setObjectName("Card")
        ph_l = QVBoxLayout(self._scope_placeholder)
        ph_l.setAlignment(Qt.AlignmentFlag.AlignCenter)
        ph_l.setSpacing(10)
        ph_lbl = QLabel("示波器已在独立大窗口中运行（支持拖至副屏或最大化）")
        ph_lbl.setStyleSheet("color: #94A3B8; font-size: 13px; font-weight: 600;")
        ph_btn = QPushButton("⤡ 收回主窗口")
        ph_btn.setObjectName("primaryBtn")
        ph_btn.clicked.connect(lambda: self._set_scope_detached(False))
        ph_l.addWidget(ph_lbl, 0, Qt.AlignmentFlag.AlignCenter)
        ph_l.addWidget(ph_btn, 0, Qt.AlignmentFlag.AlignCenter)
        self._scope_placeholder.setVisible(False)
        self._scope_host_layout.addWidget(self._scope_placeholder)

        # Collapsible Logic 2 Right Drawer housing ParamPanel & TerminalPanel
        self._side_drawer = QFrame()
        self._side_drawer.setObjectName("SideDrawer")
        self._side_drawer.setMinimumWidth(330)
        drawer_l = QVBoxLayout(self._side_drawer)
        drawer_l.setContentsMargins(4, 4, 4, 4)
        drawer_l.setSpacing(0)

        self.right_tabs = QTabWidget()
        self.param_panel = ParamPanel(self.controller)
        self.terminal_panel = TerminalPanel(self.controller)
        self.right_tabs.addTab(self.param_panel, "参数表")
        self.right_tabs.addTab(self.terminal_panel, "日志终端")
        self.right_tabs.currentChanged.connect(self._on_right_tab_changed)
        drawer_l.addWidget(self.right_tabs)

        splitter.addWidget(self.control_panel)
        splitter.addWidget(self._scope_host)
        splitter.addWidget(self._side_drawer)
        splitter.setStretchFactor(0, 0)
        splitter.setStretchFactor(1, 1)
        splitter.setStretchFactor(2, 0)
        splitter.setSizes([285, 860, 365])

        # Ultra-slim Logic 2 Vertical Activity Rail (44px)
        rail = QFrame()
        rail.setObjectName("ActivityRail")
        rail.setFixedWidth(46)
        rail_l = QVBoxLayout(rail)
        rail_l.setContentsMargins(0, 8, 0, 8)
        rail_l.setSpacing(4)

        self._rail_btns: list[QPushButton] = []
        for idx, text in enumerate(("参数\n表", "日志\n终端")):
            btn = QPushButton(text)
            btn.setObjectName("RailBtn")
            btn.setCheckable(True)
            btn.setChecked(idx == 0)
            btn.clicked.connect(lambda checked, i=idx: self._toggle_drawer(i, checked))
            rail_l.addWidget(btn)
            self._rail_btns.append(btn)
        rail_l.addStretch(1)

        work_row.addWidget(splitter, 1)
        work_row.addWidget(rail)
        single_layout.addLayout(work_row, 1)

        self.main_tabs.addTab(single_axis, "单轴精调")

        # Tab 1: Multi-Axis Bus Control
        self.multi_axis_panel = MultiAxisPanel(self.controller)
        self.multi_axis_panel.focus_requested.connect(self._focus_requested)
        self.main_tabs.addTab(self.multi_axis_panel, "多路总控（5 路 / N 路）")

        # Tab 2: Servo Commissioning & Automated Test Bench
        self.servo_test_panel = ServoTestPanel(
            self.controller,
            self.multi_axis_panel.selected_ids,
            self.scope_widget.active_dataset,
        )
        self.main_tabs.addTab(self.servo_test_panel, "伺服测试台")

        # Tab 3: Firmware Upgrade (USART1 Fast Boot) & J-Link Production Programmer
        self.programmer_panel = ProgrammerPanel(self.controller)
        self.programmer_panel.identity_programmed.connect(self.combo_device_id.setValue)
        self.programmer_panel.serial_upgrade_finished.connect(self._on_serial_upgrade_finished)
        self.main_tabs.addTab(self.programmer_panel, "固件升级与烧录")
        self.main_tabs.currentChanged.connect(self._on_main_tab_changed)

        main_layout.addWidget(self.main_tabs, 1)

        # --- 5. Bottom Monospace Telemetry Status Bar ---
        self.status_bar = QStatusBar()
        self.setStatusBar(self.status_bar)
        self.lbl_stats = QLabel("接收： 0 帧 | 发送： 0 帧 | 校验错误： 0 | 丢弃： 0 B")
        self.status_bar.addPermanentWidget(self.lbl_stats)
        self._sync_focus_selector()
        self.control_panel.refresh_capabilities()

    def _on_main_tab_changed(self, index: int) -> None:
        if self.main_tabs.widget(index) is self.programmer_panel:
            self._sync_upgrade_context()

    def _sync_upgrade_context(self) -> None:
        port_name = str(self.combo_port.currentData() or "")
        baud = self.combo_baud.currentText().strip() or "921600"
        self.programmer_panel.sync_bus_context(port_name, baud, self.controller.get_active_ids())

    def _on_serial_upgrade_finished(self, port_name: str, baud: int, should_reconnect: bool) -> None:
        if should_reconnect and port_name and self.controller.transport_mode == "disconnected":
            QTimer.singleShot(350, lambda: self._reconnect_after_upgrade(port_name, baud))
        self._sync_conn_buttons()

    def _reconnect_after_upgrade(self, port_name: str, baud: int) -> None:
        if self.programmer_panel.busy or self.controller.is_connected:
            return
        try:
            self.controller.connect_serial(port_name, baud)
            self._auto_scan_online_ids()
        except Exception:
            pass
        self._sync_conn_buttons()

    def _auto_scan_online_ids(self) -> None:
        from servoscope.protocol.g491 import G491Protocol

        if not isinstance(self.controller.protocol, G491Protocol):
            return
        candidates = list(dict.fromkeys([3, 7, 11, 15, 19, 99, self.combo_device_id.value()]))
        try:
            found = self.controller.scan_bus(candidates, timeout_s=0.035)
        except Exception:
            found = []
        if found:
            self.controller.set_active_ids(found)
            self.combo_device_id.set_choices(found, current=found[0], online=True)
            self._sync_focus_selector()
            self._refresh_axis_widgets()
            self._sync_upgrade_context()

    def _open_serial_upgrade(self) -> None:
        self.main_tabs.setCurrentWidget(self.programmer_panel)
        self._sync_upgrade_context()
        port_name = self.combo_port.currentData() or self.combo_port.currentText()
        baud = self.combo_baud.currentText().strip() or "921600"
        self.programmer_panel.focus_serial_upgrade(str(port_name), baud)

    def _set_scope_detached(self, detached: bool) -> None:
        if detached:
            if self._detached_scope_win is not None:
                self._detached_scope_win.raise_()
                self._detached_scope_win.activateWindow()
                return
            self._scope_host_layout.removeWidget(self.scope_widget)
            self._scope_placeholder.setVisible(True)
            win = _DetachedScopeWindow(lambda: self._set_scope_detached(False))
            win.setCentralWidget(self.scope_widget)
            self.scope_widget.show()
            self.scope_widget.set_detached_state(True)
            self._detached_scope_win = win
            win.show()
        else:
            win = self._detached_scope_win
            if win is None:
                return
            self._detached_scope_win = None
            win.takeCentralWidget()
            self._scope_placeholder.setVisible(False)
            self._scope_host_layout.insertWidget(0, self.scope_widget)
            self.scope_widget.show()
            self.scope_widget.set_detached_state(False)
            win.close()
            win.deleteLater()

    def _toggle_drawer(self, index: int, checked: bool) -> None:
        for i, btn in enumerate(self._rail_btns):
            if i != index:
                btn.blockSignals(True)
                btn.setChecked(False)
                btn.blockSignals(False)
        self._side_drawer.setVisible(checked)
        if checked:
            self.right_tabs.blockSignals(True)
            self.right_tabs.setCurrentIndex(index)
            self.right_tabs.blockSignals(False)

    def _on_right_tab_changed(self, index: int) -> None:
        if not self._side_drawer.isVisible():
            return
        for i, btn in enumerate(self._rail_btns):
            btn.blockSignals(True)
            btn.setChecked(i == index)
            btn.blockSignals(False)

    def _build_rtt_controls(self, layout: QVBoxLayout) -> None:
        self.rtt_group = QGroupBox("SEGGER RTT 高速通道配置（展开启用 · 默认热挂载不复位）")
        self.rtt_group.setObjectName("RttGroup")
        self.rtt_group.setCheckable(True)
        self.rtt_group.setChecked(False)
        group_layout = QVBoxLayout(self.rtt_group)
        group_layout.setContentsMargins(6, 4, 6, 4)
        group_layout.setSpacing(4)

        self.rtt_options = QWidget()
        grid = QGridLayout(self.rtt_options)
        grid.setContentsMargins(2, 4, 2, 2)
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(4)

        self.combo_rtt_mode = QComboBox()
        self.combo_rtt_mode.addItem("J-Link RTT 直连", "jlink")
        self.combo_rtt_mode.addItem("RTT 网络连接（Ozone）", "tcp")

        self.combo_rtt_chip = QComboBox()
        self.combo_rtt_chip.setEditable(True)
        self.combo_rtt_chip.addItems(["GD32F503CEO7", "GD32F503CE", "STM32G491KC", "Cortex-M4"])

        self.spin_rtt_speed = QSpinBox()
        self.spin_rtt_speed.setRange(5, 50000)
        self.spin_rtt_speed.setValue(4000)

        self.edit_rtt_serial = QLineEdit()
        self.edit_rtt_serial.setPlaceholderText("留空自动选择单探针")

        self.spin_rtt_up = QSpinBox()
        self.spin_rtt_down = QSpinBox()
        for spin in (self.spin_rtt_up, self.spin_rtt_down):
            spin.setRange(0, 255)
            spin.setValue(1)

        self.edit_rtt_address = QLineEdit()
        self.edit_rtt_address.setPlaceholderText("留空搜索，如 0x20000000")

        self.edit_rtt_host = QLineEdit("127.0.0.1")
        self.spin_rtt_port = QSpinBox()
        self.spin_rtt_port.setRange(1, 65535)
        self.spin_rtt_port.setValue(19021)

        self.spin_rtt_sample_rate = QSpinBox()
        self.spin_rtt_sample_rate.setRange(0, 10_000_000)
        self.spin_rtt_sample_rate.setValue(20000)
        self.spin_rtt_sample_rate.setToolTip(
            "仅用于 JustFloat；需与固件实际输出采样率一致，0 使用主机接收时间"
        )

        fields = [
            ("RTT 模式", self.combo_rtt_mode),
            ("芯片型号", self.combo_rtt_chip),
            ("SWD (kHz)", self.spin_rtt_speed),
            ("探针序列号", self.edit_rtt_serial),
            ("上行通道", self.spin_rtt_up),
            ("下行通道", self.spin_rtt_down),
            ("RTT 地址", self.edit_rtt_address),
            ("TCP 主机", self.edit_rtt_host),
            ("TCP 端口", self.spin_rtt_port),
            ("浮点推流频率（Hz）", self.spin_rtt_sample_rate),
        ]
        for index, (title, widget) in enumerate(fields):
            row, column = divmod(index, 5)
            lbl = QLabel(title)
            lbl.setObjectName("KpiTitle")
            grid.addWidget(lbl, row * 2, column)
            grid.addWidget(widget, row * 2 + 1, column)

        self.btn_rtt_connect = QPushButton("连接 RTT")
        self.btn_rtt_connect.setObjectName("primaryBtn")
        self.btn_rtt_connect.clicked.connect(self._toggle_rtt_connect)
        grid.addWidget(self.btn_rtt_connect, 4, 0)

        note = QLabel(
            "直连独占 J-Link 探针；与 Ozone 同用时请切至 RTT TCP 服务（默认 127.0.0.1:19021）。"
        )
        note.setObjectName("MutedNote")
        note.setWordWrap(True)
        grid.addWidget(note, 4, 1, 1, 4)

        group_layout.addWidget(self.rtt_options)
        self.rtt_options.setVisible(False)
        self.rtt_group.toggled.connect(self.rtt_options.setVisible)
        self.rtt_group.toggled.connect(self._sync_rtt_controls)
        self.combo_rtt_mode.currentIndexChanged.connect(self._sync_rtt_controls)
        layout.addWidget(self.rtt_group)
        self._sync_rtt_controls()

    def _sync_rtt_controls(self) -> None:
        editable = not self.controller.is_connected
        direct = self.combo_rtt_mode.currentData() == "jlink"
        self.combo_rtt_mode.setEnabled(editable)
        for widget in (
            self.combo_rtt_chip,
            self.spin_rtt_speed,
            self.edit_rtt_serial,
            self.spin_rtt_up,
            self.spin_rtt_down,
            self.edit_rtt_address,
        ):
            widget.setEnabled(editable and direct)
        if self.combo_proto.currentData() == "f503_rtt":
            for widget in (self.spin_rtt_up, self.spin_rtt_down, self.edit_rtt_address):
                widget.setEnabled(editable)
        for widget in (self.edit_rtt_host, self.spin_rtt_port):
            widget.setEnabled(editable and not direct)
        self.spin_rtt_sample_rate.setEnabled(editable)

    def _toggle_rtt_connect(self) -> None:
        if self.programmer_panel.busy:
            QMessageBox.information(self, "烧录进行中", "请等待烧录结束后再连接 RTT。")
            return
        if self.controller.is_rtt:
            self.controller.disconnect()
        else:
            try:
                address = self.edit_rtt_address.text().strip()
                if self.combo_proto.currentData() == "f503_rtt":
                    self.controller.set_active_ids([self.controller.focused_id])
                self.controller.connect_rtt(
                    self.combo_rtt_mode.currentData(),
                    chip_name=self.combo_rtt_chip.currentText().strip(),
                    speed_khz=self.spin_rtt_speed.value(),
                    serial_no=self.edit_rtt_serial.text().strip(),
                    up_channel=self.spin_rtt_up.value(),
                    down_channel=self.spin_rtt_down.value(),
                    rtt_address=int(address, 0) if address else None,
                    host=self.edit_rtt_host.text().strip(),
                    port=self.spin_rtt_port.value(),
                    sample_rate_hz=self.spin_rtt_sample_rate.value(),
                )
                self.scope_widget.sync_channels()
            except Exception as exc:
                QMessageBox.critical(self, "RTT 连接失败", str(exc))
        self._sync_conn_buttons()

    def _device_id_changed(self, value: int) -> None:
        self.controller.device_id = value
        if hasattr(self, "combo_focus"):
            self._sync_focus_selector()
        if hasattr(self, "param_panel"):
            self._refresh_axis_widgets()

    def _sync_focus_selector(self) -> None:
        ids = self.controller.get_active_ids()
        if [self.combo_focus.itemData(i) for i in range(self.combo_focus.count())] != ids:
            self.combo_focus.blockSignals(True)
            self.combo_focus.clear()
            for device in ids:
                self.combo_focus.addItem(f"ID {device}", device)
            self.combo_focus.blockSignals(False)
        index = self.combo_focus.findData(self.controller.focused_id)
        if self.combo_focus.currentIndex() != index:
            self.combo_focus.setCurrentIndex(index)
        if self.combo_device_id.value() != self.controller.focused_id:
            self.combo_device_id.blockSignals(True)
            self.combo_device_id.setValue(self.controller.focused_id)
            self.combo_device_id.blockSignals(False)

    def _focus_changed(self) -> None:
        device = self.combo_focus.currentData()
        if device is not None:
            self.controller.set_focused_axis(device)
            self._refresh_axis_widgets()

    def _focus_requested(self, device: int) -> None:
        self.controller.set_focused_axis(device)
        self._sync_focus_selector()
        self._refresh_axis_widgets()
        self.main_tabs.setCurrentIndex(0)

    def _refresh_axis_widgets(self) -> None:
        self.param_panel.populate_tree()
        self.scope_widget.sync_channels()
        self.control_panel.refresh_capabilities()

    def eventFilter(self, watched: QObject, event: QEvent) -> bool:
        if event.type() == QEvent.Type.KeyPress and event.key() == Qt.Key.Key_Space:
            focus = QApplication.focusWidget()
            if not isinstance(focus, (QLineEdit, QPlainTextEdit, QTextEdit)):
                self.controller.estop()
                return True
        return super().eventFilter(watched, event)

    def _refresh_ports(self) -> None:
        self.combo_port.clear()
        ports = list_serial_ports()
        if not ports:
            self.combo_port.addItem("未检测到串口", "")
            return
        for dev, desc in ports:
            self.combo_port.addItem(desc, dev)

    def _on_protocol_changed(self) -> None:
        key = self.combo_proto.currentData()
        if key:
            self.controller.set_protocol(str(key))
            self._refresh_axis_widgets()

    def _toggle_serial_connect(self) -> None:
        if self.programmer_panel.busy:
            QMessageBox.information(self, "烧录进行中", "请等待烧录任务结束后再连接串口。")
            return
        if self.controller.transport_mode == "serial":
            self.controller.disconnect()
            self._sync_conn_buttons()
            return
        port = self.combo_port.currentData()
        if not port:
            QMessageBox.warning(
                self, "连接串口", "未找到可用串口，可先点击“电机仿真”或展开 RTT 通道体验完整功能。"
            )
            return
        try:
            baud = int(self.combo_baud.currentText().strip())
            self.controller.connect_serial(str(port), baud)
            self._auto_scan_online_ids()
        except Exception as exc:
            QMessageBox.critical(
                self,
                "串口连接失败",
                f"无法打开 {port}：{exc}\n\n"
                "请先断开其他上位机或串口助手，再刷新串口重连。\n"
                "左右手改变的是设备 ID，不会造成 COM 端口占用。",
            )
        self._sync_conn_buttons()

    def _toggle_mock_connect(self) -> None:
        if self.controller.is_mock:
            self.controller.disconnect()
        else:
            if self.programmer_panel.busy:
                QMessageBox.information(self, "烧录进行中", "请等待烧录结束后再启动仿真。")
                return
            if self.controller.is_connected:
                self.controller.disconnect()
            from servoscope.protocol.g491 import G491Protocol

            self.controller._push_log("INFO", "进入本地通用模型演示，参数和波形不来自真实电机，也不对应F503固件参数表。")
            native = isinstance(self.controller.protocol, G491Protocol)
            self.controller.connect_mock(telemetry_hz=1000.0, native=native)
            self.combo_proto.blockSignals(True)
            target_key = (
                "g491"
                if native or len(self.controller.get_active_ids()) > 1
                else "default_binary"
            )
            self.combo_proto.setCurrentIndex(self.combo_proto.findData(target_key))
            self.combo_proto.blockSignals(False)
            self._refresh_axis_widgets()
        self._sync_conn_buttons()

    def _sync_conn_buttons(self) -> None:
        conn = self.controller.is_connected
        mock = self.controller.is_mock
        tmode = self.controller.transport_mode
        self.btn_connect.setText("断开串口" if tmode == "serial" else "连接串口")
        self.btn_rtt_connect.setText("断开 RTT" if self.controller.is_rtt else "连接 RTT")
        self._sync_rtt_controls()
        self.btn_mock.setText("停止模型演示" if mock else "通用模型演示（非实机）")
        self.control_panel.set_mock_mode_visible(mock)
        # 连接后依然允许在顶部下拉/输入切换目标电机 ID
        self.combo_device_id.setEnabled(not self.controller.is_rtt)
        self.control_panel.refresh_capabilities()
        self.scope_widget.refresh_capabilities()
        self.combo_proto.setEnabled(not conn)

        link_labels = {
            "disconnected": ("连接：未连接", "#64748B"),
            "serial": ("连接：串口", "#38BDF8"),
            "rtt_jlink": ("连接：J-Link RTT", "#10B981"),
            "rtt_tcp": ("连接：RTT网络", "#2DD4BF"),
            "mock": ("模型演示：非实机", "#A78BFA"),
        }
        txt, color = link_labels.get(tmode, ("LINK: " + tmode.upper(), "#8B98AB"))
        self._lbl_transport_pill.setText(txt)
        self._lbl_transport_pill.setStyleSheet(f"color: {color}; border-color: {color};")

    def _toggle_fault_blink(self) -> None:
        self._fault_blink = not self._fault_blink

    def _read_foc_limits_locked(self) -> tuple[float, int]:
        i_limit = 5.0
        pole_pairs = 7
        with self.controller.state_lock:
            for meta in self.controller.param_manager.params.values():
                if meta.name in ("current_limit", "curr_limit") and meta.device_value > 0:
                    i_limit = float(meta.device_value)
                elif meta.name == "pole_pairs" and meta.device_value >= 1:
                    pole_pairs = int(round(meta.device_value))
        return i_limit, pole_pairs

    def _on_ui_tick(self) -> None:
        self.controller.touch_debug_ui()
        self.lbl_data_source.setText(self.controller.data_origin_description)
        self.param_panel.refresh_source()
        snap = self.controller.get_snapshot()
        self._sync_conn_buttons()

        # 1. Refresh waveforms & subpanels
        self._sync_focus_selector()
        self.scope_widget.refresh_plot()
        self.multi_axis_panel.refresh()
        self.servo_test_panel.refresh()

        # 2. Drain queued events
        self.terminal_panel.append_logs(self.controller.drain_logs())
        updates = self.controller.drain_param_updates()
        updates = [r for r in updates if r.device_id in (0, self.controller.focused_id)]
        self.param_panel.apply_param_responses(updates)
        for response in updates:
            if response.param_id == 0x1A and response.ok:
                self.control_panel.combo_hand.setCurrentIndex(int(response.value))
        self.scope_widget.handle_trigger_captures(self.controller.drain_trigger_captures())

        # 3. Update KPI Cards, FOC Vector Dial & Status Badges
        ch = snap.latest_channels
        iq_fb = ch[1] if len(ch) > 1 else float("nan")
        id_fb = ch[2] if len(ch) > 2 else float("nan")
        vel_fb = ch[4] if len(ch) > 4 else float("nan")
        pos_ref = ch[5] if len(ch) > 5 else float("nan")
        pos_fb = ch[6] if len(ch) > 6 else float("nan")
        i_limit, pole_pairs = self._read_foc_limits_locked()
        caps = self.controller.protocol.capabilities

        if snap.connected:
            ref_txt = f"Ref {pos_ref:+.2f}" if math.isfinite(pos_ref) else "rad"
            self.kpi_pos.set_numeric(pos_fb, "{:+.3f}", max_abs=max(abs(pos_fb), 6.283), subtitle=ref_txt)
            self.kpi_vel.set_numeric(vel_fb, "{:+.2f}", max_abs=120.0)
            self.kpi_iq.set_numeric(
                iq_fb,
                "{:+.3f}" if caps.supports_signed_iq else "{:.3f}",
                max_abs=max(i_limit, 0.5),
                warn_abs=i_limit * 0.80,
                fault_abs=i_limit * 0.96,
                subtitle=f"Lim {i_limit:g}A",
            )
            if caps.supports_vbus_temp and math.isfinite(snap.vbus):
                temp_sub = f"{snap.temperature_c:.1f}°C" if math.isfinite(snap.temperature_c) else "V"
                self.kpi_bus.set_numeric(snap.vbus, "{:.2f}V", max_abs=48.0, subtitle=temp_sub)
            else:
                self.kpi_bus.set_text_state(
                    f"{snap.rx_hz:.0f} Hz",
                    subtitle=f"ID {snap.device_id}",
                    level="accent" if snap.online else "",
                    ratio=min(snap.rx_hz / 1000.0, 1.0),
                )
            self.control_panel.update_foc_dial(
                id_fb,
                iq_fb,
                pos_fb,
                i_limit=i_limit,
                pole_pairs=pole_pairs,
                signed_iq=caps.supports_signed_iq,
            )
        else:
            for card in (self.kpi_pos, self.kpi_vel, self.kpi_iq, self.kpi_bus):
                card.set_numeric(float("nan"))
            self.control_panel.update_foc_dial(
                float("nan"),
                float("nan"),
                float("nan"),
                i_limit=i_limit,
                pole_pairs=pole_pairs,
                signed_iq=caps.supports_signed_iq,
            )

        if not snap.connected:
            self.lbl_state.setText("状态：未连接")
            self.lbl_state.setStyleSheet("color: #8B98AB;")
            self.lbl_vbus.setText("母线： --.- V")
            self.lbl_temp.setText("温度： --.- °C")
            self.lbl_rate.setText("接收： 0 Hz")
            self.lbl_fault.setText("已上报故障：无（非完整故障集）")
            self.lbl_fault.setStyleSheet("color: #8B98AB;")
            self.btn_quick_clear.setVisible(False)
        else:
            mode_tag = f" [{self.controller.transport_mode.upper()}]"
            self.lbl_state.setText(
                f"状态：协议未提供{mode_tag}"
                if snap.state == MotorState.UNKNOWN
                else f"状态：{ {MotorState.IDLE: '停机', MotorState.CALIBRATING: '校准中', MotorState.CLOSED_LOOP: '闭环运行', MotorState.FAULT: '故障'}.get(snap.state, '未知')}{mode_tag}"
            )
            if snap.reply_age_s > 1.0:
                self.lbl_state.setText("等待设备应答（检查 ID / 接线）")
            if snap.hand_restart_required:
                self.lbl_state.setText(
                    "广播已请求：统一复位后按新 ID 验证"
                    if snap.hand_broadcast
                    else "手别已请求修改：读回后复位，按新 ID 重连"
                )
            state_colors = {
                MotorState.IDLE: "#8B98AB",
                MotorState.CALIBRATING: "#F59E0B",
                MotorState.CLOSED_LOOP: "#10B981",
                MotorState.FAULT: "#EF4444",
            }
            c = state_colors.get(snap.state, "#38BDF8")
            self.lbl_state.setStyleSheet(f"color: {c}; border-color: {c};")
            available = caps.supports_vbus_temp and math.isfinite(snap.vbus)
            self.lbl_vbus.setText(f"母线： {snap.vbus:.2f} V" if available else "母线： 未提供")
            self.lbl_temp.setText(
                f"温度：{snap.temperature_c:.1f} °C" if caps.supports_vbus_temp and math.isfinite(snap.temperature_c) else "温度：未采集"
            )
            self.lbl_rate.setText(f"接收： {snap.rx_hz:.0f} Hz")

            if snap.fault != 0:
                fault_txt = (
                    ", ".join(
                        label
                        for bit, label in ({4: "过流", 8: "编码器"} if self.combo_proto.currentData() == "g491" else {1: "母线异常", 2: "欠压", 4: "过流", 8: "过温", 16: "编码器", 32: "采样/时序/硬件保护", 64: "驱动或控制故障"}).items()
                        if snap.fault & bit
                    )
                    or f"原始位 0x{snap.fault:02X}"
                )
                self.lbl_fault.setText(f"故障： {fault_txt}")
                bg = "#DC2626" if self._fault_blink else "#5C1919"
                self.lbl_fault.setStyleSheet(
                    f"background-color: {bg}; color: #FFFFFF; border-color: #F87171;"
                )
                self.btn_quick_clear.setVisible(caps.supports_clear_fault)
            else:
                self.lbl_fault.setText("已上报故障：无（非完整故障集）")
                self.lbl_fault.setStyleSheet("color: #34D399; border-color: #1F4B3B;")
                self.btn_quick_clear.setVisible(False)

        if snap.stats is not None:
            st = snap.stats
            self.lbl_stats.setText(
                f"接收： {st.rx_frames} 帧 ({st.rx_bytes} B)  |  "
                f"发送： {st.tx_frames} 帧  |  校验错误： {st.crc_errors}  |  丢弃： {st.dropped_bytes} B"
            )

    def closeEvent(self, event: QCloseEvent) -> None:
        if self.programmer_panel.busy:
            QMessageBox.information(
                self, "烧录进行中", "请等待任务结束，或先点击中止，确保烧录记录写完后再关闭。"
            )
            event.ignore()
            return
        if self._detached_scope_win is not None:
            self._set_scope_detached(False)
        self._ui_timer.stop()
        self._blink_timer.stop()
        self.servo_test_panel.runner.cancel()
        self.servo_test_panel.runner.join(0.7)
        self.controller.disconnect()
        super().closeEvent(event)
