from __future__ import annotations

from PySide6.QtCore import QEvent, QObject, Qt, QTimer
from PySide6.QtGui import QCloseEvent
from PySide6.QtWidgets import (
    QApplication,
    QComboBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QSplitter,
    QSpinBox,
    QStatusBar,
    QTabWidget,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

from servoscope.core import ServoController, ParamManager
from servoscope.core.param_manager import default_config_path
from servoscope.protocol import MotorState, PROTOCOL_REGISTRY, decode_fault_bits
from servoscope.transport import list_serial_ports

from .control_panel import ControlPanel
from .param_panel import ParamPanel
from .programmer_panel import ProgrammerPanel
from .scope_widget import ScopeWidget
from .terminal_panel import TerminalPanel


class MainWindow(QMainWindow):
    """ServoScope Main Window with fixed 40Hz UI polling and Spacebar global E-STOP."""

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("ServoScope - 伺服/FOC 电机调试上位机")
        self.resize(1600, 920)

        self.controller = ServoController(ParamManager(default_config_path().with_name("o30i.yaml")))
        self.controller.set_protocol("g491")
        self._fault_blink = False
        self._build_ui()
        self._refresh_ports()

        # Global Spacebar E-STOP filter (ignored only while typing inside text inputs)
        app = QApplication.instance()
        if app is not None:
            app.installEventFilter(self)

        # Fixed 40Hz UI refresh timer (prevents high-rate serial thread from flooding Qt event loop)
        self._ui_timer = QTimer(self)
        self._ui_timer.setInterval(25)
        self._ui_timer.timeout.connect(self._on_ui_tick)
        self._ui_timer.start()

        # Blink timer for FAULT badge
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

        # --- Top Bar: Connection + Protocol + E-STOP ---
        top_bar = QHBoxLayout()
        top_bar.setSpacing(6)

        self.combo_port = QComboBox()
        self.combo_port.setMinimumWidth(190)

        btn_refresh = QPushButton("刷新串口")
        btn_refresh.clicked.connect(self._refresh_ports)

        self.combo_baud = QComboBox()
        self.combo_baud.setEditable(True)
        for b in ("115200", "460800", "921600", "2000000"):
            self.combo_baud.addItem(b)
        self.combo_baud.setCurrentText("921600")
        self.combo_baud.setFixedWidth(95)

        self.combo_proto = QComboBox()
        self.combo_proto.addItem(PROTOCOL_REGISTRY["g491"].name, "g491")
        self.combo_proto.currentIndexChanged.connect(self._on_protocol_changed)

        self.btn_connect = QPushButton("连接串口")
        self.btn_connect.setObjectName("primaryBtn")
        self.btn_connect.clicked.connect(self._toggle_serial_connect)

        self.btn_mock = QPushButton("启动 Mock 仿真电机")
        self.btn_mock.setObjectName("successBtn")
        self.btn_mock.setVisible(False)
        self.btn_mock.clicked.connect(self._toggle_mock_connect)

        self.spin_device_id = QSpinBox()
        self.spin_device_id.setRange(1, 254)
        self.spin_device_id.setValue(99)
        self.controller.device_id = 99
        self.spin_device_id.valueChanged.connect(lambda value: setattr(self.controller, "device_id", value))
        self.btn_estop = QPushButton("限流归零停机 [Space]")
        self.btn_estop.setObjectName("estopBtn")
        self.btn_estop.clicked.connect(self.controller.estop)

        top_bar.addWidget(QLabel("端口:"))
        top_bar.addWidget(self.combo_port)
        top_bar.addWidget(btn_refresh)
        top_bar.addWidget(QLabel("波特率:"))
        top_bar.addWidget(self.combo_baud)
        top_bar.addWidget(QLabel("协议:"))
        top_bar.addWidget(self.combo_proto)
        top_bar.addWidget(QLabel("设备 ID:"))
        top_bar.addWidget(self.spin_device_id)
        top_bar.addWidget(self.btn_connect)
        top_bar.addWidget(self.btn_mock)
        top_bar.addStretch(1)
        top_bar.addWidget(self.btn_estop)
        main_layout.addLayout(top_bar)
        info = QLabel("直连电机原生串口 921600 / 8N1；位置单位为电机轴整数 rad。时间轴为主机收包时间。"
                      "G474 同时发令会覆盖目标，请调试时断开另一控制端。")
        info.setWordWrap(True)
        main_layout.addWidget(info)

        # --- Status Badges Strip ---
        badge_bar = QHBoxLayout()
        badge_bar.setSpacing(8)

        self.lbl_state = QLabel("STATE: DISCONNECTED")
        self.lbl_state.setObjectName("badge")

        self.lbl_vbus = QLabel("Vbus: --.- V")
        self.lbl_vbus.setObjectName("badge")

        self.lbl_temp = QLabel("Temp: --.- °C")
        self.lbl_temp.setObjectName("badge")

        self.lbl_rate = QLabel("RX: 0 Hz")
        self.lbl_rate.setObjectName("badge")

        self.lbl_fault = QLabel("FAULT: NONE")
        self.lbl_fault.setObjectName("badge")

        self.btn_quick_clear = QPushButton("一键清故障")
        self.btn_quick_clear.setVisible(False)
        self.btn_quick_clear.clicked.connect(self.controller.clear_fault)

        badge_bar.addWidget(self.lbl_state)
        badge_bar.addWidget(self.lbl_vbus)
        badge_bar.addWidget(self.lbl_temp)
        badge_bar.addWidget(self.lbl_rate)
        badge_bar.addWidget(self.lbl_fault)
        badge_bar.addWidget(self.btn_quick_clear)
        badge_bar.addStretch(1)
        main_layout.addLayout(badge_bar)

        # --- Center 3-Column Splitter ---
        splitter = QSplitter(Qt.Orientation.Horizontal)

        self.control_panel = ControlPanel(self.controller)
        self.control_panel.setMinimumWidth(290)
        self.control_panel.setMaximumWidth(340)

        self.scope_widget = ScopeWidget(self.controller)

        self.right_tabs = QTabWidget()
        self.right_tabs.setMinimumWidth(410)
        self.param_panel = ParamPanel(self.controller)
        self.terminal_panel = TerminalPanel(self.controller)
        self.right_tabs.addTab(self.param_panel, "参数表 (Params)")
        self.right_tabs.addTab(self.terminal_panel, "日志与终端 (Terminal)")

        splitter.addWidget(self.control_panel)
        splitter.addWidget(self.scope_widget)
        splitter.addWidget(self.right_tabs)
        splitter.setSizes([290, 780, 380])
        self.main_tabs = QTabWidget()
        self.main_tabs.addTab(splitter, "串口调试与波形")
        self.programmer_panel = ProgrammerPanel(self.controller)
        self.programmer_panel.identity_programmed.connect(self.spin_device_id.setValue)
        self.main_tabs.addTab(self.programmer_panel, "J-Link 量产烧录")
        main_layout.addWidget(self.main_tabs, 1)

        # --- Bottom Status Bar ---
        self.status_bar = QStatusBar()
        self.setStatusBar(self.status_bar)
        self.lbl_stats = QLabel("RX: 0 frames | TX: 0 frames | CRC Err: 0 | Dropped: 0 B")
        self.status_bar.addPermanentWidget(self.lbl_stats)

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

    def _toggle_serial_connect(self) -> None:
        if self.programmer_panel.busy:
            QMessageBox.information(self, "烧录进行中", "请等待烧录任务结束后再连接串口。")
            return
        if self.controller.is_connected and not self.controller.is_mock:
            self.controller.disconnect()
            self._sync_conn_buttons()
            return
        port = self.combo_port.currentData()
        if not port:
            QMessageBox.warning(self, "连接串口", "未找到可用串口，可先点击“启动 Mock 仿真电机”体验完整功能。")
            return
        try:
            baud = int(self.combo_baud.currentText().strip())
            self.controller.connect_serial(str(port), baud)
        except Exception as exc:
            QMessageBox.critical(self, "串口连接失败",
                f"无法打开 {port}：{exc}\n\n"
                "请先断开其他上位机或串口助手，再刷新串口重连。\n"
                "左右手改变的是设备 ID，不会造成 COM 端口占用。")
        self._sync_conn_buttons()

    def _toggle_mock_connect(self) -> None:
        if self.controller.is_mock:
            self.controller.disconnect()
        else:
            # Ensure dropdown matches DefaultBinaryProtocol when starting mock
            idx = self.combo_proto.findData("default_binary")
            if idx >= 0:
                self.combo_proto.setCurrentIndex(idx)
            self.controller.connect_mock(telemetry_hz=1000.0)
        self._sync_conn_buttons()

    def _sync_conn_buttons(self) -> None:
        conn = self.controller.is_connected
        mock = self.controller.is_mock
        self.btn_connect.setText("断开串口" if (conn and not mock) else "连接串口")
        self.btn_mock.setText("停止 Mock 仿真" if mock else "启动 Mock 仿真电机")
        self.control_panel.set_mock_mode_visible(mock)
        self.spin_device_id.setEnabled(not conn)
        self.combo_proto.setEnabled(not conn)

    def _toggle_fault_blink(self) -> None:
        self._fault_blink = not self._fault_blink

    def _on_ui_tick(self) -> None:
        snap = self.controller.get_snapshot()
        # USB 掉线后同步按钮与 ID 编辑状态，不保留假连接界面。
        self._sync_conn_buttons()

        # 1. Scope waveform update
        self.scope_widget.refresh_plot()

        # 2. Drain events
        self.terminal_panel.append_logs(self.controller.drain_logs())
        updates = self.controller.drain_param_updates()
        self.param_panel.apply_param_responses(updates)
        for response in updates:
            if response.param_id == 0x1A and response.ok:
                self.control_panel.combo_hand.setCurrentIndex(int(response.value))
        self.scope_widget.handle_trigger_captures(self.controller.drain_trigger_captures())

        # 3. Update status badges
        if not snap.connected:
            self.lbl_state.setText("STATE: DISCONNECTED")
            self.lbl_state.setStyleSheet("color: #8B949E;")
            self.lbl_vbus.setText("Vbus: --.- V")
            self.lbl_temp.setText("Temp: --.- °C")
            self.lbl_rate.setText("RX: 0 Hz")
            self.lbl_fault.setText("已上报故障：无（非完整故障集）")
            self.lbl_fault.setStyleSheet("")
            self.btn_quick_clear.setVisible(False)
        else:
            mode_tag = " [MOCK]" if snap.is_mock else ""
            self.lbl_state.setText("状态：协议未提供" if snap.state == MotorState.UNKNOWN else f"STATE: {snap.state.name}{mode_tag}")
            if snap.reply_age_s > 1:
                self.lbl_state.setText("等待设备应答（检查 ID / 接线）")
            if snap.hand_restart_required:
                self.lbl_state.setText("广播已请求：统一复位后按新 ID 验证" if snap.hand_broadcast else
                                       "手别已请求修改：读回后复位，按新 ID 重连")
            state_colors = {
                MotorState.IDLE: "#8B949E",
                MotorState.CALIBRATING: "#FBBF24",
                MotorState.CLOSED_LOOP: "#3FB950",
                MotorState.FAULT: "#F85149",
            }
            c = state_colors.get(snap.state, "#E6EDF3")
            self.lbl_state.setStyleSheet(f"color: {c}; border-color: {c};")
            self.lbl_vbus.setText("Vbus: 未提供")
            self.lbl_temp.setText("温度：未采集")
            self.lbl_rate.setText(f"状态回复: {snap.rx_hz:.0f} Hz")

            if snap.fault != 0:
                fault_txt = ", ".join(label for bit, label in {4: "过流", 8: "编码器"}.items() if snap.fault & bit) or f"原始位 0x{snap.fault:02X}"
                self.lbl_fault.setText(f"FAULT: {fault_txt}")
                bg = "#DA3633" if self._fault_blink else "#5C1919"
                self.lbl_fault.setStyleSheet(
                    f"background-color: {bg}; color: #FFFFFF; border-color: #F85149;"
                )
                self.btn_quick_clear.setVisible(False)
            else:
                self.lbl_fault.setText("已上报故障：无（非完整故障集）")
                self.lbl_fault.setStyleSheet("color: #3FB950;")
                self.btn_quick_clear.setVisible(False)

        if snap.stats is not None:
            st = snap.stats
            self.lbl_stats.setText(
                f"RX: {st.rx_frames} frames ({st.rx_bytes} B) | "
                f"TX: {st.tx_frames} frames | CRC Err: {st.crc_errors} | Dropped: {st.dropped_bytes} B"
            )

    def closeEvent(self, event: QCloseEvent) -> None:
        if self.programmer_panel.busy:
            QMessageBox.information(self, "烧录进行中", "请等待任务结束，或先点击中止，确保烧录记录写完后再关闭。")
            event.ignore()
            return
        self._ui_timer.stop()
        self._blink_timer.stop()
        self.controller.disconnect()
        super().closeEvent(event)
