"""固件升级与量产烧录界面：集成 USART1 高速串口升级（A5 5A · ~1 秒）与 J-Link 量产烧录。"""
from __future__ import annotations

import json
from pathlib import Path

from PySide6.QtCore import QSettings, QStandardPaths, QThread, Signal
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QFileDialog,
    QFormLayout,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QSpinBox,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)
from servoscope.core.jlink_programmer import (
    ACTIONS,
    History,
    Job,
    Programmer,
    decode_identity,
    default_firmware,
    detect_jlink,
    identity_bytes,
)
from servoscope.core.serial_upgrader import (
    FastSerialUpgrader,
    UpgradeResult,
    boot_crc32,
    default_app_bin,
)
from servoscope.transport import list_serial_ports


class ProgrammingWorker(QThread):
    message = Signal(str)
    completed = Signal(dict)

    def __init__(self, job, parent=None):
        super().__init__(parent)
        self.job = job
        self.programmer = Programmer(self.message.emit)

    def run(self):
        try:
            self.completed.emit(self.programmer.execute(self.job))
        except Exception as exc:
            self.completed.emit({"result": "失败", "error": str(exc), "action": self.job.action})


class SerialUpgradeWorker(QThread):
    """后台执行 USART1 A5 5A 高速串口升级，避免阻塞 Qt 主线程。"""

    message = Signal(str)
    progress = Signal(int, int, float)
    stage = Signal(str, str)
    completed = Signal(object)
    failed = Signal(str)

    def __init__(
        self,
        port_name: str,
        baudrate: int,
        firmware_path: Path,
        target_ids: list[int],
        parent=None,
    ):
        super().__init__(parent)
        self.port_name = port_name
        self.baudrate = baudrate
        self.firmware_path = firmware_path
        self.target_ids = target_ids
        self.upgrader = FastSerialUpgrader(
            log=self.message.emit,
            progress=self.progress.emit,
            stage=self.stage.emit,
        )

    def run(self):
        try:
            results = self.upgrader.upgrade_file(
                self.port_name, self.baudrate, self.firmware_path, target_ids=self.target_ids
            )
            self.completed.emit(results)
        except Exception as exc:
            self.failed.emit(str(exc))


class ProgrammerPanel(QWidget):
    """固件升级与量产烧录总面板：同时承载 USART1 高速串口升级与 J-Link SWD 量产烧录。"""

    identity_programmed = Signal(int)
    serial_upgrade_finished = Signal(str, int, bool)

    def __init__(self, controller, parent=None):
        super().__init__(parent)
        self.controller = controller
        self.worker = None
        self.serial_worker: SerialUpgradeWorker | None = None
        self._upg_resume_info: tuple[str, int, bool] | None = None
        self.settings = QSettings("O30i", "ServoScope烧录")

        root_layout = QVBoxLayout(self)
        root_layout.setContentsMargins(8, 8, 8, 8)
        root_layout.setSpacing(8)

        self.sub_tabs = QTabWidget()
        self.sub_tabs.addTab(self._build_serial_upgrade_tab(), "USART1 串口高速升级（A5 5A · ~1 秒）")
        self.sub_tabs.addTab(self._build_jlink_tab(), "J-Link 量产烧录（SWD）")
        root_layout.addWidget(self.sub_tabs, 1)

    # ------------------------------------------------------------------
    # Subtab 0: USART1 Fast Serial Boot Upgrade
    # ------------------------------------------------------------------
    def _build_serial_upgrade_tab(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(10)

        # Hero header card
        hero = QFrame()
        hero.setObjectName("HeroCard")
        hero_l = QVBoxLayout(hero)
        hero_l.setContentsMargins(14, 10, 14, 10)
        hero_l.setSpacing(3)
        title = QLabel("USART1 调试口高速升级（A5 5A · 256 字节/包）")
        title.setStyleSheet("font-size: 14px; font-weight: 700; color: #E6EDF3;")
        sub = QLabel(
            "专供本机 PA2/PA3 调试口使用，不影响 G474 主控口 USART2 既有 14 字节升级协议；"
            "自动握手进 Boot → 写入暂存区 → CRC32 校验安装 → 自动重启，中途断电不变砖。"
        )
        sub.setObjectName("MutedNote")
        sub.setWordWrap(True)
        hero_l.addWidget(title)
        hero_l.addWidget(sub)
        layout.addWidget(hero)

        # Config + Pipeline two-column row
        mid_row = QHBoxLayout()
        mid_row.setSpacing(10)

        # Left card: Serial port & .bin selection
        cfg_card = QFrame()
        cfg_card.setObjectName("Card")
        cfg_l = QFormLayout(cfg_card)
        cfg_l.setContentsMargins(14, 12, 14, 12)
        cfg_l.setSpacing(8)

        port_row = QHBoxLayout()
        port_row.setSpacing(6)
        self.upg_port = QComboBox()
        self.upg_port.setMinimumWidth(190)
        self.upg_refresh = QPushButton("刷新")
        self.upg_refresh.clicked.connect(self._refresh_upgrade_ports)
        self.upg_baud = QComboBox()
        self.upg_baud.setEditable(True)
        for b in ("921600", "460800", "115200"):
            self.upg_baud.addItem(b)
        self.upg_baud.setCurrentText(str(self.settings.value("upg_baud", "921600")))
        self.upg_baud.setFixedWidth(92)
        port_row.addWidget(self.upg_port, 1)
        port_row.addWidget(self.upg_refresh)
        port_row.addWidget(QLabel("波特"))
        port_row.addWidget(self.upg_baud)
        cfg_l.addRow("调试串口", port_row)

        bin_row = QHBoxLayout()
        bin_row.setSpacing(6)
        saved_bin = str(self.settings.value("upg_bin", str(default_app_bin())))
        self.upg_bin = QLineEdit(saved_bin)
        self.upg_bin.setPlaceholderText("选择 App 二进制文件，例如 O30i_GD32F503.bin")
        btn_bin = QPushButton("选择 .bin…")
        btn_bin.clicked.connect(self._choose_upgrade_bin)
        bin_row.addWidget(self.upg_bin, 1)
        bin_row.addWidget(btn_bin)
        cfg_l.addRow("固件文件", bin_row)

        self.upg_file_info = QLabel()
        self.upg_file_info.setObjectName("KpiSub")
        cfg_l.addRow("镜像校验", self.upg_file_info)

        target_row = QHBoxLayout()
        target_row.setSpacing(6)
        self.upg_mode = QComboBox()
        self.upg_mode.addItem("单颗直连（自动 0xFF）", "auto")
        self.upg_mode.addItem("单颗指定 ID", "single")
        self.upg_mode.addItem("多颗串行（共享总线）", "batch")
        self.upg_single_id = QSpinBox()
        self.upg_single_id.setRange(1, 254)
        self.upg_single_id.setValue(int(self.settings.value("upg_single_id", 3)))
        self.upg_single_id.setFixedWidth(68)
        self.upg_batch_ids = QLineEdit(str(self.settings.value("upg_batch_ids", "3, 7, 11, 15, 19")))
        self.upg_batch_ids.setPlaceholderText("逗号分隔 ID，如 3, 7, 11, 15, 19")
        target_row.addWidget(self.upg_mode)
        target_row.addWidget(self.upg_single_id)
        target_row.addWidget(self.upg_batch_ids, 1)
        cfg_l.addRow("升级目标", target_row)
        self.upg_mode.currentIndexChanged.connect(self._sync_upgrade_mode_ui)
        self._sync_upgrade_mode_ui()

        btn_row = QHBoxLayout()
        btn_row.setSpacing(8)
        self.upg_start = QPushButton("开始高速升级")
        self.upg_start.setObjectName("primaryBtn")
        self.upg_start.setMinimumHeight(32)
        self.upg_cancel = QPushButton("中止升级")
        self.upg_cancel.setEnabled(False)
        self.upg_cancel.setMinimumHeight(32)
        btn_row.addWidget(self.upg_start)
        btn_row.addWidget(self.upg_cancel)
        btn_row.addStretch(1)
        cfg_l.addRow("", btn_row)
        mid_row.addWidget(cfg_card, 3)

        # Right card: 5-step pipeline + progress telemetry
        prog_card = QFrame()
        prog_card.setObjectName("Card")
        prog_l = QVBoxLayout(prog_card)
        prog_l.setContentsMargins(14, 12, 14, 12)
        prog_l.setSpacing(10)

        step_title = QLabel("升级阶段流水")
        step_title.setObjectName("SectionTitle")
        prog_l.addWidget(step_title)

        pills_row = QHBoxLayout()
        pills_row.setSpacing(6)
        self._step_pills: dict[str, QLabel] = {}
        for key, label in (
            ("enter", "1. 进 Boot"),
            ("erase", "2. 擦暂存区"),
            ("write", "3. 256B 写块"),
            ("verify", "4. CRC32 安装"),
            ("reboot", "5. 自动重启"),
        ):
            pill = QLabel(label)
            pill.setObjectName("StepPill")
            pill.setProperty("state", "idle")
            pills_row.addWidget(pill)
            self._step_pills[key] = pill
        pills_row.addStretch(1)
        prog_l.addLayout(pills_row)

        self.upg_progress = QProgressBar()
        self.upg_progress.setObjectName("UpgradeBar")
        self.upg_progress.setRange(0, 100)
        self.upg_progress.setValue(0)
        self.upg_progress.setFormat("等待升级 · 0%")
        prog_l.addWidget(self.upg_progress)

        self.upg_status = QLabel("就绪：点击“开始高速升级”后将自动断开常规串口并切入 Boot。")
        self.upg_status.setObjectName("VerdictBanner")
        self.upg_status.setWordWrap(True)
        prog_l.addWidget(self.upg_status)
        mid_row.addWidget(prog_card, 2)

        layout.addLayout(mid_row)

        # Bottom monospace log card
        log_lbl = QLabel("升级日志")
        log_lbl.setObjectName("SectionTitle")
        layout.addWidget(log_lbl)
        self.upg_log = QPlainTextEdit()
        self.upg_log.setReadOnly(True)
        self.upg_log.setMaximumBlockCount(1000)
        layout.addWidget(self.upg_log, 1)

        self.upg_bin.textChanged.connect(self._update_bin_info)
        self.upg_start.clicked.connect(self._start_serial_upgrade)
        self.upg_cancel.clicked.connect(self._cancel_serial_upgrade)
        self._refresh_upgrade_ports()
        self._update_bin_info()
        return page

    def focus_serial_upgrade(self, port_name: str = "", baud: str = "921600") -> None:
        """从顶部工具栏快捷跳转至 USART1 升级页并同步端口/波特率。"""
        self.sub_tabs.setCurrentIndex(0)
        self._refresh_upgrade_ports()
        if port_name:
            idx = self.upg_port.findData(port_name)
            if idx >= 0:
                self.upg_port.setCurrentIndex(idx)
            else:
                idx = self.upg_port.findText(port_name)
                if idx >= 0:
                    self.upg_port.setCurrentIndex(idx)
        if baud:
            self.upg_baud.setCurrentText(baud)

    def _refresh_upgrade_ports(self) -> None:
        current = self.upg_port.currentData() or self.upg_port.currentText()
        self.upg_port.clear()
        ports = list_serial_ports()
        for dev, desc in ports:
            self.upg_port.addItem(f"{dev} ({desc})", dev)
        if not ports:
            self.upg_port.addItem("未检测到串口", "")
        elif current:
            idx = self.upg_port.findData(current)
            if idx >= 0:
                self.upg_port.setCurrentIndex(idx)

    def _choose_upgrade_bin(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self,
            "选择 App 固件 (.bin)",
            self.upg_bin.text(),
            "二进制固件 (*.bin);;所有文件 (*)",
        )
        if path:
            self.upg_bin.setText(path)

    def _update_bin_info(self) -> None:
        path = Path(self.upg_bin.text().strip())
        if not path.is_file():
            self.upg_file_info.setText("未找到文件（请先编译或手动选择 O30i_GD32F503.bin）")
            return
        data = path.read_bytes()
        crc = boot_crc32(data)
        chunks = (len(data) + 255) // 256
        self.upg_file_info.setText(
            f"{len(data):,} B（{len(data) / 1024.0:.1f} KB · {chunks} 包） | CRC32: 0x{crc:08X}"
        )

    def _set_step_state(self, key: str, state: str) -> None:
        pill = self._step_pills.get(key)
        if pill is None:
            return
        pill.setProperty("state", state)
        pill.style().unpolish(pill)
        pill.style().polish(pill)

    def _set_verdict(self, text: str, state: str = "") -> None:
        self.upg_status.setText(text)
        self.upg_status.setProperty("state", state)
        self.upg_status.style().unpolish(self.upg_status)
        self.upg_status.style().polish(self.upg_status)

    def _sync_upgrade_mode_ui(self) -> None:
        mode = self.upg_mode.currentData()
        self.upg_single_id.setVisible(mode == "single")
        self.upg_batch_ids.setVisible(mode == "batch")

    def _resolve_upgrade_targets(self) -> list[int]:
        mode = self.upg_mode.currentData()
        if mode == "auto":
            return [0xFF]
        if mode == "single":
            return [self.upg_single_id.value()]
        raw = self.upg_batch_ids.text().replace("，", ",")
        ids: list[int] = []
        for token in raw.split(","):
            token = token.strip()
            if not token:
                continue
            val = int(token)
            if not (1 <= val <= 254):
                raise ValueError(f"无效电机 ID：{val}（范围 1~254）")
            if val not in ids:
                ids.append(val)
        if not ids:
            raise ValueError("多颗串行模式请至少填写一个电机 ID，例如：3, 7, 11, 15, 19")
        return ids

    def sync_bus_context(self, port_name: str, baud: str, online_ids: list[int]) -> None:
        """同步顶部栏当前串口、波特率和已扫描在线 ID，减少跨页重复配置。"""
        if self.busy:
            return
        if port_name:
            self._refresh_upgrade_ports()
            idx = self.upg_port.findData(port_name)
            if idx >= 0:
                self.upg_port.setCurrentIndex(idx)
        if baud:
            self.upg_baud.setCurrentText(baud)
        if len(online_ids) > 1:
            self.upg_batch_ids.setText(", ".join(str(i) for i in online_ids))
            idx = self.upg_mode.findData("batch")
            if idx >= 0:
                self.upg_mode.setCurrentIndex(idx)
        elif len(online_ids) == 1:
            self.upg_single_id.setValue(online_ids[0])
            idx = self.upg_mode.findData("single")
            if idx >= 0:
                self.upg_mode.setCurrentIndex(idx)

    def _start_serial_upgrade(self) -> None:
        if self.busy:
            return
        port_name = str(self.upg_port.currentData() or "").strip()
        if not port_name:
            QMessageBox.information(self, "请选择串口", "未检测到可用调试串口，请先连接 USB-TTL 并点击刷新。")
            return
        firmware_path = Path(self.upg_bin.text().strip())
        if not firmware_path.is_file():
            QMessageBox.warning(self, "固件不存在", f"找不到固件文件：\n{firmware_path}")
            return
        try:
            baudrate = int(self.upg_baud.currentText().strip())
            target_ids = self._resolve_upgrade_targets()
        except ValueError as exc:
            QMessageBox.warning(self, "参数无效", str(exc))
            return

        self.settings.setValue("upg_bin", str(firmware_path))
        self.settings.setValue("upg_baud", str(baudrate))
        self.settings.setValue("upg_single_id", self.upg_single_id.value())
        self.settings.setValue("upg_batch_ids", self.upg_batch_ids.text().strip())

        # 若主界面正在占用串口，升级期间自动释放，升级完成后自动重连
        was_serial = self.controller.transport_mode == "serial"
        self._upg_resume_info = (port_name, baudrate, was_serial)
        self.controller.disconnect()
        for key in self._step_pills:
            self._set_step_state(key, "idle")
        self.upg_progress.setValue(0)
        self.upg_progress.setFormat("正在握手进入 Boot…")
        target_desc = "自动(0xFF)" if target_ids == [0xFF] else ", ".join(f"ID {i}" for i in target_ids)
        self._set_verdict(f"升级中：{port_name} @ {baudrate} · 目标 [{target_desc}]", "running")
        self.upg_log.appendPlainText(
            f"\n=== 开始 USART1 高速升级：{firmware_path.name} → {port_name} @ {baudrate} · 目标 [{target_desc}] ==="
        )

        self.serial_worker = SerialUpgradeWorker(port_name, baudrate, firmware_path, target_ids, self)
        self.serial_worker.message.connect(self.upg_log.appendPlainText)
        self.serial_worker.progress.connect(self._on_serial_progress)
        self.serial_worker.stage.connect(self._set_step_state)
        self.serial_worker.completed.connect(self._on_serial_completed)
        self.serial_worker.failed.connect(self._on_serial_failed)
        self.serial_worker.finished.connect(self._on_serial_finished)
        self._set_serial_ui_enabled(False)
        self.serial_worker.start()

    def _set_serial_ui_enabled(self, enabled: bool) -> None:
        for w in (
            self.upg_port,
            self.upg_refresh,
            self.upg_baud,
            self.upg_bin,
            self.upg_mode,
            self.upg_single_id,
            self.upg_batch_ids,
            self.upg_start,
        ):
            w.setEnabled(enabled)
        self.upg_cancel.setEnabled(not enabled)

    def _on_serial_progress(self, done: int, total: int, kbps: float) -> None:
        pct = int(done * 100 / max(total, 1))
        self.upg_progress.setValue(pct)
        self.upg_progress.setFormat(f"{pct}% · {done / 1024.0:.1f} / {total / 1024.0:.1f} KB · {kbps:.1f} KB/s")

    def _on_serial_completed(self, results: list[UpgradeResult]) -> None:
        total_time = sum(r.elapsed_s for r in results)
        ids = ", ".join(str(r.device_id) for r in results)
        self.upg_progress.setValue(100)
        self.upg_progress.setFormat(f"全部完成 · {len(results)} 颗 · 总耗时 {total_time:.2f} s")
        self._set_verdict(f"升级成功 · 共 {len(results)} 颗（ID {ids}）· 总耗时 {total_time:.2f} s", "pass")

    def _on_serial_failed(self, error: str) -> None:
        self.upg_log.appendPlainText(f"升级失败：{error}")
        self._set_verdict(f"升级失败：{error}", "fail")

    def _on_serial_finished(self) -> None:
        worker = self.serial_worker
        self.serial_worker = None
        if worker is not None:
            worker.deleteLater()
        self._set_serial_ui_enabled(True)
        resume = self._upg_resume_info
        self._upg_resume_info = None
        if resume is not None:
            self.serial_upgrade_finished.emit(*resume)

    def _cancel_serial_upgrade(self) -> None:
        if self.serial_worker is not None:
            self.serial_worker.upgrader.cancel()
            self.upg_cancel.setEnabled(False)
            self._set_verdict("正在中止升级…", "fail")

    # ------------------------------------------------------------------
    # Subtab 1: J-Link Production Programmer (preserved contract)
    # ------------------------------------------------------------------
    def _build_jlink_tab(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(10)

        hero = QFrame()
        hero.setObjectName("HeroCard")
        hero_l = QVBoxLayout(hero)
        hero_l.setContentsMargins(14, 10, 14, 10)
        intro = QLabel(
            "通用 ID99 固件 → 读取 UID → 写程序/分配身份 → 回读校验 → 记录结果。\n"
            "每次只连接一颗目标 MCU；先释放 Ozone 的 J-Link 连接。烧录后保持暂停，换片前断电。"
        )
        intro.setObjectName("MutedNote")
        intro.setWordWrap(True)
        hero_l.addWidget(intro)
        layout.addWidget(hero)

        card = QFrame()
        card.setObjectName("Card")
        form = QFormLayout(card)
        form.setContentsMargins(14, 12, 14, 12)
        form.setSpacing(7)

        self.exe = QLineEdit(str(self.settings.value("exe", detect_jlink())))
        self.firmware = QLineEdit(str(self.settings.value("firmware", str(default_firmware()))))
        default_records = (
            Path(QStandardPaths.writableLocation(QStandardPaths.StandardLocation.DocumentsLocation))
            / "ServoScope/烧录记录"
        )
        self.records = QLineEdit(str(self.settings.value("records", str(default_records))))
        self._path_row(form, "J-Link Commander", self.exe, False)
        self._path_row(form, "通用固件目录", self.firmware, True)
        self._path_row(form, "记录目录", self.records, True)
        self.probe = QLineEdit(str(self.settings.value("probe", "")))
        self.probe.setPlaceholderText("单探针可留空；多探针必须填写对应序列号")
        form.addRow("J-Link 序列号", self.probe)
        self.speed = QSpinBox()
        self.speed.setRange(100, 15000)
        self.speed.setValue(int(self.settings.value("speed", 4000)))
        self.speed.setSuffix(" kHz")
        form.addRow("SWD 速度", self.speed)
        self.action = QComboBox()
        for key, text in ACTIONS.items():
            self.action.addItem(text, key)
        form.addRow("烧录动作", self.action)
        self.board = QLineEdit()
        self.board.setPlaceholderText("输入或扫码，例如 RH-0001；一组五颗共用一个板号")
        form.addRow("板号/组号", self.board)
        self.hand = QComboBox()
        self.hand.addItems(["右手", "左手"])
        self.hand.setCurrentIndex(int(self.settings.value("hand", 0)))
        form.addRow("写入左右手", self.hand)
        self.slot = QSpinBox()
        self.slot.setRange(1, 5)
        self.slot.setValue(int(self.settings.value("slot", 1)))
        form.addRow("电机序号", self.slot)
        self.target = QLabel()
        self.target.setObjectName("KpiSub")
        form.addRow("身份预览", self.target)
        self.increment = QCheckBox("写入身份成功后，自动递增电机序号（第5颗后停止，等待新板号）")
        self.increment.setChecked(True)
        form.addRow(self.increment)
        self.rework = QCheckBox("返修：允许重复 UID 或替换已占用的板号/序号")
        form.addRow(self.rework)
        layout.addWidget(card)

        buttons = QHBoxLayout()
        buttons.setSpacing(8)
        self.start = QPushButton("开始烧录")
        self.start.setObjectName("primaryBtn")
        self.cancel = QPushButton("中止（本片需重烧）")
        self.cancel.setEnabled(False)
        self.export = QPushButton("导出生产记录 CSV")
        buttons.addWidget(self.start)
        buttons.addWidget(self.cancel)
        buttons.addWidget(self.export)
        buttons.addStretch()
        layout.addLayout(buttons)

        self.result = QLabel("等待操作；不会自动连接 J-Link")
        self.result.setObjectName("VerdictBanner")
        layout.addWidget(self.result)

        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(2000)
        layout.addWidget(self.log, 1)

        self.start.clicked.connect(self._start)
        self.cancel.clicked.connect(self._cancel)
        self.export.clicked.connect(self._export)
        self.hand.currentIndexChanged.connect(self._preview)
        self.slot.valueChanged.connect(self._preview)
        self.action.currentIndexChanged.connect(self._preview)
        self._preview()
        return page

    def _path_row(self, form, title, edit, directory):
        row = QHBoxLayout()
        row.setSpacing(6)
        row.addWidget(edit)
        button = QPushButton("选择…")

        def choose():
            path = (
                QFileDialog.getExistingDirectory(self, title, edit.text())
                if directory
                else QFileDialog.getOpenFileName(
                    self, title, edit.text(), "J-Link Commander (JLink.exe JLinkExe);;所有文件 (*)"
                )[0]
            )
            if path:
                edit.setText(path)

        button.clicked.connect(choose)
        row.addWidget(button)
        form.addRow(title, row)

    @property
    def busy(self):
        jlink_busy = self.worker is not None and self.worker.isRunning()
        serial_busy = self.serial_worker is not None and self.serial_worker.isRunning()
        return jlink_busy or serial_busy

    def _preview(self, *args):
        identity = decode_identity(identity_bytes(self.hand.currentIndex(), self.slot.value()))
        writing_identity = self.action.currentData() in ("full", "identity")
        self.target.setText(
            f"{self.hand.currentText()} · 电机{self.slot.value()} · ID {identity['id']} · 0x0807F000"
            if writing_identity
            else "保持芯片原身份，不使用上面的左右手/序号"
        )
        for widget in (self.hand, self.slot, self.increment, self.rework, self.board):
            widget.setEnabled(writing_identity)
        self.start.setText("读取（复位并暂停目标）" if self.action.currentData() == "read" else "开始烧录")

    def _start(self):
        if self.busy:
            return
        action = self.action.currentData()
        if action in ("full", "identity") and not self.board.text().strip():
            QMessageBox.information(self, "填写板号", "请先输入板号/组号，用于防止一组内重复分配序号。")
            return
        for key, value in (
            ("exe", self.exe.text()),
            ("firmware", self.firmware.text()),
            ("records", self.records.text()),
            ("probe", self.probe.text()),
            ("speed", self.speed.value()),
            ("hand", self.hand.currentIndex()),
            ("slot", self.slot.value()),
        ):
            self.settings.setValue(key, value)
        job = Job(
            self.exe.text().strip(),
            Path(self.firmware.text().strip()),
            Path(self.records.text().strip()),
            action,
            self.hand.currentIndex(),
            self.slot.value(),
            self.board.text().strip(),
            self.probe.text().strip(),
            self.speed.value(),
            self.rework.isChecked(),
        )
        self.controller.disconnect()
        self.result.setText("进行中；串口已断开，禁止更换目标或修改本次任务")
        self.log.appendPlainText(f"\n开始：{ACTIONS[action]}；板号 {job.board}；{self.target.text()}")
        self.worker = ProgrammingWorker(job, self)
        self.worker.message.connect(self.log.appendPlainText)
        self.worker.completed.connect(self._completed)
        self.worker.finished.connect(self._finished)
        self._enable(False)
        self.worker.start()

    def _enable(self, enabled):
        for widget in (
            self.exe,
            self.firmware,
            self.records,
            self.probe,
            self.speed,
            self.action,
            self.board,
            self.hand,
            self.slot,
            self.increment,
            self.rework,
            self.start,
            self.export,
        ):
            widget.setEnabled(enabled)
        self.cancel.setEnabled(not enabled)
        if enabled:
            self._preview()

    def _completed(self, report):
        self.log.appendPlainText(json.dumps(report, ensure_ascii=False, indent=2))
        success = report.get("result") == "成功"
        self.result.setText(f"{report.get('result')}：UID {report.get('uid', '--')}；{report.get('error', '详见记录目录')}")
        self.result.setStyleSheet("color: #5ee68c; font-size: 15px" if success else "color: #f2b35c; font-size: 15px")
        if success and report.get("action") in ("full", "identity"):
            self.identity_programmed.emit(report["identity"]["id"])
            if self.increment.isChecked():
                if self.slot.value() < 5:
                    self.slot.setValue(self.slot.value() + 1)
                else:
                    self.board.clear()
                    self.slot.setValue(1)
                    self.log.appendPlainText("本组五颗已完成。请更换板号后再开始，不会自动重复烧录电机1。")

    def _finished(self):
        worker = self.worker
        self.worker = None
        if worker:
            worker.deleteLater()
        self._enable(True)

    def _cancel(self):
        if self.worker:
            self.worker.programmer.cancel()
            self.cancel.setEnabled(False)
            self.result.setText("正在中止；本片必须重新确认或重烧")

    def _export(self):
        path, _ = QFileDialog.getSaveFileName(self, "导出生产记录", "烧录记录.csv", "CSV (*.csv)")
        if path:
            try:
                History(Path(self.records.text())).export(Path(path))
                self.log.appendPlainText("已导出：" + path)
            except Exception as exc:
                QMessageBox.warning(self, "导出失败", str(exc))
