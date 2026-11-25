"""量产烧录界面：固定程序，逐片写身份，成功后才推进序号。"""
from __future__ import annotations

import json
from pathlib import Path

from PySide6.QtCore import QSettings, QStandardPaths, QThread, Signal
from PySide6.QtWidgets import (QCheckBox, QComboBox, QFileDialog, QFormLayout, QHBoxLayout, QLabel,
                               QLineEdit, QMessageBox, QPlainTextEdit, QPushButton, QSpinBox,
                               QVBoxLayout, QWidget)
from servoscope.core.jlink_programmer import ACTIONS, History, Job, Programmer, default_firmware, detect_jlink, decode_identity, identity_bytes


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


class ProgrammerPanel(QWidget):
    identity_programmed = Signal(int)

    def __init__(self, controller, parent=None):
        super().__init__(parent)
        self.controller = controller
        self.worker = None
        self.settings = QSettings("O30i", "ServoScope烧录")
        layout = QVBoxLayout(self)
        intro = QLabel("通用 ID99 固件 → 读取 UID → 写程序/分配身份 → 回读校验 → 记录结果。\n"
                       "每次只连接一颗目标 MCU；先释放 Ozone 的 J-Link 连接。烧录后保持暂停，换片前断电。")
        intro.setWordWrap(True)
        layout.addWidget(intro)
        form = QFormLayout()
        self.exe = QLineEdit(str(self.settings.value("exe", detect_jlink())))
        self.firmware = QLineEdit(str(self.settings.value("firmware", str(default_firmware()))))
        default_records = Path(QStandardPaths.writableLocation(QStandardPaths.StandardLocation.DocumentsLocation)) / "ServoScope/烧录记录"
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
        form.addRow("身份预览", self.target)
        self.increment = QCheckBox("写入身份成功后，自动递增电机序号（第5颗后停止，等待新板号）")
        self.increment.setChecked(True)
        form.addRow(self.increment)
        self.rework = QCheckBox("返修：允许重复 UID 或替换已占用的板号/序号")
        form.addRow(self.rework)
        layout.addLayout(form)
        buttons = QHBoxLayout()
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

    def _path_row(self, form, title, edit, directory):
        row = QHBoxLayout()
        row.addWidget(edit)
        button = QPushButton("选择…")
        def choose():
            path = QFileDialog.getExistingDirectory(self, title, edit.text()) if directory else QFileDialog.getOpenFileName(self, title, edit.text(), "J-Link Commander (JLink.exe JLinkExe);;所有文件 (*)")[0]
            if path:
                edit.setText(path)
        button.clicked.connect(choose)
        row.addWidget(button)
        form.addRow(title, row)

    @property
    def busy(self):
        return self.worker is not None and self.worker.isRunning()

    def _preview(self, *args):
        identity = decode_identity(identity_bytes(self.hand.currentIndex(), self.slot.value()))
        writing_identity = self.action.currentData() in ("full", "identity")
        self.target.setText(f"{self.hand.currentText()} · 电机{self.slot.value()} · ID {identity['id']} · 0x0807F000" if writing_identity else "保持芯片原身份，不使用上面的左右手/序号")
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
        for key, value in (("exe", self.exe.text()), ("firmware", self.firmware.text()), ("records", self.records.text()), ("probe", self.probe.text()), ("speed", self.speed.value()), ("hand", self.hand.currentIndex()), ("slot", self.slot.value())):
            self.settings.setValue(key, value)
        job = Job(self.exe.text().strip(), Path(self.firmware.text().strip()), Path(self.records.text().strip()), action, self.hand.currentIndex(), self.slot.value(), self.board.text().strip(), self.probe.text().strip(), self.speed.value(), self.rework.isChecked())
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
        for widget in (self.exe, self.firmware, self.records, self.probe, self.speed, self.action, self.board, self.hand, self.slot, self.increment, self.rework, self.start, self.export):
            widget.setEnabled(enabled)
        self.cancel.setEnabled(not enabled)
        if enabled:
            self._preview()

    def _completed(self, report):
        self.log.appendPlainText(json.dumps(report, ensure_ascii=False, indent=2))
        success = report.get("result") == "成功"
        self.result.setText(f"{report.get('result')}：UID {report.get('uid', '--')}；{report.get('error', '详见记录目录')}")
        self.result.setStyleSheet("color: #5ee68c; font-size: 17px" if success else "color: #f2b35c; font-size: 17px")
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
