from __future__ import annotations

import html
from PySide6.QtGui import QFont
from PySide6.QtWidgets import (
    QCheckBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from servoscope.core import ServoController


class TerminalPanel(QWidget):
    """Timestamped color-coded event log viewer + raw Hex/ASCII command console."""

    def __init__(self, controller: ServoController, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.controller = controller
        self._build_ui()

    def _build_ui(self) -> None:
        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(6)

        hdr = QHBoxLayout()
        lbl = QLabel("CONSOLE  通信日志与指令终端")
        lbl.setObjectName("SectionTitle")
        btn_clear = QPushButton("清空日志")
        btn_clear.setObjectName("GhostBtn")
        btn_clear.clicked.connect(lambda: self.log_view.clear())
        hdr.addWidget(lbl)
        hdr.addStretch(1)
        hdr.addWidget(btn_clear)
        layout.addLayout(hdr)

        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(1500)
        self.log_view.setFont(QFont("Consolas", 10))
        layout.addWidget(self.log_view, 1)

        row_tx = QHBoxLayout()
        row_tx.setSpacing(5)
        self.edit_tx = QLineEdit()
        self.edit_tx.setPlaceholderText("输入 Hex 指令 (如 ID3 点名: 55 AA 01 03 30 34)")
        self.edit_tx.returnPressed.connect(self._send_manual)

        self.chk_hex = QCheckBox("Hex")
        self.chk_hex.setChecked(True)

        btn_send = QPushButton("发送")
        btn_send.setObjectName("primaryBtn")
        btn_send.clicked.connect(self._send_manual)

        row_tx.addWidget(self.edit_tx, 1)
        row_tx.addWidget(self.chk_hex)
        row_tx.addWidget(btn_send)
        layout.addLayout(row_tx)

    def _append_colored(self, text: str, color: str) -> None:
        escaped = html.escape(text)
        self.log_view.appendHtml(f'<span style="color:{color};">{escaped}</span>')

    def append_logs(self, entries: list[tuple[str, str]]) -> None:
        for ts, msg in entries:
            line = f"[{ts}] {msg}"
            if "[ERROR]" in msg or "[ERR]" in msg:
                color = "#F87171"
            elif "[WARN]" in msg:
                color = "#FBBF24"
            elif "[TX" in msg:
                color = "#38BDF8"
            else:
                color = "#CBD5E1"
            self._append_colored(line, color)

    def _send_manual(self) -> None:
        raw_text = self.edit_tx.text().strip()
        if not raw_text:
            return
        try:
            if self.chk_hex.isChecked():
                cleaned = raw_text.replace(",", " ").replace("0x", "").replace("0X", "")
                payload = bytes.fromhex(cleaned)
                self.controller.send_raw(payload)
                self._append_colored(f"[TX HEX] {payload.hex(' ').upper()}", "#38BDF8")
            else:
                payload = (raw_text + "\n").encode("utf-8")
                self.controller.send_raw(payload)
                self._append_colored(f"[TX TXT] {raw_text}", "#38BDF8")
            self.edit_tx.clear()
        except ValueError as exc:
            self._append_colored(f"[ERR] {exc}", "#F87171")
