from __future__ import annotations

from PySide6.QtGui import QFont
from PySide6.QtWidgets import (
    QCheckBox,
    QHBoxLayout,
    QLineEdit,
    QPlainTextEdit,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from servoscope.core import ServoController


class TerminalPanel(QWidget):
    """Timestamped event log viewer + raw Hex/ASCII manual command sender."""

    def __init__(self, controller: ServoController, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.controller = controller
        self._build_ui()

    def _build_ui(self) -> None:
        layout = QVBoxLayout(self)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(6)

        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(1000)
        self.log_view.setFont(QFont("Consolas", 10))
        layout.addWidget(self.log_view, 1)

        row_tx = QHBoxLayout()
        self.edit_tx = QLineEdit()
        self.edit_tx.setPlaceholderText("输入调试指令 (Hex 例如 ID3 点名: 55 AA 01 03 30 34)")
        self.edit_tx.returnPressed.connect(self._send_manual)

        self.chk_hex = QCheckBox("Hex")
        self.chk_hex.setChecked(True)

        btn_send = QPushButton("发送")
        btn_send.clicked.connect(self._send_manual)

        btn_clear = QPushButton("清空")
        btn_clear.clicked.connect(self.log_view.clear)

        row_tx.addWidget(self.edit_tx, 1)
        row_tx.addWidget(self.chk_hex)
        row_tx.addWidget(btn_send)
        row_tx.addWidget(btn_clear)
        layout.addLayout(row_tx)

    def append_logs(self, entries: list[tuple[str, str]]) -> None:
        for ts, msg in entries:
            self.log_view.appendPlainText(f"[{ts}] {msg}")

    def _send_manual(self) -> None:
        raw_text = self.edit_tx.text().strip()
        if not raw_text:
            return
        try:
            if self.chk_hex.isChecked():
                cleaned = raw_text.replace(",", " ").replace("0x", "").replace("0X", "")
                payload = bytes.fromhex(cleaned)
                self.controller.send_raw(payload)
                self.log_view.appendPlainText(f"[TX HEX] {payload.hex(' ').upper()}")
            else:
                payload = (raw_text + "\n").encode("utf-8")
                self.controller.send_raw(payload)
                self.log_view.appendPlainText(f"[TX TXT] {raw_text}")
            self.edit_tx.clear()
        except ValueError as exc:
            self.log_view.appendPlainText(f"[ERR] Invalid Hex input: {exc}")
