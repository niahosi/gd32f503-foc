from __future__ import annotations

import math
from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QBrush, QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QProgressBar,
    QVBoxLayout,
    QWidget,
)


class KpiCard(QFrame):
    """Compact tabular-monospace KPI instrument card with micro load bar."""

    def __init__(
        self,
        title: str,
        unit: str = "",
        max_abs: float = 100.0,
        accent_color: str = "#38BDF8",
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self.setObjectName("KpiCard")
        self._max_abs = max(max_abs, 1e-6)
        self._accent = accent_color
        self.setFixedHeight(54)
        self.setMinimumWidth(112)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(9, 5, 9, 5)
        layout.setSpacing(2)

        top = QHBoxLayout()
        top.setContentsMargins(0, 0, 0, 0)
        top.setSpacing(4)
        self.lbl_title = QLabel(title)
        self.lbl_title.setObjectName("KpiTitle")
        self.lbl_unit = QLabel(unit)
        self.lbl_unit.setObjectName("KpiSub")
        top.addWidget(self.lbl_title)
        top.addStretch(1)
        top.addWidget(self.lbl_unit)

        self.lbl_value = QLabel("--")
        self.lbl_value.setObjectName("MonoValue")
        self.lbl_value.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)

        self.bar = QProgressBar()
        self.bar.setObjectName("KpiBar")
        self.bar.setRange(0, 1000)
        self.bar.setValue(0)
        self.bar.setTextVisible(False)
        self.bar.setStyleSheet(
            f"QProgressBar#KpiBar::chunk {{ background-color: {accent_color}; border-radius: 2px; }}"
        )

        layout.addLayout(top)
        layout.addWidget(self.lbl_value)
        layout.addWidget(self.bar)

    def set_level(self, level: str) -> None:
        if self.property("level") != level:
            self.setProperty("level", level)
            self.style().unpolish(self)
            self.style().polish(self)

    def set_numeric(
        self,
        value: float,
        fmt: str = "{:+.2f}",
        *,
        max_abs: float | None = None,
        warn_abs: float | None = None,
        fault_abs: float | None = None,
        subtitle: str | None = None,
    ) -> None:
        if subtitle is not None:
            self.lbl_unit.setText(subtitle)
        if not math.isfinite(value):
            self.lbl_value.setText("--")
            self.bar.setValue(0)
            self.set_level("")
            return

        self.lbl_value.setText(fmt.format(value))
        denom = max(max_abs if max_abs is not None else self._max_abs, 1e-6)
        self.bar.setValue(int(min(abs(value) / denom, 1.0) * 1000))

        level = ""
        if fault_abs is not None and abs(value) >= fault_abs:
            level = "fault"
        elif warn_abs is not None and abs(value) >= warn_abs:
            level = "warn"
        self.set_level(level)

    def set_text_state(self, text: str, subtitle: str = "", level: str = "", ratio: float = 0.0) -> None:
        self.lbl_value.setText(text)
        if subtitle:
            self.lbl_unit.setText(subtitle)
        self.bar.setValue(int(max(0.0, min(1.0, ratio)) * 1000))
        self.set_level(level)


class FocVectorDialWidget(QFrame):
    """Self-painted FOC mini instrument: Id/Iq vector circle + mechanical/electrical angle dial."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("Card")
        self.setMinimumHeight(138)
        self.setMaximumHeight(156)

        self._id_fb = float("nan")
        self._iq_fb = float("nan")
        self._angle_rad = float("nan")
        self._i_limit = 5.0
        self._pole_pairs = 7
        self._signed_iq = True

    def set_foc_state(
        self,
        id_fb: float,
        iq_fb: float,
        angle_rad: float,
        *,
        i_limit: float = 5.0,
        pole_pairs: int = 7,
        signed_iq: bool = True,
    ) -> None:
        self._id_fb = id_fb
        self._iq_fb = iq_fb
        self._angle_rad = angle_rad
        self._i_limit = max(i_limit, 0.1)
        self._pole_pairs = max(int(pole_pairs), 1)
        self._signed_iq = signed_iq
        self.update()

    def paintEvent(self, event) -> None:  # noqa: N802
        super().paintEvent(event)
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)

        w = float(self.width())
        h = float(self.height())
        half = w * 0.5
        radius = min(half * 0.66, (h - 36.0) * 0.46)
        radius = max(24.0, radius)
        cy = h * 0.52

        self._draw_dq_dial(p, QPointF(half * 0.5, cy), radius)
        self._draw_angle_dial(p, QPointF(half * 1.5, cy), radius)
        p.end()

    def _draw_dq_dial(self, p: QPainter, c: QPointF, r: float) -> None:
        label_font = QFont("Consolas", 8)
        p.setFont(label_font)
        p.setPen(QColor("#8B98AB"))
        title = "Id / Iq 矢量" if self._signed_iq else "|Iq| 电流幅值"
        p.drawText(QRectF(c.x() - r - 18, 4, (r + 18) * 2, 16), Qt.AlignmentFlag.AlignCenter, title)

        # Outer limit circle
        p.setPen(QPen(QColor("#2B3548"), 1.3))
        p.setBrush(QBrush(QColor("#0B0F17")))
        p.drawEllipse(c, r, r)

        # Inner 50% ring & crosshairs
        p.setPen(QPen(QColor("#1E2636"), 1.0, Qt.PenStyle.DashLine))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawEllipse(c, r * 0.5, r * 0.5)
        p.drawLine(QPointF(c.x() - r, c.y()), QPointF(c.x() + r, c.y()))
        p.drawLine(QPointF(c.x(), c.y() - r), QPointF(c.x(), c.y() + r))

        iq_ok = math.isfinite(self._iq_fb)
        id_ok = math.isfinite(self._id_fb)
        if iq_ok:
            id_val = self._id_fb if id_ok else 0.0
            iq_val = self._iq_fb
            mag = math.hypot(id_val, iq_val)
            ratio = min(mag / self._i_limit, 1.0)
            nx = max(-1.0, min(1.0, id_val / self._i_limit))
            ny = max(-1.0, min(1.0, iq_val / self._i_limit))
            tip = QPointF(c.x() + nx * r, c.y() - ny * r)

            if ratio >= 0.9:
                color = QColor("#EF4444")
            elif ratio >= 0.72:
                color = QColor("#F59E0B")
            else:
                color = QColor("#38BDF8")

            p.setPen(QPen(color, 2.2))
            p.drawLine(c, tip)
            p.setBrush(QBrush(color))
            p.setPen(Qt.PenStyle.NoPen)
            p.drawEllipse(tip, 3.6, 3.6)
            footer = f"|I|={mag:4.2f}A"
        else:
            footer = "|I|= --"

        p.setPen(QColor("#CBD5E1"))
        p.drawText(
            QRectF(c.x() - r - 18, c.y() + r + 3, (r + 18) * 2, 16),
            Qt.AlignmentFlag.AlignCenter,
            footer,
        )

    def _draw_angle_dial(self, p: QPainter, c: QPointF, r: float) -> None:
        label_font = QFont("Consolas", 8)
        p.setFont(label_font)
        p.setPen(QColor("#8B98AB"))
        p.drawText(QRectF(c.x() - r - 18, 4, (r + 18) * 2, 16), Qt.AlignmentFlag.AlignCenter, "机械 / 电角度")

        p.setPen(QPen(QColor("#2B3548"), 1.3))
        p.setBrush(QBrush(QColor("#0B0F17")))
        p.drawEllipse(c, r, r)

        # 30-degree ticks
        p.setPen(QPen(QColor("#2A3548"), 1.0))
        for deg in range(0, 360, 30):
            rad = math.radians(deg)
            inner = 0.80 if deg % 90 == 0 else 0.88
            p1 = QPointF(c.x() + math.cos(rad) * r * inner, c.y() - math.sin(rad) * r * inner)
            p2 = QPointF(c.x() + math.cos(rad) * r, c.y() - math.sin(rad) * r)
            p.drawLine(p1, p2)

        if math.isfinite(self._angle_rad):
            mech = self._angle_rad % math.tau
            elec = (self._angle_rad * self._pole_pairs) % math.tau

            tip_m = QPointF(c.x() + math.cos(mech) * r * 0.82, c.y() - math.sin(mech) * r * 0.82)
            p.setPen(QPen(QColor("#38BDF8"), 2.2))
            p.drawLine(c, tip_m)

            tip_e = QPointF(c.x() + math.cos(elec) * r * 0.55, c.y() - math.sin(elec) * r * 0.55)
            p.setPen(QPen(QColor("#A78BFA"), 1.8))
            p.drawLine(c, tip_e)

            p.setBrush(QBrush(QColor("#E6EDF3")))
            p.setPen(Qt.PenStyle.NoPen)
            p.drawEllipse(c, 3.0, 3.0)
            footer = f"{math.degrees(mech):5.1f}°"
        else:
            footer = "--.-°"

        p.setPen(QColor("#CBD5E1"))
        p.drawText(
            QRectF(c.x() - r - 18, c.y() + r + 3, (r + 18) * 2, 16),
            Qt.AlignmentFlag.AlignCenter,
            footer,
        )
