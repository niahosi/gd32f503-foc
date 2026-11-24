from __future__ import annotations

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDialog,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from servoscope.core import (
    ChannelConfig,
    ServoController,
    analyze_step_response,
    compute_fft,
    export_telemetry_csv,
    load_telemetry_csv,
)
from servoscope.protocol import TriggerCaptureFrame, TriggerEdge


class FFTDialog(QDialog):
    def __init__(
        self,
        title: str,
        freqs_hz: np.ndarray,
        mag: np.ndarray,
        mag_db: np.ndarray,
        fs: float,
        peak_f: float,
        peak_mag: float,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle(f"FFT 频谱分析 - {title}")
        self.resize(760, 440)
        self._freqs = freqs_hz
        self._mag = mag
        self._mag_db = mag_db

        layout = QVBoxLayout(self)
        top = QHBoxLayout()
        info = QLabel(
            f"采样率 Fs ≈ {fs:.1f} Hz  |  主频峰值: {peak_f:.2f} Hz (幅值 {peak_mag:.4f})"
        )
        self.chk_db = QCheckBox("对数幅值 (dB)")
        self.chk_db.toggled.connect(self._update_curve)
        top.addWidget(info, 1)
        top.addWidget(self.chk_db)
        layout.addLayout(top)

        self.plot = pg.PlotWidget()
        self.plot.showGrid(x=True, y=True, alpha=0.25)
        self.plot.setLabel("bottom", "Frequency", units="Hz")
        self.curve = self.plot.plot(pen=pg.mkPen("#38BDF8", width=1.8))
        layout.addWidget(self.plot, 1)
        self._update_curve()

    def _update_curve(self) -> None:
        if self.chk_db.isChecked():
            self.plot.setLabel("left", "Magnitude", units="dB")
            self.curve.setData(self._freqs, self._mag_db)
        else:
            self.plot.setLabel("left", "Amplitude")
            self.curve.setData(self._freqs, self._mag)


class TriggerCaptureDialog(QDialog):
    def __init__(
        self,
        capture: TriggerCaptureFrame,
        channel_name: str,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle(f"单次触发高速录波 - {channel_name}")
        self.resize(780, 440)
        layout = QVBoxLayout(self)

        n = len(capture.samples)
        t_ms = np.arange(n, dtype=np.float64) * (1000.0 / max(1.0, capture.sample_rate_hz))
        y = np.asarray(capture.samples, dtype=np.float64)

        lbl = QLabel(
            f"通道: {channel_name}  |  采样率: {capture.sample_rate_hz:.0f} Hz  |  点数: {n}"
        )
        layout.addWidget(lbl)

        plot = pg.PlotWidget()
        plot.showGrid(x=True, y=True, alpha=0.25)
        plot.setLabel("bottom", "Time", units="ms")
        plot.setLabel("left", channel_name)
        plot.plot(t_ms, y, pen=pg.mkPen("#FBBF24", width=2.0))
        layout.addWidget(plot, 1)


class ScopeWidget(QWidget):
    """High-speed multi-channel PyQtGraph oscilloscope with cursors, FFT, step metrics, CSV & Trigger Scope."""

    def __init__(self, controller: ServoController, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.controller = controller
        self.channels: list[ChannelConfig] = list(controller.param_manager.channels)
        self._paused = False
        self._offline_mode = False
        self._offline_ts = np.empty(0, dtype=np.float64)
        self._offline_data = np.empty((len(self.channels), 0), dtype=np.float32)
        self._last_ts = np.empty(0, dtype=np.float64)
        self._last_data = np.empty((len(self.channels), 0), dtype=np.float32)
        self._latest_trigger: TriggerCaptureFrame | None = None

        pg.setConfigOptions(antialias=False, background="#0D1117", foreground="#C9D1D9")
        self._build_ui()

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(4, 4, 4, 4)
        root.setSpacing(6)

        # --- Toolbar Row 1: Scope Controls & Analysis ---
        bar1 = QHBoxLayout()
        bar1.setSpacing(6)

        self.btn_pause = QPushButton("暂停")
        self.btn_pause.setCheckable(True)
        self.btn_pause.toggled.connect(self._on_pause_toggled)

        btn_clear = QPushButton("清空波形")
        btn_clear.clicked.connect(self._clear_scope)

        self.combo_window = QComboBox()
        for sec in (0.5, 2.0, 5.0, 10.0, 30.0):
            self.combo_window.addItem(f"{sec:g} s", sec)
        self.combo_window.setCurrentIndex(2)  # 5s default

        self.chk_auto_y = QCheckBox("Y自动缩放")
        self.chk_auto_y.setChecked(True)
        self.chk_auto_y.toggled.connect(self._on_auto_y_toggled)

        self.chk_cursors = QCheckBox("双十字游标")
        self.chk_cursors.toggled.connect(self._on_cursors_toggled)

        btn_step = QPushButton("阶跃指标")
        btn_step.clicked.connect(self._run_step_analysis)

        btn_fft = QPushButton("FFT 频谱")
        btn_fft.clicked.connect(self._run_fft_analysis)

        btn_export = QPushButton("导出 CSV")
        btn_export.clicked.connect(self._export_csv)

        btn_load = QPushButton("载入 CSV")
        btn_load.clicked.connect(self._load_csv)

        bar1.addWidget(self.btn_pause)
        bar1.addWidget(btn_clear)
        bar1.addWidget(QLabel("时间窗:"))
        bar1.addWidget(self.combo_window)
        bar1.addWidget(self.chk_auto_y)
        bar1.addWidget(self.chk_cursors)
        bar1.addStretch(1)
        bar1.addWidget(btn_step)
        bar1.addWidget(btn_fft)
        bar1.addWidget(btn_export)
        bar1.addWidget(btn_load)
        root.addLayout(bar1)

        # --- Toolbar Row 2: Single-Shot High-Speed Trigger Scope ---
        bar2 = QHBoxLayout()
        bar2.setSpacing(6)
        bar2.addWidget(QLabel("触发录波:"))

        self.combo_trig_ch = QComboBox()
        for ch in self.channels:
            self.combo_trig_ch.addItem(f"CH{ch.index} {ch.name}", ch.index)
        self.combo_trig_ch.setCurrentIndex(1)  # Iq_fb

        self.combo_trig_edge = QComboBox()
        self.combo_trig_edge.addItem("上升沿 (Rising)", TriggerEdge.RISING)
        self.combo_trig_edge.addItem("下降沿 (Falling)", TriggerEdge.FALLING)

        self.spin_trig_thresh = QDoubleSpinBox()
        self.spin_trig_thresh.setRange(-1000.0, 1000.0)
        self.spin_trig_thresh.setDecimals(3)
        self.spin_trig_thresh.setValue(0.5)

        self.spin_trig_pts = QSpinBox()
        self.spin_trig_pts.setRange(64, 2048)
        self.spin_trig_pts.setSingleStep(128)
        self.spin_trig_pts.setValue(512)

        btn_arm = QPushButton("单次触发布防 (Arm)")
        btn_arm.clicked.connect(self._arm_trigger)
        btn_arm.setEnabled(False)
        btn_arm.setToolTip("当前固件没有串口高速录波命令，使用状态轮询或 Ozone。")

        self.btn_view_trig = QPushButton("查看最近录波")
        self.btn_view_trig.setEnabled(False)
        self.btn_view_trig.clicked.connect(self._show_latest_trigger)

        bar2.addWidget(self.combo_trig_ch)
        bar2.addWidget(self.combo_trig_edge)
        bar2.addWidget(QLabel("阈值:"))
        bar2.addWidget(self.spin_trig_thresh)
        bar2.addWidget(QLabel("点数:"))
        bar2.addWidget(self.spin_trig_pts)
        bar2.addWidget(btn_arm)
        bar2.addWidget(self.btn_view_trig)
        bar2.addStretch(1)
        root.addLayout(bar2)

        # --- Cursor Measurement Readout Bar ---
        self.lbl_cursor = QLabel("游标未启用")
        self.lbl_cursor.setObjectName("badge")
        self.lbl_cursor.setVisible(False)
        root.addWidget(self.lbl_cursor)

        # --- Plot + Channel Legend Area ---
        body = QHBoxLayout()
        body.setSpacing(6)

        self.plot = pg.PlotWidget()
        self.plot.showGrid(x=True, y=True, alpha=0.25)
        self.plot.setLabel("bottom", "Time", units="s")
        self.plot.setLabel("left", "Value")
        self.plot.enableAutoRange(axis="y", enable=True)

        self.curves: list[pg.PlotDataItem] = []
        self._ch_checks: list[QCheckBox] = []
        self._ch_val_labels: list[QLabel] = []

        # Right mini legend panel
        legend_frame = QFrame()
        legend_frame.setFixedWidth(180)
        legend_frame.setStyleSheet(
            "QFrame { background-color: #161B22; border: 1px solid #30363D; border-radius: 5px; }"
        )
        v_leg = QVBoxLayout(legend_frame)
        v_leg.setContentsMargins(8, 8, 8, 8)
        v_leg.setSpacing(6)
        lbl_hdr = QLabel("波形通道 (Channels)")
        lbl_hdr.setStyleSheet("font-weight: 700; color: #8B949E; border: none;")
        v_leg.addWidget(lbl_hdr)

        for ch in self.channels:
            curve = self.plot.plot(
                pen=pg.mkPen(color=ch.color, width=1.6),
                name=ch.name,
                clipToView=True,
                autoDownsample=True,
            )
            curve.setVisible(ch.visible)
            self.curves.append(curve)

            row = QHBoxLayout()
            chk = QCheckBox(ch.name)
            chk.setChecked(ch.visible)
            chk.setStyleSheet(f"color: {ch.color}; font-weight: 600; border: none;")
            chk.toggled.connect(lambda checked, idx=ch.index: self._toggle_channel(idx, checked))
            unavailable = "未提供" in ch.name
            chk.setEnabled(not unavailable)
            val_lbl = QLabel("--")
            val_lbl.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            val_lbl.setStyleSheet(
                "font-family: Consolas, monospace; font-size: 11px; color: #C9D1D9; border: none;"
            )
            row.addWidget(chk)
            row.addWidget(val_lbl, 1)
            v_leg.addLayout(row)
            self._ch_checks.append(chk)
            self._ch_val_labels.append(val_lbl)

        v_leg.addStretch(1)

        # Dual crosshair cursors
        c_pen_v = pg.mkPen("#F59E0B", width=1.2, style=Qt.PenStyle.DashLine)
        c_pen_h = pg.mkPen("#38BDF8", width=1.2, style=Qt.PenStyle.DashLine)
        self.v_cur1 = pg.InfiniteLine(angle=90, movable=True, pen=c_pen_v)
        self.v_cur2 = pg.InfiniteLine(angle=90, movable=True, pen=c_pen_v)
        self.h_cur1 = pg.InfiniteLine(angle=0, movable=True, pen=c_pen_h)
        self.h_cur2 = pg.InfiniteLine(angle=0, movable=True, pen=c_pen_h)
        for line in (self.v_cur1, self.v_cur2, self.h_cur1, self.h_cur2):
            line.setVisible(False)
            line.sigPositionChanged.connect(self._update_cursor_readout)
            self.plot.addItem(line, ignoreBounds=True)

        body.addWidget(self.plot, 1)
        body.addWidget(legend_frame)
        root.addLayout(body, 1)

    def refresh_plot(self) -> None:
        if self._paused or self._offline_mode:
            return
        win_s = float(self.combo_window.currentData())
        ts, data = self.controller.ring_buffer.get_window(win_s)
        if ts.size == 0:
            return
        self._last_ts = ts
        self._last_data = data
        self._render_arrays(ts, data)

    def _render_arrays(self, ts: np.ndarray, data: np.ndarray) -> None:
        for i, curve in enumerate(self.curves):
            if i < data.shape[0]:
                if curve.isVisible():
                    curve.setData(ts, data[i])
                if ts.size > 0:
                    self._ch_val_labels[i].setText(f"{float(data[i, -1]):.3f}")

    def _toggle_channel(self, index: int, visible: bool) -> None:
        if 0 <= index < len(self.curves):
            self.curves[index].setVisible(visible)
            if visible and self._last_ts.size > 0 and index < self._last_data.shape[0]:
                self.curves[index].setData(self._last_ts, self._last_data[index])

    def _on_pause_toggled(self, checked: bool) -> None:
        self._paused = checked
        if not checked and self._offline_mode:
            self._offline_mode = False
        self.btn_pause.setText("继续实时" if checked else "暂停")

    def _on_auto_y_toggled(self, checked: bool) -> None:
        self.plot.enableAutoRange(axis="y", enable=checked)

    def _clear_scope(self) -> None:
        self._offline_mode = False
        self.controller.ring_buffer.clear()
        self._last_ts = np.empty(0, dtype=np.float64)
        self._last_data = np.empty((len(self.channels), 0), dtype=np.float32)
        for curve in self.curves:
            curve.setData([], [])
        for lbl in self._ch_val_labels:
            lbl.setText("0.00")

    def _on_cursors_toggled(self, enabled: bool) -> None:
        self.lbl_cursor.setVisible(enabled)
        if enabled:
            (x0, x1), (y0, y1) = self.plot.viewRange()
            self.v_cur1.setPos(x0 + 0.25 * (x1 - x0))
            self.v_cur2.setPos(x0 + 0.75 * (x1 - x0))
            self.h_cur1.setPos(y0 + 0.25 * (y1 - y0))
            self.h_cur2.setPos(y0 + 0.75 * (y1 - y0))
        for line in (self.v_cur1, self.v_cur2, self.h_cur1, self.h_cur2):
            line.setVisible(enabled)
        if enabled:
            self._update_cursor_readout()

    def _update_cursor_readout(self) -> None:
        t1 = float(self.v_cur1.value())
        t2 = float(self.v_cur2.value())
        y1 = float(self.h_cur1.value())
        y2 = float(self.h_cur2.value())
        dt = abs(t2 - t1)
        dy = y2 - y1
        freq_txt = f"{1.0 / dt:.2f} Hz" if dt > 1e-9 else "∞ Hz"
        self.lbl_cursor.setText(
            f"X1={t1:.4f}s  X2={t2:.4f}s  Δt={dt * 1000.0:.2f}ms ({freq_txt})   |   "
            f"Y1={y1:.4f}  Y2={y2:.4f}  Δy={dy:+.4f}"
        )

    def _active_dataset(self) -> tuple[np.ndarray, np.ndarray]:
        if self._offline_mode:
            return self._offline_ts, self._offline_data
        return self._last_ts, self._last_data

    def _pick_channel_dialog(
        self, title: str, include_ref: bool = False
    ) -> tuple[int, int | None] | None:
        dlg = QDialog(self)
        dlg.setWindowTitle(title)
        lay = QVBoxLayout(dlg)

        lay.addWidget(QLabel("选择反馈通道 (Signal):"))
        cmb_sig = QComboBox()
        for ch in self.channels:
            cmb_sig.addItem(f"CH{ch.index} - {ch.name}", ch.index)
        cmb_sig.setCurrentIndex(4)  # Vel_fb default
        lay.addWidget(cmb_sig)

        cmb_ref: QComboBox | None = None
        if include_ref:
            lay.addWidget(QLabel("参考目标通道 (Optional Reference):"))
            cmb_ref = QComboBox()
            cmb_ref.addItem("自动检测 (无参考通道)", -1)
            for ch in self.channels:
                cmb_ref.addItem(f"CH{ch.index} - {ch.name}", ch.index)
            cmb_ref.setCurrentIndex(4)  # Vel_ref (index 3 + 1 offset)
            lay.addWidget(cmb_ref)

        row = QHBoxLayout()
        btn_ok = QPushButton("分析")
        btn_ok.setObjectName("primaryBtn")
        btn_ok.clicked.connect(dlg.accept)
        btn_cancel = QPushButton("取消")
        btn_cancel.clicked.connect(dlg.reject)
        row.addWidget(btn_ok)
        row.addWidget(btn_cancel)
        lay.addLayout(row)

        if dlg.exec() != QDialog.DialogCode.Accepted:
            return None
        sig_idx = int(cmb_sig.currentData())
        ref_idx = None
        if cmb_ref is not None:
            r = int(cmb_ref.currentData())
            ref_idx = r if r >= 0 else None
        return sig_idx, ref_idx

    def _run_step_analysis(self) -> None:
        ts, data = self._active_dataset()
        if ts.size < 20:
            QMessageBox.warning(self, "阶跃分析", "当前窗口数据点数不足，请先运行并采集一段阶跃响应。")
            return
        choice = self._pick_channel_dialog("阶跃响应指标分析", include_ref=True)
        if choice is None:
            return
        sig_idx, ref_idx = choice
        try:
            ref_arr = data[ref_idx] if ref_idx is not None else None
            m = analyze_step_response(ts, data[sig_idx], reference=ref_arr)
            rise_txt = f"{m.rise_time_s * 1000.0:.2f} ms" if m.rise_time_s is not None else "N/A"
            settle_txt = (
                f"{m.settling_time_s * 1000.0:.2f} ms" if m.settling_time_s is not None else "未稳定"
            )
            sse_txt = f"{m.steady_state_error:.4f}" if m.steady_state_error is not None else "N/A"
            msg = (
                f"通道: {self.channels[sig_idx].name}\n"
                f"阶跃时刻: {m.t_step_s:.4f} s\n"
                f"初值 -> 稳态值: {m.initial_value:.4f} -> {m.final_value:.4f} (Δ={m.step_amplitude:+.4f})\n"
                f"峰值: {m.peak_value:.4f}\n"
                f"超调量 (Overshoot): {m.overshoot_pct:.2f} %\n"
                f"上升时间 (10%~90%): {rise_txt}\n"
                f"调节时间 (±2%): {settle_txt}\n"
                f"稳态误差: {sse_txt}"
            )
            QMessageBox.information(self, "阶跃响应分析结果", msg)
        except Exception as exc:
            QMessageBox.warning(self, "分析失败", str(exc))

    def _run_fft_analysis(self) -> None:
        ts, data = self._active_dataset()
        if ts.size < 32:
            QMessageBox.warning(self, "FFT 频谱分析", "当前窗口数据点数不足。")
            return
        choice = self._pick_channel_dialog("FFT 频谱分析", include_ref=False)
        if choice is None:
            return
        sig_idx, _ = choice
        try:
            res = compute_fft(ts, data[sig_idx])
            dlg = FFTDialog(
                title=self.channels[sig_idx].name,
                freqs_hz=res.freqs_hz,
                mag=res.magnitude,
                mag_db=res.magnitude_db,
                fs=res.sample_rate_hz,
                peak_f=res.peak_freq_hz,
                peak_mag=res.peak_magnitude,
                parent=self,
            )
            dlg.exec()
        except Exception as exc:
            QMessageBox.warning(self, "FFT 计算失败", str(exc))

    def _export_csv(self) -> None:
        ts, data = self.controller.ring_buffer.get_all() if not self._offline_mode else self._active_dataset()
        if ts.size == 0:
            QMessageBox.warning(self, "导出 CSV", "当前没有可导出的波形数据。")
            return
        path, _ = QFileDialog.getSaveFileName(
            self, "导出波形 CSV", "servoscope_capture.csv", "CSV Files (*.csv)"
        )
        if not path:
            return
        names = [ch.name for ch in self.channels]
        n = export_telemetry_csv(path, ts, data, names)
        QMessageBox.information(self, "导出成功", f"已导出 {n} 行数据至:\n{path}")

    def _load_csv(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self, "载入离线 CSV", "", "CSV Files (*.csv)"
        )
        if not path:
            return
        try:
            ts, data, _names = load_telemetry_csv(path)
            self._offline_ts = ts
            self._offline_data = data
            self._last_ts = ts
            self._last_data = data
            self._offline_mode = True
            self.btn_pause.setChecked(True)
            self._render_arrays(ts, data)
            self.plot.autoRange()
        except Exception as exc:
            QMessageBox.warning(self, "载入 CSV 失败", str(exc))

    def _arm_trigger(self) -> None:
        ch_idx = int(self.combo_trig_ch.currentData())
        edge = self.combo_trig_edge.currentData()
        thresh = float(self.spin_trig_thresh.value())
        pts = int(self.spin_trig_pts.value())
        self.controller.arm_trigger_scope(ch_idx, edge, thresh, pts)

    def handle_trigger_captures(self, captures: list[TriggerCaptureFrame]) -> None:
        if not captures:
            return
        self._latest_trigger = captures[-1]
        self.btn_view_trig.setEnabled(True)
        self._show_latest_trigger()

    def _show_latest_trigger(self) -> None:
        if self._latest_trigger is None:
            return
        idx = self._latest_trigger.channel_index
        name = self.channels[idx].name if 0 <= idx < len(self.channels) else f"CH{idx}"
        dlg = TriggerCaptureDialog(self._latest_trigger, name, parent=self)
        dlg.exec()
