from __future__ import annotations

import math
import os
import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QButtonGroup,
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
    QStackedWidget,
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


TRI_RAIL_DEFS: tuple[tuple[str, str, tuple[int, ...]], ...] = (
    ("位置环", "rad", (5, 6)),
    ("速度环", "rad/s", (3, 4)),
    ("电流环", "A", (0, 1, 2)),
)


def _style_plot_item(
    plot_item: pg.PlotItem,
    title: str | None = None,
    left_label: str = "",
    show_bottom: bool = True,
) -> None:
    if title:
        plot_item.setTitle(
            f"<span style='color:#94A3B8;font-size:9pt;font-weight:700'>{title}</span>"
        )
    if left_label:
        plot_item.setLabel("left", left_label, color="#8B98AB")
    if show_bottom:
        plot_item.setLabel("bottom", "时间", units="s", color="#8B98AB")
    else:
        plot_item.showAxis("bottom", False)
    plot_item.showGrid(x=True, y=True, alpha=0.22)
    plot_item.setClipToView(True)
    plot_item.setDownsampling(auto=False)
    vb = plot_item.getViewBox()
    if vb is not None:
        vb.setBackgroundColor("#0B0F17")
        vb.setMouseEnabled(x=True, y=True)
    for axis_name in ("left", "bottom"):
        ax = plot_item.getAxis(axis_name)
        if ax is not None:
            ax.setPen(pg.mkPen("#2C3950"))
            ax.setTextPen(pg.mkPen("#94A3B8"))
            ax.setStyle(tickLength=-6)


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
        self.setWindowTitle(f"FFT 频谱分析 — {title}")
        self.resize(780, 460)
        self._freqs = freqs_hz
        self._mag = mag
        self._mag_db = mag_db

        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(8)

        header = QFrame()
        header.setObjectName("SubBar")
        top = QHBoxLayout(header)
        top.setContentsMargins(10, 6, 10, 6)
        info = QLabel(
            f"采样率 Fs ≈ {fs:.1f} Hz   |   主频峰值: {peak_f:.2f} Hz  (幅值 {peak_mag:.4f})"
        )
        info.setObjectName("badge")
        self.chk_db = QCheckBox("对数幅值 (dB)")
        self.chk_db.toggled.connect(self._update_curve)
        top.addWidget(info, 1)
        top.addWidget(self.chk_db)
        layout.addWidget(header)

        self.plot = pg.PlotWidget()
        _style_plot_item(self.plot.getPlotItem(), left_label="幅值", show_bottom=True)
        self.plot.setLabel("bottom", "频率", units="Hz", color="#8B98AB")
        self.curve = self.plot.plot(pen=pg.mkPen("#38BDF8", width=1.8))
        layout.addWidget(self.plot, 1)
        self._update_curve()

    def _update_curve(self) -> None:
        if self.chk_db.isChecked():
            self.plot.setLabel("left", "幅值", units="dB", color="#8B98AB")
            self.curve.setData(self._freqs, self._mag_db)
        else:
            self.plot.setLabel("left", "幅值", color="#8B98AB")
            self.curve.setData(self._freqs, self._mag)


class TriggerCaptureDialog(QDialog):
    def __init__(
        self,
        capture: TriggerCaptureFrame,
        channel_name: str,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle(f"单次触发高速录波 — {channel_name}")
        self.resize(800, 460)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(8)

        n = len(capture.samples)
        t_ms = np.arange(n, dtype=np.float64) * (1000.0 / max(1.0, capture.sample_rate_hz))
        y = np.asarray(capture.samples, dtype=np.float64)

        lbl = QLabel(
            f"通道: {channel_name}   |   采样率: {capture.sample_rate_hz:.0f} Hz   |   点数: {n}"
        )
        lbl.setObjectName("badge")
        layout.addWidget(lbl)

        plot = pg.PlotWidget()
        _style_plot_item(plot.getPlotItem(), left_label=channel_name, show_bottom=True)
        plot.setLabel("bottom", "时间", units="ms", color="#8B98AB")
        plot.plot(t_ms, y, pen=pg.mkPen("#F59E0B", width=2.0))
        layout.addWidget(plot, 1)


class ScopeWidget(QWidget):
    """高精度硬件加速三环分轨/叠加示波器，支持自由缩放、框选放大、悬停读数与独立弹出窗口。"""

    detach_toggled = Signal(bool)

    def __init__(self, controller: ServoController, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.controller = controller
        with self.controller.state_lock:
            self.channels: list[ChannelConfig] = list(controller.param_manager.channels)
        self._paused = False
        self._offline_mode = False
        self._manual_view = False
        self._show_points = False
        self._detached = False
        self._offline_ts = np.empty(0, dtype=np.float64)
        self._offline_data = np.empty((len(self.channels), 0), dtype=np.float32)
        self._last_ts = np.empty(0, dtype=np.float64)
        self._last_data = np.empty((len(self.channels), 0), dtype=np.float32)
        self._latest_trigger: TriggerCaptureFrame | None = None
        self._tri_mode = True
        self._syncing_cursors = False

        # 启用高画质抗锯齿；仅在非无头环境且具备 PyOpenGL 时启用 OpenGL，避免缺失依赖导致空白画布
        import importlib.util

        use_gl = (
            os.environ.get("QT_QPA_PLATFORM", "").lower() != "offscreen"
            and importlib.util.find_spec("OpenGL") is not None
        )
        pg.setConfigOptions(
            antialias=True,
            useOpenGL=use_gl,
            enableExperimental=use_gl,
            background="#0A0D12",
            foreground="#94A3B8",
        )
        self._build_ui()
        self.set_track("tri")

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(6)

        # --- Toolbar Row 1: Mode Switch + Scope Controls + Analysis ---
        bar_frame = QFrame()
        bar_frame.setObjectName("SubBar")
        bar1 = QHBoxLayout(bar_frame)
        bar1.setContentsMargins(8, 5, 8, 5)
        bar1.setSpacing(6)

        # Segmented view switcher: ODrive 3-Rail vs Single Overlay
        self.btn_view_tri = QPushButton("三环分轨")
        self.btn_view_tri.setObjectName("SegmentBtn")
        self.btn_view_tri.setCheckable(True)
        self.btn_view_tri.setChecked(True)

        self.btn_view_single = QPushButton("单图叠加")
        self.btn_view_single.setObjectName("SegmentBtn")
        self.btn_view_single.setCheckable(True)

        self._view_btn_group = QButtonGroup(self)
        self._view_btn_group.addButton(self.btn_view_tri)
        self._view_btn_group.addButton(self.btn_view_single)
        self.btn_view_tri.clicked.connect(lambda: self._select_track_combo("tri"))
        self.btn_view_single.clicked.connect(lambda: self._select_track_combo("all"))

        self.combo_track = QComboBox()
        for title, track in (
            ("三环分轨", "tri"),
            ("全部通道", "all"),
            ("位置轨", "position"),
            ("速度轨", "velocity"),
            ("电流轨", "current"),
        ):
            self.combo_track.addItem(title, track)
        self.combo_track.currentIndexChanged.connect(self._on_track_combo_changed)
        self.combo_track.setFixedWidth(92)

        self.btn_pause = QPushButton("暂停")
        self.btn_pause.setCheckable(True)
        self.btn_pause.toggled.connect(self._on_pause_toggled)

        btn_clear = QPushButton("清屏")
        btn_clear.clicked.connect(self._clear_scope)

        self.combo_window = QComboBox()
        for sec in (0.5, 2.0, 5.0, 10.0, 30.0):
            self.combo_window.addItem(f"{sec:g} s", sec)
        self.combo_window.setCurrentIndex(2)  # 5s default
        self.combo_window.setFixedWidth(68)

        self.chk_auto_y = QCheckBox("Y自动")
        self.chk_auto_y.setChecked(True)
        self.chk_auto_y.toggled.connect(self._on_auto_y_toggled)

        self.btn_rect_zoom = QPushButton("框选放大")
        self.btn_rect_zoom.setCheckable(True)
        self.btn_rect_zoom.setToolTip("开启后左键拉矩形框精准局部放大；关闭时左键拖动画布、滚轮缩放")
        self.btn_rect_zoom.toggled.connect(self._on_rect_zoom_toggled)

        self.btn_reset_view = QPushButton("重置视图")
        self.btn_reset_view.setToolTip("恢复实时 X/Y 自动跟随与完整视野（手动放缩后点此复位）")
        self.btn_reset_view.clicked.connect(self.reset_view)

        self.chk_points = QCheckBox("采样点")
        self.chk_points.setToolTip("在曲线上显示每个真实采样点，局部放大核对毛刺与阶跃细节")
        self.chk_points.toggled.connect(self._on_points_toggled)

        self.chk_cursors = QCheckBox("游标")
        self.chk_cursors.toggled.connect(self._on_cursors_toggled)

        self.btn_detach = QPushButton("⤢ 独立窗口")
        self.btn_detach.setObjectName("primaryBtn")
        self.btn_detach.setToolTip("将示波器弹出为可最大化/拖到副屏的独立大窗口")
        self.btn_detach.clicked.connect(self._on_detach_clicked)

        self.btn_trig_toggle = QPushButton("触发录波 ▾")
        self.btn_trig_toggle.setCheckable(True)
        self.btn_trig_toggle.setChecked(False)

        btn_step = QPushButton("阶跃指标")
        btn_step.clicked.connect(self._run_step_analysis)

        btn_fft = QPushButton("频谱分析")
        btn_fft.clicked.connect(self._run_fft_analysis)

        btn_export = QPushButton("导出 CSV")
        btn_export.clicked.connect(self._export_csv)

        btn_load = QPushButton("载入 CSV")
        btn_load.clicked.connect(self._load_csv)

        bar1.addWidget(self.btn_view_tri)
        bar1.addWidget(self.btn_view_single)
        bar1.addWidget(self.combo_track)
        bar1.addWidget(self.btn_pause)
        bar1.addWidget(btn_clear)
        bar1.addWidget(QLabel("窗:"))
        bar1.addWidget(self.combo_window)
        bar1.addWidget(self.chk_auto_y)
        bar1.addWidget(self.btn_rect_zoom)
        bar1.addWidget(self.btn_reset_view)
        bar1.addWidget(self.chk_points)
        bar1.addWidget(self.chk_cursors)
        bar1.addStretch(1)
        bar1.addWidget(self.btn_trig_toggle)
        bar1.addWidget(btn_step)
        bar1.addWidget(btn_fft)
        bar1.addWidget(btn_export)
        bar1.addWidget(btn_load)
        bar1.addWidget(self.btn_detach)
        root.addWidget(bar_frame)

        # --- Toolbar Row 2: Collapsible Trigger Scope Drawer ---
        self._trig_frame = QFrame()
        self._trig_frame.setObjectName("SubBar")
        self._trig_frame.setVisible(False)
        self.btn_trig_toggle.toggled.connect(self._trig_frame.setVisible)

        bar2 = QHBoxLayout(self._trig_frame)
        bar2.setContentsMargins(8, 5, 8, 5)
        bar2.setSpacing(6)
        lbl_t = QLabel("单次触发录波")
        lbl_t.setObjectName("SectionTitle")
        bar2.addWidget(lbl_t)

        self.combo_trig_ch = QComboBox()
        for ch in self.channels:
            self.combo_trig_ch.addItem(f"CH{ch.index} {ch.name}", ch.index)
        if self.combo_trig_ch.count() > 1:
            self.combo_trig_ch.setCurrentIndex(1)

        self.combo_trig_edge = QComboBox()
        self.combo_trig_edge.addItem("上升沿", TriggerEdge.RISING)
        self.combo_trig_edge.addItem("下降沿", TriggerEdge.FALLING)

        self.spin_trig_thresh = QDoubleSpinBox()
        self.spin_trig_thresh.setRange(-1000.0, 1000.0)
        self.spin_trig_thresh.setDecimals(3)
        self.spin_trig_thresh.setValue(0.5)

        self.spin_trig_pts = QSpinBox()
        self.spin_trig_pts.setRange(64, 2048)
        self.spin_trig_pts.setSingleStep(128)
        self.spin_trig_pts.setValue(512)

        self.btn_arm = QPushButton("单次触发布防")
        self.btn_arm.clicked.connect(self._arm_trigger)
        self.btn_arm.setEnabled(False)
        self.btn_arm.setToolTip("当前固件没有串口高速录波命令，使用状态轮询、RTT 或 Ozone。")

        self.btn_view_trig = QPushButton("查看最近录波")
        self.btn_view_trig.setEnabled(False)
        self.btn_view_trig.clicked.connect(self._show_latest_trigger)

        bar2.addWidget(self.combo_trig_ch)
        bar2.addWidget(self.combo_trig_edge)
        bar2.addWidget(QLabel("阈值:"))
        bar2.addWidget(self.spin_trig_thresh)
        bar2.addWidget(QLabel("点数:"))
        bar2.addWidget(self.spin_trig_pts)
        bar2.addWidget(self.btn_arm)
        bar2.addWidget(self.btn_view_trig)
        bar2.addStretch(1)
        root.addWidget(self._trig_frame)

        # --- Hover Crosshair & Cursor Measurement Readout Strip ---
        self.lbl_hover = QLabel("悬停读数：将鼠标移至波形上查看精确时刻与各通道数值 · 滚轮缩放 / 框选局部放大")
        self.lbl_hover.setObjectName("badge")
        self.lbl_hover.setStyleSheet(
            'font-family: "JetBrains Mono", Consolas, monospace; font-size: 11px; color: #94A3B8;'
        )
        root.addWidget(self.lbl_hover)

        self.lbl_cursor = QLabel("游标未启用")
        self.lbl_cursor.setObjectName("badge")
        self.lbl_cursor.setVisible(False)
        root.addWidget(self.lbl_cursor)

        # --- Plot Canvas Stack (Page 0: ODrive 3-Rail Split | Page 1: Single Overlay) + Legend ---
        body = QHBoxLayout()
        body.setSpacing(6)

        self._plot_stack = QStackedWidget()

        # Page 0: ODrive 3-Rail Synchronized Split Scope
        self._tri_glw = pg.GraphicsLayoutWidget()
        self._tri_glw.setBackground("#0A0D12")
        self._tri_glw.ci.layout.setContentsMargins(2, 2, 4, 2)
        self._tri_glw.ci.layout.setSpacing(5)
        self._tri_plots: list[pg.PlotItem] = []
        self._tri_curves: dict[int, pg.PlotDataItem] = {}
        self._tri_v_cursors: list[tuple[pg.InfiniteLine, pg.InfiniteLine]] = []

        master_plot: pg.PlotItem | None = None
        for row, (title, unit, ch_indices) in enumerate(TRI_RAIL_DEFS):
            p = self._tri_glw.addPlot(row=row, col=0)
            _style_plot_item(p, title=title, left_label=unit, show_bottom=(row == len(TRI_RAIL_DEFS) - 1))
            p.enableAutoRange(axis="y", enable=True)
            if master_plot is None:
                master_plot = p
            else:
                p.setXLink(master_plot)
            for idx in ch_indices:
                if idx < len(self.channels):
                    ch = self.channels[idx]
                    is_ref = ("目标" in ch.name) or ("ref" in ch.name.lower())
                    pen = pg.mkPen(
                        color=ch.color,
                        width=1.5 if is_ref else 2.0,
                        style=Qt.PenStyle.DashLine if is_ref else Qt.PenStyle.SolidLine,
                    )
                    curve = p.plot(pen=pen, name=ch.name, clipToView=True, autoDownsample=False)
                    curve.setVisible(ch.visible)
                    self._tri_curves[idx] = curve
            vb = p.getViewBox()
            if vb is not None:
                vb.sigRangeChangedManually.connect(self._on_manual_zoom_pan)
            c_pen1 = pg.mkPen("#F59E0B", width=1.2, style=Qt.PenStyle.DashLine)
            c_pen2 = pg.mkPen("#EC4899", width=1.2, style=Qt.PenStyle.DashLine)
            vc1 = pg.InfiniteLine(angle=90, movable=True, pen=c_pen1)
            vc2 = pg.InfiniteLine(angle=90, movable=True, pen=c_pen2)
            vc1.setVisible(False)
            vc2.setVisible(False)
            vc1.sigPositionChanged.connect(lambda line=vc1: self._on_tri_cursor_moved(0, line))
            vc2.sigPositionChanged.connect(lambda line=vc2: self._on_tri_cursor_moved(1, line))
            p.addItem(vc1, ignoreBounds=True)
            p.addItem(vc2, ignoreBounds=True)
            self._tri_v_cursors.append((vc1, vc2))
            self._tri_plots.append(p)

        # Page 1: Single Overlay PlotWidget (preserved as self.plot for compatibility)
        self.plot = pg.PlotWidget()
        _style_plot_item(self.plot.getPlotItem(), title="全部通道叠加", left_label="数值", show_bottom=True)
        self.plot.enableAutoRange(axis="y", enable=True)
        if self.plot.getViewBox() is not None:
            self.plot.getViewBox().sigRangeChangedManually.connect(self._on_manual_zoom_pan)

        self.curves: list[pg.PlotDataItem] = []
        self._ch_checks: list[QCheckBox] = []
        self._ch_val_labels: list[QLabel] = []

        # Right 通道 Legend Card
        legend_frame = QFrame()
        legend_frame.setObjectName("Card")
        legend_frame.setFixedWidth(188)
        v_leg = QVBoxLayout(legend_frame)
        v_leg.setContentsMargins(9, 8, 9, 8)
        v_leg.setSpacing(6)
        lbl_hdr = QLabel("实时通道")
        lbl_hdr.setObjectName("SectionTitle")
        v_leg.addWidget(lbl_hdr)

        for ch in self.channels:
            is_ref = ("目标" in ch.name) or ("ref" in ch.name.lower())
            pen = pg.mkPen(
                color=ch.color,
                width=1.5 if is_ref else 1.8,
                style=Qt.PenStyle.DashLine if is_ref else Qt.PenStyle.SolidLine,
            )
            curve = self.plot.plot(pen=pen, name=ch.name, clipToView=True, autoDownsample=False)
            curve.setVisible(ch.visible)
            self.curves.append(curve)

            row_frame = QFrame()
            row_frame.setStyleSheet(
                "QFrame { background-color: #10151F; border: 1px solid #1E2738; border-radius: 5px; }"
            )
            row = QHBoxLayout(row_frame)
            row.setContentsMargins(6, 4, 6, 4)
            row.setSpacing(4)

            chk = QCheckBox(ch.name)
            chk.setChecked(ch.visible)
            chk.setStyleSheet(
                f"QCheckBox {{ color: {ch.color}; font-weight: 600; font-size: 11px; }}"
                "QCheckBox:disabled { color: #4A5568; }"
            )
            chk.toggled.connect(lambda checked, idx=ch.index: self._toggle_channel(idx, checked))
            unavailable = "未提供" in ch.name
            chk.setEnabled(not unavailable)

            val_lbl = QLabel("--")
            val_lbl.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            val_lbl.setStyleSheet(
                'font-family: "JetBrains Mono", Consolas, monospace; font-size: 11px; color: #E2E8F0; border: none;'
            )
            row.addWidget(chk, 1)
            row.addWidget(val_lbl)
            v_leg.addWidget(row_frame)
            self._ch_checks.append(chk)
            self._ch_val_labels.append(val_lbl)

        v_leg.addStretch(1)

        # Single-plot dual crosshair cursors
        c_pen_v1 = pg.mkPen("#F59E0B", width=1.2, style=Qt.PenStyle.DashLine)
        c_pen_v2 = pg.mkPen("#EC4899", width=1.2, style=Qt.PenStyle.DashLine)
        c_pen_h = pg.mkPen("#38BDF8", width=1.2, style=Qt.PenStyle.DashLine)
        self.v_cur1 = pg.InfiniteLine(angle=90, movable=True, pen=c_pen_v1)
        self.v_cur2 = pg.InfiniteLine(angle=90, movable=True, pen=c_pen_v2)
        self.h_cur1 = pg.InfiniteLine(angle=0, movable=True, pen=c_pen_h)
        self.h_cur2 = pg.InfiniteLine(angle=0, movable=True, pen=c_pen_h)
        for line in (self.v_cur1, self.v_cur2, self.h_cur1, self.h_cur2):
            line.setVisible(False)
            line.sigPositionChanged.connect(self._update_cursor_readout)
            self.plot.addItem(line, ignoreBounds=True)

        # Also add horizontal measurement cursors on the top rail (Position) in tri-rail mode
        self._tri_h_cur1 = pg.InfiniteLine(angle=0, movable=True, pen=c_pen_h)
        self._tri_h_cur2 = pg.InfiniteLine(angle=0, movable=True, pen=c_pen_h)
        for line in (self._tri_h_cur1, self._tri_h_cur2):
            line.setVisible(False)
            line.sigPositionChanged.connect(self._update_cursor_readout)
            self._tri_plots[0].addItem(line, ignoreBounds=True)

        self._plot_stack.addWidget(self._tri_glw)
        self._plot_stack.addWidget(self.plot)

        # 实时悬停十字准星（轻量化淡色虚线）
        hover_pen = pg.mkPen("#475569", width=1.0, style=Qt.PenStyle.DotLine)
        self._hover_v_single = pg.InfiniteLine(angle=90, movable=False, pen=hover_pen)
        self._hover_v_single.setVisible(False)
        self.plot.addItem(self._hover_v_single, ignoreBounds=True)
        self._hover_v_tri: list[pg.InfiniteLine] = []
        for p in self._tri_plots:
            line = pg.InfiniteLine(angle=90, movable=False, pen=hover_pen)
            line.setVisible(False)
            p.addItem(line, ignoreBounds=True)
            self._hover_v_tri.append(line)

        self._tri_glw.scene().sigMouseMoved.connect(self._on_mouse_moved_tri)
        self.plot.scene().sigMouseMoved.connect(self._on_mouse_moved_single)

        body.addWidget(self._plot_stack, 1)
        body.addWidget(legend_frame)
        root.addLayout(body, 1)

    def _select_track_combo(self, track: str) -> None:
        idx = self.combo_track.findData(track)
        if idx >= 0:
            self.combo_track.setCurrentIndex(idx)

    def _on_track_combo_changed(self) -> None:
        track = self.combo_track.currentData()
        if track:
            self.set_track(str(track))

    def refresh_plot(self) -> None:
        if self._paused or self._offline_mode:
            return
        win_s = float(self.combo_window.currentData())
        # Always access ring_buffer via property (connect_rtt replaces buffer instance)
        ts, data = self.controller.ring_buffer.get_window(win_s)
        if ts.size == 0:
            return
        self._last_ts = ts
        self._last_data = data
        self._render_arrays(ts, data)

    def _render_arrays(self, ts: np.ndarray, data: np.ndarray) -> None:
        for i, curve in enumerate(self.curves):
            if i < data.shape[0]:
                if self._tri_mode:
                    tri_curve = self._tri_curves.get(i)
                    if tri_curve is not None and tri_curve.isVisible():
                        tri_curve.setData(ts, data[i], connect="finite")
                else:
                    if curve.isVisible():
                        curve.setData(ts, data[i], connect="finite")

                if ts.size > 0:
                    val = float(data[i, -1])
                    self._ch_val_labels[i].setText(f"{val:.3f}" if math.isfinite(val) else "--")

    def _toggle_channel(self, index: int, visible: bool) -> None:
        if 0 <= index < len(self.curves):
            self.curves[index].setVisible(visible)
            tri_curve = self._tri_curves.get(index)
            if tri_curve is not None:
                tri_curve.setVisible(visible)
            if visible and self._last_ts.size > 0 and index < self._last_data.shape[0]:
                if self._tri_mode and tri_curve is not None:
                    tri_curve.setData(self._last_ts, self._last_data[index], connect="finite")
                else:
                    self.curves[index].setData(self._last_ts, self._last_data[index], connect="finite")

    def _on_pause_toggled(self, checked: bool) -> None:
        self._paused = checked
        if not checked and self._offline_mode:
            self._offline_mode = False
        self.btn_pause.setText("继续" if checked else "暂停")

    def _all_viewboxes(self) -> list[pg.ViewBox]:
        vbs: list[pg.ViewBox] = []
        if self.plot.getViewBox() is not None:
            vbs.append(self.plot.getViewBox())
        for p in self._tri_plots:
            vb = p.getViewBox()
            if vb is not None:
                vbs.append(vb)
        return vbs

    def _on_manual_zoom_pan(self, *_args) -> None:
        """用户一旦滚轮缩放或拖拽/框选，立即锁定手动视野，防止实时刷新把视图拉回。"""
        if not self._manual_view:
            self._manual_view = True
            for vb in self._all_viewboxes():
                vb.enableAutoRange(x=False, y=False)
            self.btn_reset_view.setText("恢复跟随")
            self.btn_reset_view.setObjectName("warnBtn")
            self.btn_reset_view.style().unpolish(self.btn_reset_view)
            self.btn_reset_view.style().polish(self.btn_reset_view)

    def reset_view(self) -> None:
        """一键恢复 X 实时滚动与 Y 自动量程（退出手动放缩锁定）。"""
        self._manual_view = False
        auto_y = self.chk_auto_y.isChecked()
        for vb in self._all_viewboxes():
            vb.enableAutoRange(x=True, y=auto_y)
        self.btn_reset_view.setText("重置视图")
        self.btn_reset_view.setObjectName("")
        self.btn_reset_view.style().unpolish(self.btn_reset_view)
        self.btn_reset_view.style().polish(self.btn_reset_view)
        if self._last_ts.size > 0:
            self.plot.autoRange()
            for p in self._tri_plots:
                p.autoRange()

    def _on_rect_zoom_toggled(self, checked: bool) -> None:
        mode = pg.ViewBox.RectMode if checked else pg.ViewBox.PanMode
        for vb in self._all_viewboxes():
            vb.setMouseMode(mode)

    def _on_points_toggled(self, checked: bool) -> None:
        self._show_points = checked
        sym = "o" if checked else None
        for idx, curve in enumerate(self.curves):
            color = self.channels[idx].color if idx < len(self.channels) else "#38BDF8"
            curve.setSymbol(sym)
            if checked:
                curve.setSymbolSize(4)
                curve.setSymbolBrush(color)
                curve.setSymbolPen(None)
        for idx, curve in self._tri_curves.items():
            color = self.channels[idx].color if idx < len(self.channels) else "#38BDF8"
            curve.setSymbol(sym)
            if checked:
                curve.setSymbolSize(4)
                curve.setSymbolBrush(color)
                curve.setSymbolPen(None)

    def _on_detach_clicked(self) -> None:
        self.detach_toggled.emit(not self._detached)

    def set_detached_state(self, detached: bool) -> None:
        self._detached = detached
        self.btn_detach.setText("⤡ 停靠回主窗" if detached else "⤢ 独立窗口")

    def _update_hover_readout(self, t_val: float) -> None:
        if self._last_ts.size == 0:
            return
        idx = int(np.searchsorted(self._last_ts, t_val))
        idx = max(0, min(self._last_ts.size - 1, idx))
        actual_t = float(self._last_ts[idx])
        parts = [f"t = {actual_t:.4f} s"]
        for ch_idx, ch in enumerate(self.channels):
            if ch_idx >= self._last_data.shape[0]:
                break
            visible = (
                self._tri_curves[ch_idx].isVisible()
                if self._tri_mode and ch_idx in self._tri_curves
                else self.curves[ch_idx].isVisible()
            )
            if not visible:
                continue
            val = float(self._last_data[ch_idx, idx])
            if math.isfinite(val):
                parts.append(f"{ch.name}: {val:.4f}")
        self.lbl_hover.setText("  |  ".join(parts))

    def _on_mouse_moved_tri(self, pos) -> None:
        if not self._tri_mode or self._last_ts.size == 0:
            return
        for p in self._tri_plots:
            vb = p.getViewBox()
            if vb is not None and p.sceneBoundingRect().contains(pos):
                t_val = float(vb.mapSceneToView(pos).x())
                for line in self._hover_v_tri:
                    line.setPos(t_val)
                    line.setVisible(True)
                self._update_hover_readout(t_val)
                return

    def _on_mouse_moved_single(self, pos) -> None:
        if self._tri_mode or self._last_ts.size == 0:
            return
        vb = self.plot.getViewBox()
        if vb is not None and self.plot.sceneBoundingRect().contains(pos):
            t_val = float(vb.mapSceneToView(pos).x())
            self._hover_v_single.setPos(t_val)
            self._hover_v_single.setVisible(True)
            self._update_hover_readout(t_val)

    def _on_auto_y_toggled(self, checked: bool) -> None:
        if checked and self._manual_view:
            self.reset_view()
            return
        self.plot.enableAutoRange(axis="y", enable=checked)
        for p in self._tri_plots:
            p.enableAutoRange(axis="y", enable=checked)

    def _clear_scope(self) -> None:
        self._offline_mode = False
        self.controller.ring_buffer.clear()
        self._last_ts = np.empty(0, dtype=np.float64)
        self._last_data = np.empty((len(self.channels), 0), dtype=np.float32)
        for curve in self.curves:
            curve.setData([], [])
        for curve in self._tri_curves.values():
            curve.setData([], [])
        for lbl in self._ch_val_labels:
            lbl.setText("--")

    def _on_cursors_toggled(self, enabled: bool) -> None:
        self.lbl_cursor.setVisible(enabled)
        if enabled:
            if self._tri_mode:
                (x0, x1), (y0, y1) = self._tri_plots[0].viewRange()
                x_a = x0 + 0.25 * (x1 - x0)
                x_b = x0 + 0.75 * (x1 - x0)
                self._syncing_cursors = True
                for vc1, vc2 in self._tri_v_cursors:
                    vc1.setPos(x_a)
                    vc2.setPos(x_b)
                self._tri_h_cur1.setPos(y0 + 0.25 * (y1 - y0))
                self._tri_h_cur2.setPos(y0 + 0.75 * (y1 - y0))
                self._syncing_cursors = False
            else:
                (x0, x1), (y0, y1) = self.plot.viewRange()
                self.v_cur1.setPos(x0 + 0.25 * (x1 - x0))
                self.v_cur2.setPos(x0 + 0.75 * (x1 - x0))
                self.h_cur1.setPos(y0 + 0.25 * (y1 - y0))
                self.h_cur2.setPos(y0 + 0.75 * (y1 - y0))

        for line in (self.v_cur1, self.v_cur2, self.h_cur1, self.h_cur2):
            line.setVisible(enabled and not self._tri_mode)
        for vc1, vc2 in self._tri_v_cursors:
            vc1.setVisible(enabled and self._tri_mode)
            vc2.setVisible(enabled and self._tri_mode)
        self._tri_h_cur1.setVisible(enabled and self._tri_mode)
        self._tri_h_cur2.setVisible(enabled and self._tri_mode)
        if enabled:
            self._update_cursor_readout()

    def _on_tri_cursor_moved(self, which: int, source: pg.InfiniteLine) -> None:
        if self._syncing_cursors:
            return
        self._syncing_cursors = True
        pos = float(source.value())
        for pair in self._tri_v_cursors:
            if pair[which] is not source:
                pair[which].setPos(pos)
        self._syncing_cursors = False
        self._update_cursor_readout()

    def _update_cursor_readout(self) -> None:
        if self._tri_mode:
            t1 = float(self._tri_v_cursors[0][0].value())
            t2 = float(self._tri_v_cursors[0][1].value())
            y1 = float(self._tri_h_cur1.value())
            y2 = float(self._tri_h_cur2.value())
        else:
            t1 = float(self.v_cur1.value())
            t2 = float(self.v_cur2.value())
            y1 = float(self.h_cur1.value())
            y2 = float(self.h_cur2.value())
        dt = abs(t2 - t1)
        dy = y2 - y1
        freq_txt = f"{1.0 / dt:.2f} Hz" if dt > 1e-9 else "∞ Hz"
        self.lbl_cursor.setText(
            f"X1={t1:.4f}s   X2={t2:.4f}s   Δt={dt * 1000.0:.2f} ms ({freq_txt})   |   "
            f"Y1={y1:.4f}   Y2={y2:.4f}   Δy={dy:+.4f}"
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
        lay.setContentsMargins(12, 12, 12, 12)
        lay.setSpacing(8)

        lay.addWidget(QLabel("选择反馈通道："))
        cmb_sig = QComboBox()
        for ch in self.channels:
            cmb_sig.addItem(f"CH{ch.index} - {ch.name}", ch.index)
        default_sig = 6 if (len(self.channels) > 6 and "未提供" not in self.channels[6].name) else 4
        if default_sig < cmb_sig.count():
            cmb_sig.setCurrentIndex(default_sig)
        lay.addWidget(cmb_sig)

        cmb_ref: QComboBox | None = None
        if include_ref:
            lay.addWidget(QLabel("参考目标通道（可选）："))
            cmb_ref = QComboBox()
            cmb_ref.addItem("自动检测 (无参考通道)", -1)
            for ch in self.channels:
                cmb_ref.addItem(f"CH{ch.index} - {ch.name}", ch.index)
            default_ref = 6 if default_sig == 6 else 4  # +1 offset for "自动检测"
            if default_ref < cmb_ref.count():
                cmb_ref.setCurrentIndex(default_ref)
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
        ts, data = (
            self.controller.ring_buffer.get_all()
            if not self._offline_mode
            else self._active_dataset()
        )
        if ts.size == 0:
            QMessageBox.warning(self, "导出 CSV", "当前没有可导出的波形数据。")
            return
        path, _ = QFileDialog.getSaveFileName(
            self, "导出波形 CSV", "servoscope_capture.csv", "波形文件 (*.csv)"
        )
        if not path:
            return
        names = [ch.name for ch in self.channels]
        n = export_telemetry_csv(path, ts, data, names)
        QMessageBox.information(self, "导出成功", f"已导出 {n} 行数据至:\n{path}")

    def _load_csv(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self, "载入离线 CSV", "", "波形文件 (*.csv)"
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
            if self._tri_mode:
                for p in self._tri_plots:
                    p.autoRange()
            else:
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

    def active_dataset(self) -> tuple[np.ndarray, np.ndarray]:
        return self._active_dataset()

    def set_track(self, track: str) -> None:
        indices = {
            "tri": (0, 1, 2, 3, 4, 5, 6),
            "position": (5, 6),
            "velocity": (3, 4),
            "current": (0, 1, 2),
            "all": tuple(range(8)),
        }
        if track not in indices:
            raise ValueError("未知分轨")

        self._tri_mode = track == "tri"
        self._plot_stack.setCurrentIndex(0 if self._tri_mode else 1)

        self.btn_view_tri.blockSignals(True)
        self.btn_view_single.blockSignals(True)
        self.btn_view_tri.setChecked(self._tri_mode)
        self.btn_view_single.setChecked(not self._tri_mode)
        self.btn_view_tri.blockSignals(False)
        self.btn_view_single.blockSignals(False)

        combo_idx = self.combo_track.findData(track)
        if combo_idx >= 0 and self.combo_track.currentIndex() != combo_idx:
            self.combo_track.blockSignals(True)
            self.combo_track.setCurrentIndex(combo_idx)
            self.combo_track.blockSignals(False)

        for i, checkbox in enumerate(self._ch_checks):
            checkbox.setChecked(i in indices[track] and checkbox.isEnabled())

        if self.chk_cursors.isChecked():
            self._on_cursors_toggled(True)

        if self._last_ts.size > 0 and self._last_data.size > 0:
            self._render_arrays(self._last_ts, self._last_data)

    def refresh_capabilities(self) -> None:
        supported = self.controller.protocol.capabilities.supports_trigger_scope
        self.btn_arm.setEnabled(supported)

    def sync_channels(self) -> None:
        with self.controller.state_lock:
            self.channels = list(self.controller.param_manager.channels)
        self.combo_trig_ch.clear()
        for i, channel in enumerate(self.channels):
            self.combo_trig_ch.addItem(f"CH{channel.index} {channel.name}", channel.index)
            if i < len(self._ch_checks):
                checkbox = self._ch_checks[i]
                checkbox.setText(channel.name)
                available = "未提供" not in channel.name
                checkbox.setEnabled(available)
                want_checked = (
                    available if self._tri_mode and i < 7 else (channel.visible and available)
                )
                checkbox.setChecked(want_checked)
                self.curves[i].setData([], [])
                if i in self._tri_curves:
                    self._tri_curves[i].setData([], [])
                self._ch_val_labels[i].setText("--")
        self._offline_mode = False
        self._paused = False
        self.btn_pause.setChecked(False)
        self._last_ts = np.empty(0, dtype=np.float64)
        self._last_data = np.empty((len(self.channels), 0), dtype=np.float32)
        self.refresh_capabilities()
