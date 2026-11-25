"""多轴管理、群控与对比曲线的控件绑定，不承担通信和分析。"""
from __future__ import annotations

import math
import threading
import pyqtgraph as pg
from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QBrush, QColor, QFont
from PySide6.QtWidgets import (
    QButtonGroup,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QPushButton,
    QSpinBox,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from servoscope.core.recorder import export_multi_axis_csv
from servoscope.core.signal_gen import SignalConfig, WaveformType
from servoscope.protocol import ControlMode

from .theme import MULTI_AXIS_COLORS


class MultiAxisPanel(QWidget):
    focus_requested = Signal(int)
    scan_completed = Signal(object)

    def __init__(self, controller, parent=None):
        super().__init__(parent)
        self.controller = controller
        self._rows: dict[int, int] = {}
        self._curves: dict[int, pg.PlotDataItem] = {}
        self._scan_thread: threading.Thread | None = None
        self._dim_buttons: list[QPushButton] = []
        self._mono_font = QFont("Consolas", 10)
        self._build_ui()
        self.scan_completed.connect(self._scan_finished)
        self.refresh()

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(6, 6, 6, 6)
        root.setSpacing(6)

        # --- Card 1: Bus Nodes & Online Scan Bar ---
        node_card = QFrame()
        node_card.setObjectName("SubBar")
        nodes = QHBoxLayout(node_card)
        nodes.setContentsMargins(10, 6, 10, 6)
        nodes.setSpacing(6)

        lbl_bus = QLabel("总线节点")
        lbl_bus.setObjectName("SectionTitle")
        nodes.addWidget(lbl_bus)

        self.spin_id = QSpinBox()
        self.spin_id.setRange(1, 254)
        self.spin_id.setValue(99)
        self.spin_id.setFixedWidth(64)
        nodes.addWidget(QLabel("ID:"))
        nodes.addWidget(self.spin_id)

        for text, obj_name, action in (
            ("五路预设 [3..19]", "primaryBtn", lambda: self._preset([3, 7, 11, 15, 19])),
            ("单机 99", "", lambda: self._preset([99])),
            ("+ 添加", "", lambda: self._node(True)),
            ("- 移除", "", lambda: self._node(False)),
        ):
            button = QPushButton(text)
            if obj_name:
                button.setObjectName(obj_name)
            button.clicked.connect(action)
            nodes.addWidget(button)

        nodes.addSpacing(10)
        nodes.addWidget(QLabel("扫描候选:"))
        self.scan_ids = QLineEdit("3,7,11,15,19,99")
        self.scan_ids.setMinimumWidth(140)
        nodes.addWidget(self.scan_ids, 1)

        self.btn_scan = QPushButton("扫描总线")
        self.btn_scan.setObjectName("successBtn")
        self.btn_scan.clicked.connect(self._scan)
        nodes.addWidget(self.btn_scan)
        root.addWidget(node_card)

        # --- Card 2: Group Actions + Synchronized Excitation ---
        cmd_card = QFrame()
        cmd_card.setObjectName("SubBar")
        cmd_v = QVBoxLayout(cmd_card)
        cmd_v.setContentsMargins(10, 6, 10, 6)
        cmd_v.setSpacing(6)

        actions = QHBoxLayout()
        actions.setSpacing(6)
        lbl_grp = QLabel("群控操作")
        lbl_grp.setObjectName("SectionTitle")
        actions.addWidget(lbl_grp)

        for text, obj_name, action in (
            ("全部恢复限流", "successBtn", self.controller.enable_all_axes),
            ("全部目标归零", "primaryBtn", self.controller.zero_all_targets),
            ("全部停机", "estopBtn", self.controller.estop),
            ("停止激励", "", self.controller.stop_excitation),
            ("导出多轴 CSV", "", self._export),
        ):
            button = QPushButton(text)
            if obj_name:
                button.setObjectName(obj_name)
            button.clicked.connect(lambda checked=False, fn=action: self._call(fn))
            actions.addWidget(button)
        actions.addStretch(1)
        cmd_v.addLayout(actions)

        signal = QHBoxLayout()
        signal.setSpacing(6)
        lbl_sig = QLabel("群控激励")
        lbl_sig.setObjectName("SectionTitle")
        signal.addWidget(lbl_sig)

        self.combo_wave = QComboBox()
        for wave in WaveformType:
            self.combo_wave.addItem({"step": "阶跃", "square": "方波", "sine": "正弦", "ramp": "三角斜坡", "chirp": "扫频正弦"}.get(wave.value.lower(), wave.value), wave)
        self.combo_wave.currentIndexChanged.connect(self._sync_chirp_visibility)

        self.amplitude = QDoubleSpinBox()
        self.amplitude.setRange(1, 32767)
        self.amplitude.setValue(5)
        self.amplitude.setFixedWidth(74)

        self.offset = QDoubleSpinBox()
        self.offset.setRange(-32768, 32767)
        self.offset.setFixedWidth(74)

        self.frequency = QDoubleSpinBox()
        self.frequency.setRange(0.01, 20)
        self.frequency.setValue(0.5)
        self.frequency.setFixedWidth(68)

        self.end_frequency = QDoubleSpinBox()
        self.end_frequency.setRange(0.01, 20)
        self.end_frequency.setValue(10)
        self.end_frequency.setFixedWidth(68)

        self.duration = QDoubleSpinBox()
        self.duration.setRange(0.1, 3600)
        self.duration.setValue(10)
        self.duration.setFixedWidth(68)

        self.chirp_method = QComboBox()
        self.chirp_method.addItems(["线性扫频", "对数扫频"])

        self._lbl_end_f = QLabel("终频Hz:")
        self._lbl_dur = QLabel("时长s:")

        for title, widget in (
            ("波形:", self.combo_wave),
            ("幅值:", self.amplitude),
            ("偏置:", self.offset),
            ("频率Hz:", self.frequency),
        ):
            signal.addWidget(QLabel(title))
            signal.addWidget(widget)

        signal.addWidget(self._lbl_end_f)
        signal.addWidget(self.end_frequency)
        signal.addWidget(self._lbl_dur)
        signal.addWidget(self.duration)
        signal.addWidget(self.chirp_method)

        btn_excite = QPushButton("勾选轴同步激励")
        btn_excite.setObjectName("primaryBtn")
        btn_excite.clicked.connect(lambda: self._call(self._excite))
        signal.addWidget(btn_excite)
        signal.addStretch(1)
        cmd_v.addLayout(signal)
        root.addWidget(cmd_card)

        # --- Center Vertical Splitter: Matrix Table + Multi-Axis Comparison Plot ---
        splitter = QSplitter(Qt.Orientation.Vertical)

        self.table = QTableWidget(0, 11)
        self.table.setAlternatingRowColors(True)
        self.table.verticalHeader().setVisible(False)
        self.table.verticalHeader().setDefaultSectionSize(34)
        self.table.itemChanged.connect(self._checked)
        self.table.setHorizontalHeaderLabels(
            [
                "节点 ID",
                "状态",
                "故障",
                "Pos_ref",
                "Pos_fb",
                "Vel (rad/s)",
                "|Iq| (A)",
                "目标 (rad)",
                "下发",
                "停机",
                "精调",
            ]
        )
        hdr = self.table.horizontalHeader()
        for col in range(11):
            mode = (
                QHeaderView.ResizeMode.Stretch
                if col in (3, 4, 5, 6, 7)
                else QHeaderView.ResizeMode.ResizeToContents
            )
            hdr.setSectionResizeMode(col, mode)
        splitter.addWidget(self.table)

        # Bottom comparison plot card
        plot_card = QFrame()
        plot_card.setObjectName("Card")
        plot_v = QVBoxLayout(plot_card)
        plot_v.setContentsMargins(8, 6, 8, 6)
        plot_v.setSpacing(6)

        dim_row = QHBoxLayout()
        dim_row.setSpacing(6)
        lbl_cmp = QLabel("实际工况多轴对比")
        lbl_cmp.setObjectName("SectionTitle")
        dim_row.addWidget(lbl_cmp)

        self.dimension = QComboBox()
        dim_items = (
            ("实际位置", "position"),
            ("速度", "velocity"),
            ("|Iq|", "current"),
            ("跟随误差", "error"),
        )
        for label, key in dim_items:
            self.dimension.addItem(label, key)
        self.dimension.setVisible(False)
        dim_row.addWidget(self.dimension)

        self._dim_group = QButtonGroup(self)
        self._dim_group.setExclusive(True)
        for idx, (label, _key) in enumerate(dim_items):
            btn = QPushButton(label)
            btn.setObjectName("SegmentBtn")
            btn.setCheckable(True)
            btn.setChecked(idx == 0)
            btn.clicked.connect(lambda _chk=False, i=idx: self.dimension.setCurrentIndex(i))
            self._dim_group.addButton(btn, idx)
            dim_row.addWidget(btn)
            self._dim_buttons.append(btn)
        self.dimension.currentIndexChanged.connect(self._on_dim_changed)
        dim_row.addStretch(1)
        plot_v.addLayout(dim_row)

        self.plot = pg.PlotWidget()
        self.plot.setBackground("#0B0F17")
        self.plot.addLegend(offset=(10, 8))
        self.plot.showGrid(x=True, y=True, alpha=0.18)
        self.plot.setLabel("bottom", "主机接收时间", units="s", color="#8B98AB")
        self.plot.setLabel("left", "实际位置", color="#8B98AB")
        for axis_name in ("left", "bottom"):
            ax = self.plot.getAxis(axis_name)
            if ax is not None:
                ax.setPen(pg.mkPen("#242E40"))
                ax.setTextPen(pg.mkPen("#8B98AB"))
        plot_v.addWidget(self.plot, 1)

        splitter.addWidget(plot_card)
        splitter.setSizes([250, 390])
        root.addWidget(splitter, 1)

        self.status = QLabel("群控为逐轴单播；同步激励共享主机时间基准。")
        self.status.setObjectName("MutedNote")
        root.addWidget(self.status)

        self._sync_chirp_visibility()

    def _sync_chirp_visibility(self) -> None:
        is_chirp = self.combo_wave.currentData() == WaveformType.CHIRP
        for w in (self._lbl_end_f, self.end_frequency, self._lbl_dur, self.duration, self.chirp_method):
            w.setVisible(is_chirp)

    def _on_dim_changed(self, idx: int) -> None:
        if 0 <= idx < len(self._dim_buttons):
            self._dim_buttons[idx].setChecked(True)
        self.plot.setLabel("left", self.dimension.currentText(), color="#8B98AB")

    def _call(self, action):
        try:
            action()
        except Exception as exc:
            self.status.setText(str(exc))

    def _preset(self, ids):
        self._call(lambda: self.controller.set_active_ids(ids))
        self.refresh()

    def _node(self, add):
        action = self.controller.add_axis if add else self.controller.remove_axis
        self._call(lambda: action(self.spin_id.value()))
        self.refresh()

    def selected_ids(self):
        return [
            i
            for i, row in self._rows.items()
            if self.table.item(row, 0).checkState() == Qt.CheckState.Checked
        ]

    def _excite(self):
        ids = self.selected_ids()
        if not ids:
            raise ValueError("请勾选至少一个轴")
        cfg = SignalConfig(
            self.combo_wave.currentData(),
            self.amplitude.value(),
            self.offset.value(),
            self.frequency.value(),
            end_frequency_hz=self.end_frequency.value(),
            duration_s=self.duration.value(),
            logarithmic=self.chirp_method.currentIndex() == 1,
        )
        self.controller.start_excitation(ControlMode.POSITION, cfg, ids)

    def _scan(self):
        if self._scan_thread and self._scan_thread.is_alive():
            return
        try:
            candidates = [int(v.strip()) for v in self.scan_ids.text().split(",") if v.strip()]
        except ValueError:
            self.status.setText("候选 ID 请用逗号分隔整数")
            return
        self.btn_scan.setEnabled(False)
        self.status.setText(f"正在扫描总线候选节点 {candidates} ...")

        def work():
            try:
                self.scan_completed.emit(self.controller.scan_bus(candidates))
            except Exception as exc:
                self.scan_completed.emit(str(exc))

        self._scan_thread = threading.Thread(target=work, name="总线扫描", daemon=True)
        self._scan_thread.start()

    def _scan_finished(self, result):
        self.btn_scan.setEnabled(True)
        if isinstance(result, list):
            for device in result:
                self.controller.add_axis(device)
            self.status.setText(f"扫描完成，有应答 ID：{result}")
            self.refresh()
        else:
            self.status.setText(str(result))

    def _export(self):
        path, _ = QFileDialog.getSaveFileName(self, "导出多轴波形", "多轴波形.csv", "CSV (*.csv)")
        if path:
            buffers = self.controller.get_axis_buffers()
            with self.controller.state_lock:
                names = [c.name for c in self.controller.param_manager.channels]
            export_multi_axis_csv(path, {i: buffers[i] for i in self.selected_ids()}, names)
            self.status.setText("已导出：" + path)

    def _rebuild(self, ids):
        self.table.blockSignals(True)
        self.table.setRowCount(len(ids))
        self._rows.clear()
        self.plot.clear()
        self._curves.clear()

        with self.controller.state_lock:
            enabled_map = {
                d: (self.controller.axes[d].enabled if d in self.controller.axes else True)
                for d in ids
            }
        float_pos = self.controller.protocol.capabilities.supports_float_position

        for row, device in enumerate(ids):
            color = MULTI_AXIS_COLORS[row % len(MULTI_AXIS_COLORS)]
            self._rows[device] = row

            checkbox = QTableWidgetItem(str(device))
            checkbox.setFlags(Qt.ItemFlag.ItemIsEnabled | Qt.ItemFlag.ItemIsUserCheckable)
            checkbox.setCheckState(
                Qt.CheckState.Checked if enabled_map.get(device, True) else Qt.CheckState.Unchecked
            )
            checkbox.setFont(self._mono_font)
            checkbox.setForeground(QBrush(QColor(color)))
            self.table.setItem(row, 0, checkbox)

            for col in range(1, 7):
                item = QTableWidgetItem("--")
                item.setFlags(Qt.ItemFlag.ItemIsEnabled)
                item.setFont(self._mono_font)
                align = (
                    Qt.AlignmentFlag.AlignCenter
                    if col in (1, 2)
                    else (Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
                )
                item.setTextAlignment(align)
                self.table.setItem(row, col, item)

            target = QDoubleSpinBox()
            target.setDecimals(3 if float_pos else 0)
            target.setRange(-32768, 32767)
            self.table.setCellWidget(row, 7, target)

            for col, text, obj_name, action in (
                (8, "下发", "primaryBtn", lambda i=device, w=target: self.controller.set_multi_targets({i: w.value()})),
                (9, "停机", "warnBtn", lambda i=device: self.controller.stop_axis(i)),
                (10, "精调", "", lambda i=device: self.focus_requested.emit(i)),
            ):
                button = QPushButton(text)
                if obj_name:
                    button.setObjectName(obj_name)
                button.clicked.connect(lambda checked=False, fn=action: self._call(fn))
                self.table.setCellWidget(row, col, button)

            self._curves[device] = self.plot.plot(
                name=f"ID {device}",
                pen=pg.mkPen(color=color, width=1.9),
                autoDownsample=True,
                clipToView=True,
            )
        self.table.blockSignals(False)

    def _checked(self, item):
        if item.column() == 0:
            self.controller.set_axis_enabled(
                int(item.text()), item.checkState() == Qt.CheckState.Checked
            )

    def refresh(self):
        ids = self.controller.get_active_ids()
        if list(self._rows) != ids:
            self._rebuild(ids)
        snapshots = self.controller.get_snapshots()
        for device, row in self._rows.items():
            snap = snapshots.get(device)
            if snap is None:
                continue
            channels = snap.latest_channels
            online_item = self.table.item(row, 1)
            if snap.online:
                online_item.setText("● 有应答")
                online_item.setForeground(QBrush(QColor("#34D399")))
            else:
                online_item.setText("○ 无应答")
                online_item.setForeground(QBrush(QColor("#64748B")))

            fault_item = self.table.item(row, 2)
            if snap.fault:
                fault_item.setText(f"0x{snap.fault:02X}")
                fault_item.setForeground(QBrush(QColor("#FCA5A5")))
                fault_item.setBackground(QBrush(QColor("#451218")))
            else:
                fault_item.setText("OK")
                fault_item.setForeground(QBrush(QColor("#34D399")))
                fault_item.setBackground(QBrush())

            for col_offset, ch_idx in enumerate((5, 6, 4, 1), 3):
                val = channels[ch_idx] if ch_idx < len(channels) else float("nan")
                self.table.item(row, col_offset).setText(
                    f"{val:.3f}" if math.isfinite(val) else "--"
                )

        arrays = self.controller.get_comparison_data(
            self.dimension.currentData(), self.selected_ids()
        )
        for device, curve in self._curves.items():
            if device in arrays:
                ts, vals = arrays[device]
                curve.setData(ts, vals, connect="finite")
            curve.setVisible(device in arrays)
