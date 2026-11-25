from __future__ import annotations

from PySide6.QtCore import Qt
from PySide6.QtGui import QBrush, QColor, QFont
from PySide6.QtWidgets import (
    QFileDialog,
    QHBoxLayout,
    QHeaderView,
    QLineEdit,
    QLabel,
    QMessageBox,
    QPushButton,
    QTreeWidget,
    QTreeWidgetItem,
    QVBoxLayout,
    QWidget,
)

from servoscope.core import ParamMeta, ServoController
from servoscope.protocol import ParamResponse


class ParamPanel(QWidget):
    """Metadata-driven grouped parameter tree with live search, dirty highlight & C/JSON export."""

    COL_NAME = 0
    COL_VALUE = 1
    COL_UNIT = 2
    COL_ID = 3
    COL_SOURCE = 4

    def __init__(self, controller: ServoController, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.controller = controller
        self._items_by_id: dict[int, QTreeWidgetItem] = {}
        self._updating_ui = False
        self._build_ui()
        self.populate_tree()

    def _build_ui(self) -> None:
        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(6)

        row_top = QHBoxLayout()
        row_top.setSpacing(5)
        btn_read = self.btn_read = QPushButton("读取全部")
        btn_read.clicked.connect(self.controller.read_all_params)

        btn_write = QPushButton("写入修改")
        btn_write.setObjectName("primaryBtn")
        btn_write.clicked.connect(self._write_modified)

        btn_flash = self.btn_flash = QPushButton("存 Flash")
        btn_flash.setObjectName("successBtn")
        btn_flash.setToolTip("保存三环增益到 Flash")
        btn_flash.clicked.connect(self.controller.save_flash)

        row_top.addWidget(btn_read)
        row_top.addWidget(btn_write)
        row_top.addWidget(btn_flash)
        layout.addLayout(row_top)

        self.edit_filter = QLineEdit()
        self.edit_filter.setPlaceholderText("筛选参数名 / 英文名 / 寄存器地址 (如 pos_kp 或 0x41)...")
        self.edit_filter.setClearButtonEnabled(True)
        self.edit_filter.textChanged.connect(self._apply_filter)
        layout.addWidget(self.edit_filter)

        self.source_note = QLabel(self.controller.data_origin_description)
        self.source_note.setWordWrap(True)
        self.source_note.setStyleSheet("color: #FBBF24;")
        layout.addWidget(self.source_note)
        self.tree = QTreeWidget()
        self.tree.setColumnCount(5)
        self.tree.setHeaderLabels(["参数名称", "数值", "单位", "地址", "数值来源"])
        self.tree.setAlternatingRowColors(True)
        self.tree.setIndentation(14)
        header = self.tree.header()
        header.setSectionResizeMode(self.COL_NAME, QHeaderView.ResizeMode.Stretch)
        header.setSectionResizeMode(self.COL_VALUE, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(self.COL_UNIT, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(self.COL_ID, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(self.COL_SOURCE, QHeaderView.ResizeMode.ResizeToContents)
        self.tree.itemChanged.connect(self._on_item_changed)
        layout.addWidget(self.tree, 1)

        row_io = QHBoxLayout()
        row_io.setSpacing(5)
        btn_import = QPushButton("导入 JSON")
        btn_import.clicked.connect(self._import_json)
        btn_export = QPushButton("导出 JSON")
        btn_export.clicked.connect(self._export_json)
        btn_header = QPushButton("导出 C 头文件")
        btn_header.clicked.connect(self._export_header)
        row_io.addWidget(btn_import)
        row_io.addWidget(btn_export)
        row_io.addWidget(btn_header)
        layout.addLayout(row_io)

    def populate_tree(self) -> None:
        self._updating_ui = True
        self.tree.clear()
        self._items_by_id.clear()

        bold_font = QFont()
        bold_font.setBold(True)
        mono_font = QFont("Consolas", 10)

        with self.controller.state_lock:
            grouped = self.controller.param_manager.groups()

        for group_name, metas in grouped.items():
            grp_item = QTreeWidgetItem(self.tree, [{"Motor": "电机参数", "CurrentLoop": "电流环", "VelocityLoop": "速度环", "PositionLoop": "位置环", "Limits": "运行限制", "Encoder": "编码器", "Protection": "保护参数"}.get(group_name, group_name), "", "", "", ""])
            grp_item.setFont(0, bold_font)
            grp_item.setForeground(0, QBrush(QColor("#38BDF8")))
            grp_item.setFlags(grp_item.flags() & ~Qt.ItemFlag.ItemIsEditable)

            for meta in metas:
                item = QTreeWidgetItem(
                    grp_item,
                    [
                        meta.label.replace(" (Pole Pairs)", ""),
                        self._format_value(meta),
                        meta.unit,
                        f"0x{meta.param_id:02X}",
                        self._source_text(meta),
                    ],
                )
                item.setData(self.COL_ID, Qt.ItemDataRole.UserRole, meta.param_id)
                item.setData(
                    self.COL_NAME,
                    Qt.ItemDataRole.UserRole,
                    f"{meta.label} {meta.name} 0x{meta.param_id:02X} {meta.param_id}".lower(),
                )
                item.setFont(self.COL_VALUE, mono_font)
                item.setFont(self.COL_ID, mono_font)
                item.setTextAlignment(self.COL_VALUE, Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
                item.setTextAlignment(self.COL_ID, Qt.AlignmentFlag.AlignCenter)
                item.setForeground(self.COL_UNIT, QBrush(QColor("#8B98AB")))
                item.setForeground(self.COL_ID, QBrush(QColor("#64748B")))
                item.setToolTip(
                    self.COL_NAME,
                    f"{meta.name} ({meta.dtype})  范围: [{meta.min_val}, {meta.max_val}]  "
                    f"{'可写 (双击数值列修改)' if meta.writable else '只读'}",
                )
                if meta.writable:
                    item.setFlags(item.flags() | Qt.ItemFlag.ItemIsEditable)
                else:
                    item.setForeground(self.COL_NAME, QBrush(QColor("#94A3B8")))
                self._items_by_id[meta.param_id] = item
                self._apply_dirty_style(item, meta)

        self.tree.expandAll()
        self._updating_ui = False
        self._apply_filter(self.edit_filter.text())
        self.refresh_source()

    def _apply_filter(self, keyword: str) -> None:
        q = keyword.strip().lower()
        for i in range(self.tree.topLevelItemCount()):
            grp = self.tree.topLevelItem(i)
            if grp is None:
                continue
            any_visible = False
            for j in range(grp.childCount()):
                child = grp.child(j)
                haystack = str(child.data(self.COL_NAME, Qt.ItemDataRole.UserRole) or "")
                match = (not q) or (q in haystack)
                child.setHidden(not match)
                if match:
                    any_visible = True
            grp.setHidden(not any_visible)

    def _source_text(self, meta):
        if not meta.synced:
            return "待写值" if meta.is_dirty else "未回读"
        if meta.is_dirty:
            return "待写值"
        if self.controller.is_mock:
            return "仿真值"
        return "设备回读" if self.controller.is_connected else "离线缓存"

    def refresh_source(self):
        self.source_note.setText(self.controller.data_origin_description)
        mock = self.controller.is_mock
        self.btn_read.setText("读取模型参数" if mock else "读取设备参数")
        self.btn_flash.setText("仿真内存保存" if mock else "保存外环增益")
        self.btn_flash.setToolTip("仅更新本地模型的内存备份，不写真实Flash，也不是掉电保存" if mock else "仅保存固件支持的位置P、速度PI；不包含电阻、电感、力矩常数辨识")
        with self.controller.state_lock:
            for pid, item in self._items_by_id.items():
                meta = self.controller.param_manager.params.get(pid)
                if meta:
                    item.setText(self.COL_SOURCE, self._source_text(meta))
                    item.setToolTip(self.COL_SOURCE, f"模板默认值：{meta.default:g}。只有成功回读后的值才属于本次会话参数；模型回包仍是仿真。")

    def _format_value(self, meta: ParamMeta) -> str:
        if not meta.synced and not meta.is_dirty:
            return "未读取"
        if meta.dtype in ("int32", "uint32"):
            return str(int(round(meta.edit_value)))
        return f"{meta.edit_value:.6g}"

    def _apply_dirty_style(self, item: QTreeWidgetItem, meta: ParamMeta) -> None:
        item.setText(self.COL_SOURCE, self._source_text(meta))
        if meta.is_dirty:
            item.setBackground(self.COL_VALUE, QBrush(QColor("#3E2C08")))
            item.setForeground(self.COL_VALUE, QBrush(QColor("#FBBF24")))
        else:
            item.setBackground(self.COL_VALUE, QBrush())
            item.setForeground(
                self.COL_VALUE,
                QBrush(QColor("#34D399") if meta.synced else QColor("#E6EDF3")),
            )

    def _on_item_changed(self, item: QTreeWidgetItem, column: int) -> None:
        if self._updating_ui or column != self.COL_VALUE:
            return
        pid = item.data(self.COL_ID, Qt.ItemDataRole.UserRole)
        if pid is None:
            return

        with self.controller.state_lock:
            meta = self.controller.param_manager.params.get(int(pid))
            if meta is None:
                return
            self._updating_ui = True
            try:
                new_val = float(item.text(self.COL_VALUE).strip())
                self.controller.param_manager.set_edit_value(meta.param_id, new_val)
            except ValueError:
                pass
            item.setText(self.COL_VALUE, self._format_value(meta))
            self._apply_dirty_style(item, meta)
            self._updating_ui = False

    def apply_param_responses(self, responses: list[ParamResponse]) -> None:
        if not responses:
            return
        self._updating_ui = True
        with self.controller.state_lock:
            for resp in responses:
                meta = self.controller.param_manager.params.get(resp.param_id)
                item = self._items_by_id.get(resp.param_id)
                if meta is not None and item is not None:
                    item.setText(self.COL_VALUE, self._format_value(meta))
                    self._apply_dirty_style(item, meta)
        self._updating_ui = False

    def _write_modified(self) -> None:
        count = self.controller.write_modified_params()
        if count == 0:
            QMessageBox.information(self, "参数写入", "当前没有未下发的修改项。")

    def _export_json(self) -> None:
        path, _ = QFileDialog.getSaveFileName(
            self, "导出参数 JSON", "servo_params.json", "参数文件 (*.json)"
        )
        if not path:
            return
        with self.controller.state_lock:
            self.controller.param_manager.export_json(path)
        QMessageBox.information(self, "导出成功", f"参数已保存至:\n{path}")

    def _import_json(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self, "导入参数 JSON", "", "参数文件 (*.json)"
        )
        if not path:
            return
        try:
            with self.controller.state_lock:
                n = self.controller.param_manager.import_json(path)
                self._updating_ui = True
                for pid, item in self._items_by_id.items():
                    meta = self.controller.param_manager.params[pid]
                    item.setText(self.COL_VALUE, self._format_value(meta))
                    self._apply_dirty_style(item, meta)
                self._updating_ui = False
            QMessageBox.information(
                self, "导入完成", f"已加载 {n} 个参数到待下发缓存，点击“写入修改”即可同步至驱动器。"
            )
        except Exception as exc:
            QMessageBox.warning(self, "导入失败", str(exc))

    def _export_header(self) -> None:
        path, _ = QFileDialog.getSaveFileName(
            self, "导出参数头文件", "伺服参数.h", "C 头文件 (*.h)"
        )
        if path:
            try:
                with self.controller.state_lock:
                    self.controller.param_manager.export_c_header(path)
                QMessageBox.information(self, "导出成功", f"C11 头文件已保存至:\n{path}")
            except Exception as exc:
                QMessageBox.warning(self, "导出失败", str(exc))
