from __future__ import annotations

from PySide6.QtCore import Qt
from PySide6.QtGui import QBrush, QColor, QFont
from PySide6.QtWidgets import (
    QFileDialog,
    QHBoxLayout,
    QHeaderView,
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
    """Metadata-driven grouped parameter tree table with dirty highlight & JSON import/export."""

    COL_NAME = 0
    COL_VALUE = 1
    COL_UNIT = 2
    COL_ID = 3

    def __init__(self, controller: ServoController, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.controller = controller
        self._items_by_id: dict[int, QTreeWidgetItem] = {}
        self._updating_ui = False
        self._build_ui()
        self.populate_tree()

    def _build_ui(self) -> None:
        layout = QVBoxLayout(self)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(6)

        row_top = QHBoxLayout()
        btn_read = QPushButton("读取全部")
        btn_read.clicked.connect(self.controller.read_all_params)

        btn_write = QPushButton("写入修改项")
        btn_write.setObjectName("primaryBtn")
        btn_write.clicked.connect(self._write_modified)

        btn_flash = QPushButton("保存三环增益到 Flash")
        btn_flash.setObjectName("successBtn")
        btn_flash.clicked.connect(self.controller.save_flash)

        row_top.addWidget(btn_read)
        row_top.addWidget(btn_write)
        row_top.addWidget(btn_flash)
        layout.addLayout(row_top)

        self.tree = QTreeWidget()
        self.tree.setColumnCount(4)
        self.tree.setHeaderLabels(["参数名称", "值（双击修改）", "单位", "ID"])
        self.tree.setAlternatingRowColors(True)
        header = self.tree.header()
        header.setSectionResizeMode(self.COL_NAME, QHeaderView.ResizeMode.Stretch)
        header.setSectionResizeMode(self.COL_VALUE, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(self.COL_UNIT, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(self.COL_ID, QHeaderView.ResizeMode.ResizeToContents)
        self.tree.itemChanged.connect(self._on_item_changed)
        layout.addWidget(self.tree, 1)

        row_io = QHBoxLayout()
        btn_import = QPushButton("导入 JSON 配置")
        btn_import.clicked.connect(self._import_json)
        btn_export = QPushButton("导出 JSON 配置")
        btn_export.clicked.connect(self._export_json)
        row_io.addWidget(btn_import)
        row_io.addWidget(btn_export)
        layout.addLayout(row_io)

    def populate_tree(self) -> None:
        self._updating_ui = True
        self.tree.clear()
        self._items_by_id.clear()

        bold_font = QFont()
        bold_font.setBold(True)

        for group_name, metas in self.controller.param_manager.groups().items():
            grp_item = QTreeWidgetItem(self.tree, [group_name, "", "", ""])
            grp_item.setFont(0, bold_font)
            grp_item.setForeground(0, QBrush(QColor("#58A6FF")))
            grp_item.setFlags(grp_item.flags() & ~Qt.ItemFlag.ItemIsEditable)

            for meta in metas:
                item = QTreeWidgetItem(
                    grp_item,
                    [
                        meta.label,
                        self._format_value(meta),
                        meta.unit,
                        f"0x{meta.param_id:02X}",
                    ],
                )
                item.setData(self.COL_ID, Qt.ItemDataRole.UserRole, meta.param_id)
                item.setToolTip(
                    self.COL_NAME,
                    f"{meta.name} ({meta.dtype}) Range: [{meta.min_val}, {meta.max_val}]",
                )
                if meta.writable:
                    item.setFlags(item.flags() | Qt.ItemFlag.ItemIsEditable)
                self._items_by_id[meta.param_id] = item
                self._apply_dirty_style(item, meta)

        self.tree.expandAll()
        self._updating_ui = False

    def _format_value(self, meta: ParamMeta) -> str:
        if meta.dtype in ("int32", "uint32"):
            return str(int(round(meta.edit_value)))
        return f"{meta.edit_value:.6g}"

    def _apply_dirty_style(self, item: QTreeWidgetItem, meta: ParamMeta) -> None:
        if meta.is_dirty:
            item.setBackground(self.COL_VALUE, QBrush(QColor("#4A3500")))
            item.setForeground(self.COL_VALUE, QBrush(QColor("#FBBF24")))
        else:
            item.setBackground(self.COL_VALUE, QBrush())
            item.setForeground(
                self.COL_VALUE,
                QBrush(QColor("#3FB950") if meta.synced else QColor("#E6EDF3")),
            )

    def _on_item_changed(self, item: QTreeWidgetItem, column: int) -> None:
        if self._updating_ui or column != self.COL_VALUE:
            return
        pid = item.data(self.COL_ID, Qt.ItemDataRole.UserRole)
        if pid is None:
            return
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
            self, "导出参数 JSON", "servo_params.json", "JSON Files (*.json)"
        )
        if not path:
            return
        self.controller.param_manager.export_json(path)
        QMessageBox.information(self, "导出成功", f"参数已保存至:\n{path}")

    def _import_json(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self, "导入参数 JSON", "", "JSON Files (*.json)"
        )
        if not path:
            return
        try:
            n = self.controller.param_manager.import_json(path)
            self._updating_ui = True
            for pid, item in self._items_by_id.items():
                meta = self.controller.param_manager.params[pid]
                item.setText(self.COL_VALUE, self._format_value(meta))
                self._apply_dirty_style(item, meta)
            self._updating_ui = False
            QMessageBox.information(
                self, "导入完成", f"已加载 {n} 个参数到待下发缓存，点击“写入修改项”即可同步至驱动器。"
            )
        except Exception as exc:
            QMessageBox.warning(self, "导入失败", str(exc))
