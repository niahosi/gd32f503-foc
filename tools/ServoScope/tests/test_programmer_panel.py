"""验证成功、失败与读操作对量产序号的影响。"""
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtWidgets import QApplication
from servoscope.ui.programmer_panel import ProgrammerPanel


def test_sequence_advances_only_verified_identity():
    app = QApplication.instance() or QApplication([])
    panel = ProgrammerPanel(None)
    panel.slot.setValue(2)
    panel._completed({"result": "失败", "action": "full"})
    assert panel.slot.value() == 2
    panel._completed({"result": "读取完成", "action": "read"})
    assert panel.slot.value() == 2
    panel._completed({"result": "成功", "action": "app", "identity": {"id": 7}})
    assert panel.slot.value() == 2
    panel._completed({"result": "成功", "action": "identity", "identity": {"id": 7}})
    assert panel.slot.value() == 3
    panel.slot.setValue(5)
    panel.board.setText("RH-01")
    panel._completed({"result": "成功", "action": "full", "identity": {"id": 19}})
    assert panel.slot.value() == 1 and panel.board.text() == ""
    panel.deleteLater()
    app.processEvents()
