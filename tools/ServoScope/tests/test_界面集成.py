"""四分页绑定、协议能力切换与独立进程冒烟验收。"""
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import json
import subprocess
import sys
from pathlib import Path
from PySide6.QtWidgets import QApplication
from servoscope.ui.main_window import MainWindow


def test_tabs_focus_capabilities_and_preserved_programmer():
    app = QApplication.instance() or QApplication([])
    window = MainWindow()
    try:
        assert window.main_tabs.count() == 4
        assert window.main_tabs.widget(3) is window.programmer_panel
        assert window.controller.device_id == 99
        assert window.combo_device_id.isEditable()
        assert window.control_panel.combo_mode.count() == 3
        assert window.control_panel.chk_pos_limit.isChecked()
        assert window.controller.clamp_position_target(999.0) == 500.0
        assert window.controller.clamp_position_target(-50.0) == 0.0
        window.multi_axis_panel._preset([3, 7, 11, 15, 19])
        window._sync_focus_selector()
        window._focus_requested(11)
        assert window.controller.focused_id == 11
        assert window.combo_focus.currentData() == 11
        assert window.controller.ring_buffer is window.controller.axes[11].ring_buffer
        window.programmer_panel.identity_programmed.emit(19)
        assert window.spin_device_id.value() == 19 and window.controller.focused_id == 19
        window.multi_axis_panel._preset([99])
        window.combo_proto.setCurrentIndex(window.combo_proto.findData("default_binary"))
        assert window.control_panel.combo_mode.count() == 5
        assert window.scope_widget.btn_arm.isEnabled()
        assert window.control_panel.btn_calib.isEnabled()
        window.combo_proto.setCurrentIndex(window.combo_proto.findData("justfloat"))
        assert window.control_panel.combo_mode.count() == 0
        window.combo_proto.setCurrentIndex(window.combo_proto.findData("g491"))
        assert window.control_panel.combo_mode.count() == 3
        assert window.control_panel.btn_clear_fault.isEnabled()
        assert not window.scope_widget.btn_arm.isEnabled()
        assert len(window.controller.param_manager.params) == 15
    finally:
        window.close()
        app.removeEventFilter(window)
        window.deleteLater()
        app.processEvents()


def test_smoke_in_separate_process(tmp_path):
    output = tmp_path / "冒烟.json"
    env = dict(os.environ, QT_QPA_PLATFORM="offscreen")
    root = Path(__file__).resolve().parents[1]
    env["PYTHONPATH"] = str(root / "src")
    result = subprocess.run([sys.executable, "-m", "servoscope", "--smoke-test", str(output)],
                            cwd=tmp_path, env=env, capture_output=True, text=True, timeout=20)
    assert result.returncode == 0, result.stderr
    info = json.loads(output.read_text())
    assert not info["connected"] and info["default_device_id"] == 99
    assert info["native_modes"] == 3 and info["pos_limit_enabled"] and not info["live_send"]
    assert info["parameters"] == 15 and info["channels"] == 8
    assert info["jlink_panel"] and info["multi_axis_panel"] and info["servo_test_panel"]
    assert len(info["main_tabs"]) == 4
    assert output.with_suffix(".png").is_file()
