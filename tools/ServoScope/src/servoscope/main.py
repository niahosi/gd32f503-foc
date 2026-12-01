from __future__ import annotations

import sys
import json
from pathlib import Path
from PySide6.QtCore import QEvent, QTimer
from PySide6.QtWidgets import QApplication

from servoscope.ui import DARK_STYLESHEET, MainWindow
from servoscope.ui.中文界面 import install_chinese


def main() -> int:
    app = QApplication(sys.argv)
    app.setApplicationName("ServoScope")
    install_chinese(app)
    app.setStyleSheet(DARK_STYLESHEET)

    window = MainWindow()
    window.show()
    # 打包后自动验证界面和配置资源，不连接串口、不发送运动命令。
    if "--smoke-test" in sys.argv:
        output = Path(sys.argv[sys.argv.index("--smoke-test") + 1])
        def finish():
            output.parent.mkdir(parents=True, exist_ok=True)
            window.grab().save(str(output.with_suffix(".png")))
            output.write_text(json.dumps({
                "protocol": window.controller.protocol.name,
                "parameters": len(window.controller.param_manager.params),
                "channels": len(window.controller.param_manager.channels),
                "connected": window.controller.is_connected,
                "mode": int(window.control_panel.current_mode()),
                "native_modes": window.control_panel.combo_mode.count(),
                "pos_limit_enabled": window.control_panel.chk_pos_limit.isChecked(),
                "live_send": window.control_panel.chk_live_send.isChecked(),
                "jlink_panel": (window.main_tabs.count() == 4 and
                    window.main_tabs.widget(3) is window.programmer_panel),
                "main_tabs": [window.main_tabs.tabText(i) for i in range(window.main_tabs.count())],
                "multi_axis_panel": window.main_tabs.widget(1) is window.multi_axis_panel,
                "servo_test_panel": window.main_tabs.widget(2) is window.servo_test_panel,
                "default_device_id": window.spin_device_id.value(),
                "jlink_path": window.programmer_panel.exe.text(),
                "firmware_folder": window.programmer_panel.firmware.text(),
                "broadcast_hand_default": window.control_panel.chk_hand_broadcast.isChecked(),
            }, ensure_ascii=False, indent=2), encoding="utf-8")
            window.close()
        QTimer.singleShot(500, finish)
    result = app.exec()
    # 在 QApplication 释放前销毁窗口，避免图表与新增子窗口在退出时交错析构。
    app.removeEventFilter(window)
    window.deleteLater()
    app.sendPostedEvents(None, QEvent.Type.DeferredDelete)
    return result


if __name__ == "__main__":
    raise SystemExit(main())
