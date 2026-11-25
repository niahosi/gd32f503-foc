"""参数模板、模型回包与真实通信必须清楚区分。"""
import time
from PySide6.QtWidgets import QApplication
from servoscope.ui.main_window import MainWindow
from servoscope.core import ServoController
from servoscope.core.servo_tests import ServoTestRunner, StepTestConfig


def test_unread_template_is_not_presented_as_current_device_value():
    app = QApplication.instance() or QApplication([])
    window = MainWindow()
    try:
        window.combo_proto.setCurrentIndex(window.combo_proto.findData('f503_rtt'))
        panel = window.param_panel
        assert panel._items_by_id[0x41].text(panel.COL_VALUE) == '未读取'
        assert panel._items_by_id[0x41].text(panel.COL_SOURCE) == '未回读'
        assert '未连接' in window.lbl_data_source.text()
        window._toggle_mock_connect()
        deadline=time.monotonic()+2
        while time.monotonic()<deadline and not window.controller.param_manager.params[1].synced:
            app.processEvents(); time.sleep(.005)
        window._on_ui_tick()
        assert window.controller.data_origin == 'simulation'
        assert window.controller.param_manager.params[1].device_value == 7
        assert panel._items_by_id[1].text(panel.COL_SOURCE) == '仿真值'
        assert '非实机' in window.lbl_data_source.text()
        assert panel.btn_flash.text() == '仿真内存保存'
        assert '非实机' in window.btn_mock.text() or window.btn_mock.text() == '停止模型演示'
    finally:
        window.close(); app.removeEventFilter(window); window.deleteLater(); app.processEvents()


def test_simulation_report_cannot_be_mistaken_for_motor_measurement(tmp_path):
    controller=ServoController()
    controller.connect_mock(add_noise=False)
    try:
        runner=ServoTestRunner(controller)
        result=runner.run_step(StepTestConfig(amplitude=0))
        assert result.metadata['data_source']=='simulation'
        assert result.metadata['is_simulation'] is True
        output=tmp_path/'报告.md'
        runner.export_markdown_report(output)
        text=output.read_text(encoding='utf-8')
        assert '非实机测量' in text
        assert '不代表当前F503' in text
    finally:
        controller.disconnect()
