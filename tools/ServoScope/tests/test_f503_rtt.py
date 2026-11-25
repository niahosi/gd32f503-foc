"""F503 RTT 实际固件协议、单轴默认范围和三环测试能力。"""
from pathlib import Path
import subprocess
import shutil
import math
import pytest
from servoscope.protocol.f503_rtt import F503RttProtocol
from servoscope.protocol import ControlMode, SystemCommand, ParamResponse, TelemetryFrame, AckFrame


def test_declares_only_real_capabilities():
    protocol = F503RttProtocol()
    assert protocol.capabilities.supports_signed_iq
    assert protocol.capabilities.supports_float_position
    assert not protocol.capabilities.supports_trigger_scope
    assert not protocol.capabilities.supports_param_id
    assert protocol.encode_heartbeat()[2] == 4
    for mode, value in ((ControlMode.OPEN_LOOP_VOLTAGE, .1), (ControlMode.TORQUE_IQ, 1.1), (ControlMode.VELOCITY, 1801)):
        with pytest.raises(ValueError): protocol.encode_control_target(mode, value)


def test_actual_firmware_wire_format(tmp_path):
    root = Path(__file__).resolve().parents[3]
    fw = root / 'firmware'
    if not shutil.which('g++') or not (fw / 'app/debug/debug_link.cpp').exists():
        pytest.skip('需要工程固件源码和宿主C++编译器')
    binary = tmp_path / 'rtt_bridge'
    includes = [fw / 'common', fw / 'app/main', fw / 'app/config', fw / 'app/motor', fw / 'app/comm', fw / 'app/debug']
    sources = [
        fw / 'app/motor/axis.cpp',
        fw / 'app/motor/controller.cpp',
        fw / 'app/motor/encoder.cpp',
        fw / 'app/motor/current_sense.cpp',
        fw / 'app/motor/foc.cpp',
        fw / 'app/motor/rotor_calibration.cpp',
        fw / 'app/motor/trapezoid_trajectory.cpp',
        fw / 'app/main/device_config.cpp',
        fw / 'app/debug/debug_link.cpp',
    ]
    subprocess.run(['g++', '-std=c++17', '-O1', *[f'-I{inc}' for inc in includes],
                    str(Path(__file__).with_name('RTT固件桥接.cpp')),
                    *[str(src) for src in sources],
                    str(root/'tests/支持/Flash模拟.cpp'), str(fw/'bsp/gd32f503/identity.c'),
                    '-o', str(binary)], check=True)
    p=F503RttProtocol()
    requests=[p.encode_param_read(0x16), p.encode_param_write(0x41,.004),
              p.encode_control_target(ControlMode.VELOCITY,12.5), p.encode_heartbeat()]
    run=subprocess.run([str(binary)], input=''.join(r.hex()+'\n' for r in requests)+'tick\n', text=True, capture_output=True, check=True)
    events=p.feed(bytes.fromhex(''.join(run.stdout.splitlines())))
    assert any(isinstance(e,ParamResponse) and e.param_id==0x16 and e.value==99 for e in events)
    assert any(isinstance(e,ParamResponse) and e.is_write_ack and e.ok for e in events)
    assert any(isinstance(e,AckFrame) and e.cmd_id==1 and e.status==0 for e in events)
    frame=next(e for e in events if isinstance(e,TelemetryFrame))
    assert frame.timestamp_s==pytest.approx(.001)
    assert frame.channels[0]==pytest.approx(.2) and frame.channels[1]==pytest.approx(-.1)
    assert len(frame.channels)==16
    assert frame.vbus==12 and math.isnan(frame.temperature_c)


def test_single_axis_selection_and_rtt_capabilities():
    from PySide6.QtWidgets import QApplication
    from servoscope.ui.main_window import MainWindow
    app=QApplication.instance() or QApplication([])
    window=MainWindow()
    try:
        window.multi_axis_panel._preset([3,7,11,15,19])
        window.controller.set_focused_axis(11)
        assert window.servo_test_panel._test_ids()==[11]
        window.servo_test_panel.chk_group_test.setChecked(True)
        assert len(window.servo_test_panel._test_ids())==5
        window.multi_axis_panel._preset([99])
        window.combo_proto.setCurrentIndex(window.combo_proto.findData('f503_rtt'))
        assert window.control_panel.combo_mode.count()==4
        assert window.control_panel.btn_calib.isEnabled()
        assert not window.scope_widget.btn_arm.isEnabled()
        assert len(window.controller.param_manager.params)==17
        assert not window.servo_test_panel.chk_group_test.isChecked() or window.servo_test_panel._test_ids()==[99]
    finally:
        window.close();app.removeEventFilter(window);window.deleteLater();app.processEvents()


def test_plot_and_dialog_translation_does_not_rename_protocol_fields():
    from PySide6.QtWidgets import QApplication
    from PySide6.QtCore import QCoreApplication
    from servoscope.ui.中文界面 import install_chinese, translated_result
    app=QApplication.instance() or QApplication([])
    install_chinese(app)
    assert QCoreApplication.translate('ViewBox', 'View All') == '显示全部'
    assert translated_result({'step': {'rise_time_s': .1}}) == {'阶跃指标': {'上升时间_秒': .1}}
