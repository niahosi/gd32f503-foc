"""真实后台模型端到端验证测试台与安全退出。"""
import time
import numpy as np
import pytest
from servoscope.core import ServoController
from servoscope.core.servo_tests import (ServoTestRunner, StepTestConfig, EnduranceConfig,
    BodeTestConfig, IdentificationConfig, SafetyLimits)
from test_多轴调度 import wait_until


@pytest.fixture
def simulator():
    controller = ServoController()
    controller.connect_mock(telemetry_hz=500, add_noise=False)
    wait_until(lambda: controller.ring_buffer.size >= 20)
    yield controller
    controller.disconnect()


def test_step_and_endurance_end_to_end_and_report(simulator, tmp_path):
    progress = []
    runner = ServoTestRunner(simulator, lambda p, text: progress.append((p, text)))
    step = runner.run_step(StepTestConfig(amplitude=1, settle_s=.15, duration_s=.8,
                                         max_steady_error=.05, max_settling_s=.8))
    assert step.passed, step.status
    metrics = step.axes[3]["step"]
    assert metrics["rise_time_s"] > 0 and metrics["settling_time_s"] > 0
    endurance = runner.run_endurance(EnduranceConfig(point_a=0, point_b=1, cycles=2,
                                                    dwell_s=.5, endpoint_tolerance=.05))
    assert endurance.passed, endurance.status
    assert len(endurance.axes[3]["records"]) == 4
    assert set(endurance.axes[3]["repeatability"]) == {"A", "B"}
    assert progress[-1][0] == 1.
    runner.export_markdown_report(tmp_path / "报告.md")
    text = (tmp_path / "报告.md").read_text(encoding="utf-8")
    assert "PASS" in text and "rise_time_s" in text and "repeatability" in text
    wait_until(lambda: simulator.get_snapshot().state.name == "IDLE")


def test_cancel_and_external_estop_stop_future_commands(simulator):
    runner = ServoTestRunner(simulator)
    runner.start("endurance", EnduranceConfig(cycles=100, dwell_s=.5))
    wait_until(lambda: simulator.get_snapshot().state.name == "CLOSED_LOOP")
    runner.cancel()
    assert runner.join(1)
    assert not runner.result.passed and "取消" in runner.result.status
    runner.start("step", StepTestConfig(duration_s=5))
    time.sleep(.03)
    simulator.estop()
    assert runner.join(1)
    assert not runner.result.passed
    time.sleep(.03)
    assert simulator.get_snapshot().state.name == "IDLE"


@pytest.mark.parametrize("limits,message", [(SafetyLimits(peak_current_a=.001), "电流越限"),
                                           (SafetyLimits(tracking_error=.01), "跟踪误差越限")])
def test_safety_limits_estop(simulator, limits, message):
    runner = ServoTestRunner(simulator)
    result = runner.run_step(StepTestConfig(amplitude=2, settle_s=.05, duration_s=.5, safety=limits))
    assert not result.passed and message in result.status
    wait_until(lambda: simulator.get_snapshot().state.name == "IDLE")


def test_capabilities_fail_before_sending_motion():
    controller = ServoController()
    controller.connect_mock(active_ids=[3, 7], native=True, add_noise=False)
    try:
        wait_until(lambda: controller.get_snapshot(3).online)
        runner = ServoTestRunner(controller)
        start = len(controller.transport.requests)
        result = runner.run_bode(BodeTestConfig())
        assert not result.passed and "请补充协议或切 Mock 模式" in result.status
        assert not any(f[4] == 0x32 for f in controller.transport.requests[start:])
        with pytest.raises(ValueError, match="有符号"):
            runner.analyze_recent("inertia")
    finally:
        controller.disconnect()


def test_offline_analysis_does_not_move_motor(simulator):
    t = np.arange(0, 5, .002)
    v = np.sin(4 * t) * 5 + np.sin(7 * t)
    iq = .02 * v + .004 * np.gradient(v, t, edge_order=2) + .1 * np.sign(v)
    data = np.zeros((8, t.size))
    data[4], data[1] = v, iq
    runner = ServoTestRunner(simulator)
    result = runner.analyze_recent("inertia", datasets={3: (t, data)})
    assert result.axes[3]["j_eq"] == pytest.approx(.004)
    assert simulator.get_snapshot().state.name == "IDLE"


def test_bode_runs_and_uses_actual_feedback(simulator):
    runner = ServoTestRunner(simulator)
    result = runner.run_bode(BodeTestConfig(frequencies_hz=[5.], amplitude=2,
                                           settle_cycles=1, measure_cycles=2))
    assert result.passed, result.status
    point = result.axes[3]["points"][0]
    assert point["frequency_hz"] == 5
    assert np.isfinite(point["gain_db"]) and np.isfinite(point["phase_deg"])


def test_multi_axis_step_and_telemetry_loss():
    controller = ServoController()
    controller.connect_mock(active_ids=[3, 7, 11, 15, 19], native=True, add_noise=False)
    try:
        wait_until(lambda: all(controller.get_snapshot(i).online for i in controller.get_active_ids()))
        runner = ServoTestRunner(controller)
        result = runner.run_step(StepTestConfig(device_ids=controller.get_active_ids(), amplitude=1,
                                                settle_s=.2, duration_s=.8, max_steady_error=1, max_settling_s=1))
        assert set(result.axes) == {3, 7, 11, 15, 19}, result.status
        runner.start("endurance", EnduranceConfig(device_ids=[3, 7], cycles=100))
        time.sleep(.05)
        controller.transport.set_online(7, False)
        assert runner.join(2)
        assert not runner.result.passed and "遥测掉线" in runner.result.status
        wait_until(lambda: controller.transport.registers[3][0x20] == 0)
    finally:
        controller.disconnect()


def test_live_identification_and_friction_model(simulator):
    runner = ServoTestRunner(simulator)
    inertia = runner.run_identification(IdentificationConfig(kind="inertia", speed=5, duration_s=.8, frequency_hz=2))
    assert inertia.passed, inertia.status
    assert np.isfinite(inertia.axes[3]["j_eq"])
    friction = runner.run_identification(IdentificationConfig(kind="friction", speed=5, duration_s=1.2))
    assert friction.passed, friction.status
    assert np.isfinite(friction.axes[3]["viscous_current"])


@pytest.mark.parametrize('mode,amplitude', [(2, .1), (3, 5.)])
def test_step_can_measure_current_or_velocity_without_position_guard(simulator, mode, amplitude):
    from servoscope.protocol import ControlMode
    runner = ServoTestRunner(simulator)
    result = runner.run_step(StepTestConfig(mode=ControlMode(mode), amplitude=amplitude,
        settle_s=.1, duration_s=.6, max_steady_error=.2, max_settling_s=.6,
        safety=SafetyLimits(tracking_error=10.)))
    assert result.axes and 'step' in result.axes[3], result.status
    assert result.axes[3]['step']['rise_time_s'] is not None
