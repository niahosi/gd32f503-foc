"""用已知解析模型检验量化指标，覆盖缺失数据及不可辨识输入。"""
import numpy as np
import pytest
from servoscope.core.analysis import (analyze_step_response, compute_fft, analyze_tracking_error,
    extract_sine_phasor, summarize_bode, fit_friction_model, identify_inertia_and_friction, analyze_cogging_map)
from servoscope.core.signal_gen import ExcitationGenerator, SignalConfig, WaveformType
from servoscope.core.recorder import export_multi_axis_csv, load_telemetry_csv
from servoscope.core import TelemetryRingBuffer, ParamManager


def test_nan_step_fft_and_tracking():
    t = np.arange(0, 2, .001)
    ref = np.where(t >= .2, 5., 0.)
    fb = np.where(t >= .2, 5 * (1 - np.exp(-(t - .2) / .08)), 0.)
    fb[::29] = np.nan
    t[::43] = np.nan
    step = analyze_step_response(t, fb, ref)
    assert step.rise_time_s == pytest.approx(.08 * np.log(9), abs=.005)
    assert step.settling_time_s == pytest.approx(.08 * np.log(50), abs=.005)
    wave = np.sin(2 * np.pi * 25 * t)
    wave[::17] = np.nan
    fft = compute_fft(t, wave)
    assert fft.peak_freq_hz == pytest.approx(25, abs=.6)
    assert fft.peak_magnitude == pytest.approx(1, abs=.05)
    metrics = analyze_tracking_error([0, 1, 2, 3], [1, 2, 3, np.nan], [0, 0, 0, 0], [1, -2, 3, np.nan])
    assert metrics.max_error == 3
    assert metrics.rms_error == pytest.approx(np.sqrt(14 / 3))
    assert metrics.peak_current_a == 3
    for operation in (lambda: compute_fft(t, t * np.nan), lambda: analyze_step_response(t, t * np.nan)):
        with pytest.raises(ValueError, match="有限样本"):
            operation()


def test_bode_lockin_and_bandwidth():
    points = []
    for frequency in np.geomspace(.1, 100, 50):
        t = np.arange(0, 10 / frequency, 1 / (frequency * 100))
        transfer = 1 / (1 + 1j * frequency / 10)
        ref = 2 * np.sin(2 * np.pi * frequency * t) + 4
        fb = 2 * abs(transfer) * np.sin(2 * np.pi * frequency * t + np.angle(transfer)) - 7
        point = extract_sine_phasor(t, ref, fb, frequency)
        assert point.gain == pytest.approx(abs(transfer), abs=1e-8)
        assert point.phase_deg == pytest.approx(np.angle(transfer, deg=True), abs=1e-8)
        points.append(point)
    summary = summarize_bode(points)
    assert summary.bandwidth_hz == pytest.approx(10, abs=.1)
    assert summary.resonance_frequency_hz == pytest.approx(.1)
    with pytest.raises(ValueError):
        extract_sine_phasor(np.arange(100), np.ones(100), np.ones(100), 1.)


def test_friction_and_inertia_have_correct_units_and_coefficients():
    velocity = np.r_[np.linspace(-30, -1, 100), np.linspace(1, 30, 100)]
    fit = fit_friction_model(velocity, .02 * velocity + .12 * np.sign(velocity) + .03)
    assert fit.viscous_current == pytest.approx(.02)
    assert fit.coulomb_current == pytest.approx(.12)
    assert fit.offset_current == pytest.approx(.03)
    assert fit.r_squared == pytest.approx(1)
    t = np.arange(0, 10, .001)
    velocity = 3 * np.sin(2 * np.pi * .7 * t) + 2 * np.sin(2 * np.pi * 1.3 * t)
    acceleration = np.gradient(velocity, t, edge_order=2)
    current = .004 * acceleration + .02 * velocity + .12 * np.sign(velocity) + .03
    fit = identify_inertia_and_friction(t, velocity, current)
    assert fit.j_eq == pytest.approx(.004)
    assert fit.b_eq == pytest.approx(.02)
    assert fit.coulomb_current == pytest.approx(.12)
    assert fit.r_squared == pytest.approx(1)
    physical = identify_inertia_and_friction(t, velocity, current, torque_constant=.1)
    assert physical.j_eq == pytest.approx(.0004)
    assert "kg" in physical.units
    with pytest.raises(ValueError):
        fit_friction_model(np.ones(100), np.ones(100))
    with pytest.raises(ValueError):
        identify_inertia_and_friction(t, np.ones(len(t)), current)


def test_cogging_order_and_insufficient_angle_resolution():
    angles = np.linspace(0, 8 * np.pi, 8192, endpoint=False)
    current = .8 * np.sin(14 * angles) + .1 * np.cos(angles) + .2
    result = analyze_cogging_map(angles, current)
    assert result.dominant_order == 14
    assert result.magnitude[14] == pytest.approx(.8, abs=.025)
    assert result.rms == pytest.approx(np.sqrt((.8 ** 2 + .1 ** 2) / 2), abs=.02)
    with pytest.raises(ValueError):
        analyze_cogging_map(np.round(angles), current)
    with pytest.raises(ValueError):
        analyze_cogging_map(angles[:20], current[:20])


def test_signal_ramp_and_chirp():
    gen = ExcitationGenerator()
    gen.start(0, SignalConfig(WaveformType.RAMP, amplitude=2, offset=1, frequency_hz=1))
    assert [gen.evaluate(t) for t in (0, .25, .5, .75, 1)] == [-1, 1, 3, 1, -1]
    gen.start(0, SignalConfig(WaveformType.CHIRP, amplitude=1, frequency_hz=1, end_frequency_hz=3, duration_s=2))
    assert gen.evaluate(.5) == pytest.approx(np.sin(2 * np.pi * (.5 + .5 * .5 ** 2)))
    gen.start(0, SignalConfig(WaveformType.CHIRP, frequency_hz=1, end_frequency_hz=4, duration_s=2, logarithmic=True))
    expected = 20 * np.sin(2 * np.pi * 2 / np.log(4) * (4 ** .25 - 1))
    assert gen.evaluate(.5) == pytest.approx(expected)
    assert gen.evaluate(2) == 0 and not gen.active
    with pytest.raises(ValueError):
        gen.start(0, SignalConfig(frequency_hz=0))


def test_multi_csv_keeps_unsampled_cells_nan_and_c11_header(tmp_path):
    a, b = TelemetryRingBuffer(2), TelemetryRingBuffer(2)
    a.append(0, [1, 2]); a.append(1, [3, 4]); b.append(.5, [5, float("nan")])
    path = tmp_path / "多轴.csv"
    assert export_multi_axis_csv(path, {3: a, 7: b}, ["位置", "电流"]) == 3
    t, data, names = load_telemetry_csv(path)
    assert list(t) == [0, .5, 1]
    assert names == ["ID3_位置", "ID3_电流", "ID7_位置", "ID7_电流"]
    assert np.isnan(data[0, 1]) and data[2, 1] == 5
    assert np.isnan(data[3]).all()
    pm = ParamManager()
    header = tmp_path / "参数.h"
    pm.export_c_header(header)
    text = header.read_text(encoding="utf-8")
    assert "#pragma once" in text and "#define SERVO_" in text
    assert ".0f)" in text
