from __future__ import annotations

from dataclasses import dataclass
import numpy as np


@dataclass
class StepMetrics:
    t_step_s: float
    initial_value: float
    final_value: float
    step_amplitude: float
    peak_value: float
    overshoot_pct: float
    rise_time_s: float | None
    settling_time_s: float | None
    steady_state_error: float | None


@dataclass
class FFTResult:
    freqs_hz: np.ndarray
    magnitude: np.ndarray
    magnitude_db: np.ndarray
    sample_rate_hz: float
    peak_freq_hz: float
    peak_magnitude: float


def analyze_step_response(
    timestamps_s: np.ndarray,
    signal: np.ndarray,
    reference: np.ndarray | None = None,
    settling_band: float = 0.02,
) -> StepMetrics:
    """Analyze a step response waveform inside the given window.

    Automatically detects the step edge (using `reference` if provided, otherwise signal derivative),
    then computes 10%->90% rise time, overshoot %, and ±2% settling time.
    """
    arrays = [timestamps_s, signal] + ([reference] if reference is not None else [])
    cleaned = _finite_series(*arrays, minimum=10)
    t, y = cleaned[:2]
    reference = cleaned[2] if reference is not None else None

    # Estimate baseline from first 10% and steady state from last 15%
    n = y.size
    n_init = max(3, int(n * 0.10))
    n_final = max(3, int(n * 0.15))

    if reference is not None and reference.size == n:
        ref = np.asarray(reference, dtype=np.float64)
        diff_ref = np.abs(np.diff(ref))
        step_idx = int(np.argmax(diff_ref)) + 1 if diff_ref.max() > 1e-6 else 0
        y0 = float(np.median(y[: max(1, step_idx)])) if step_idx >= 2 else float(np.median(y[:n_init]))
        y_ss = float(np.median(y[-n_final:]))
        ref_ss = float(np.median(ref[-n_final:]))
        ss_err: float | None = ref_ss - y_ss
    else:
        y0 = float(np.median(y[:n_init]))
        y_ss = float(np.median(y[-n_final:]))
        # Find where signal first crosses 5% of total step excursion
        delta_est = y_ss - y0
        if abs(delta_est) < 1e-9:
            step_idx = 0
        else:
            progress = (y - y0) / delta_est
            crossed = np.where(progress >= 0.05)[0]
            step_idx = int(max(0, crossed[0] - 1)) if crossed.size > 0 else 0
        ss_err = None

    amp = (ref_ss - y0) if reference is not None else y_ss - y0
    if abs(amp) < 1e-9:
        raise ValueError("No significant step change detected in selected window")

    t_post = t[step_idx:]
    y_post = y[step_idx:]
    t_step = float(t_post[0])

    # Normalize progress from 0 (initial) to 1 (steady state)
    norm = (y_post - y0) / amp

    # Peak & overshoot
    peak_idx = int(np.argmax(norm))
    peak_val = float(y_post[peak_idx])
    overshoot_pct = max(0.0, (float(norm[peak_idx]) - 1.0) * 100.0)

    # Rise time (10% -> 90%)
    idx10 = np.where(norm >= 0.10)[0]
    idx90 = np.where(norm >= 0.90)[0]
    if idx10.size > 0 and idx90.size > 0 and idx90[0] >= idx10[0]:
        rise_time: float | None = float(t_post[idx90[0]] - t_post[idx10[0]])
    else:
        rise_time = None

    # Settling time (last time signal leaves ±settling_band around 1.0)
    outside = np.where(np.abs(norm - 1.0) > settling_band)[0]
    if outside.size == 0:
        settling_time: float | None = 0.0
    elif outside[-1] + 1 < t_post.size:
        settling_time = float(t_post[outside[-1] + 1] - t_step)
    else:
        settling_time = None

    return StepMetrics(
        t_step_s=t_step,
        initial_value=y0,
        final_value=y_ss,
        step_amplitude=amp,
        peak_value=peak_val,
        overshoot_pct=overshoot_pct,
        rise_time_s=rise_time,
        settling_time_s=settling_time,
        steady_state_error=ss_err,
    )


def compute_fft(timestamps_s: np.ndarray, signal: np.ndarray) -> FFTResult:
    """Compute single-sided Hann-windowed FFT amplitude spectrum."""
    t, y = _finite_series(timestamps_s, signal, minimum=16)
    # 原生回复采样不等间隔；先在有效时间范围内重采样，避免把丢样误认成高频。
    uniform = np.linspace(t[0], t[-1], t.size)
    y = np.interp(uniform, t, y)
    t = uniform

    dt_arr = np.diff(t)
    dt = float(np.median(dt_arr[dt_arr > 0])) if np.any(dt_arr > 0) else 1e-3
    fs = 1.0 / dt

    y_ac = y - float(np.mean(y))
    window = np.hanning(y_ac.size)
    win_gain = float(np.sum(window)) / 2.0
    spec = np.fft.rfft(y_ac * window)
    freqs = np.fft.rfftfreq(y_ac.size, d=dt)
    mag = np.abs(spec) / max(win_gain, 1e-12)
    mag_db = 20.0 * np.log10(np.maximum(mag, 1e-12))

    # Ignore DC bin (index 0) when finding dominant frequency
    if mag.size > 1:
        peak_i = 1 + int(np.argmax(mag[1:]))
        peak_f = float(freqs[peak_i])
        peak_m = float(mag[peak_i])
    else:
        peak_f = 0.0
        peak_m = 0.0

    return FFTResult(
        freqs_hz=freqs,
        magnitude=mag,
        magnitude_db=mag_db,
        sample_rate_hz=fs,
        peak_freq_hz=peak_f,
        peak_magnitude=peak_m,
    )


def _finite_series(*arrays, minimum: int = 3) -> tuple[np.ndarray, ...]:
    """联合过滤有限样本，按第一列排序并去重；不制造缺失物理量。"""
    values = tuple(np.asarray(a, dtype=float) for a in arrays)
    if any(v.ndim != 1 or v.size != values[0].size for v in values):
        raise ValueError("输入必须是等长一维数组")
    mask = np.logical_and.reduce([np.isfinite(v) for v in values])
    values = tuple(v[mask] for v in values)
    if not values or values[0].size < minimum:
        raise ValueError(f"有效有限样本不足，至少需要 {minimum} 点；该通道可能未提供")
    order = np.argsort(values[0], kind="stable")
    values = tuple(v[order] for v in values)
    keep = np.r_[True, np.diff(values[0]) > 0]
    values = tuple(v[keep] for v in values)
    if values[0].size < minimum:
        raise ValueError("有效独立采样点不足")
    return values


@dataclass
class TrackingMetrics:
    max_error: float
    rms_error: float
    mean_error: float
    peak_current_a: float | None
    rms_current_a: float | None


def analyze_tracking_error(t, ref, fb, iq=None) -> TrackingMetrics:
    _, r, y = _finite_series(t, ref, fb)
    error = r - y
    peak = rms = None
    if iq is not None:
        raw_t, raw_i = np.asarray(t, dtype=float), np.asarray(iq, dtype=float)
        if raw_t.shape != raw_i.shape:
            raise ValueError("电流与时间戳必须等长")
        current = raw_i[np.isfinite(raw_t) & np.isfinite(raw_i)]
        if current.size:
            peak, rms = float(np.max(np.abs(current))), float(np.sqrt(np.mean(current ** 2)))
    return TrackingMetrics(float(np.max(np.abs(error))), float(np.sqrt(np.mean(error ** 2))),
                           float(np.mean(error)), peak, rms)


@dataclass
class BodePoint:
    frequency_hz: float
    gain: float
    gain_db: float
    phase_deg: float
    reference_amplitude: float
    feedback_amplitude: float


def extract_sine_phasor(t, ref, fb, freq_hz) -> BodePoint:
    t, ref, fb = _finite_series(t, ref, fb, minimum=16)
    if not np.isfinite(freq_hz) or freq_hz <= 0 or (t[-1] - t[0]) * freq_hz < 1:
        raise ValueError("锁相分析至少需要一个完整正频率周期")
    if np.max(np.diff(t)) * freq_hz >= .5:
        raise ValueError("采样间隔不足以分析该频率")
    phase = 2 * np.pi * freq_hz * (t - t[0])
    basis = np.column_stack((np.sin(phase), np.cos(phase), np.ones(t.size), t - np.mean(t)))
    r = np.linalg.lstsq(basis, ref, rcond=None)[0]
    y = np.linalg.lstsq(basis, fb, rcond=None)[0]
    rp, yp = complex(r[0], r[1]), complex(y[0], y[1])
    if abs(rp) < 1e-9:
        raise ValueError("参考正弦幅值为零，无法计算传递函数")
    h = yp / rp
    return BodePoint(float(freq_hz), abs(h), float(20 * np.log10(max(abs(h), 1e-15))),
                     float(np.angle(h, deg=True)), abs(rp), abs(yp))


@dataclass
class BodeSummary:
    points: list[BodePoint]
    bandwidth_hz: float | None
    resonance_frequency_hz: float
    resonance_gain_db: float


def summarize_bode(points: list[BodePoint]) -> BodeSummary:
    if not points:
        raise ValueError("没有有效幅相点")
    points = sorted(points, key=lambda p: p.frequency_hz)
    if any(not np.isfinite(p.gain_db) or p.frequency_hz <= 0 for p in points):
        raise ValueError("幅相点必须有限且频率为正")
    bandwidth = None
    threshold = points[0].gain_db - 3.01029995664
    for a, b in zip(points, points[1:]):
        if a.gain_db > threshold >= b.gain_db:
            fraction = (threshold - a.gain_db) / (b.gain_db - a.gain_db)
            bandwidth = float(np.exp(np.log(a.frequency_hz) + fraction * np.log(b.frequency_hz / a.frequency_hz)))
            break
    peak = max(points, key=lambda p: p.gain_db)
    return BodeSummary(points, bandwidth, peak.frequency_hz, peak.gain_db)


@dataclass
class FrictionFit:
    viscous_current: float
    coulomb_current: float
    offset_current: float
    r_squared: float


def _least_squares(design, values):
    coefficients, _, rank, _ = np.linalg.lstsq(design, values, rcond=None)
    if rank < design.shape[1]:
        raise ValueError("激励不足，无法区分模型系数")
    residual = float(np.sum((values - design @ coefficients) ** 2))
    total = float(np.sum((values - np.mean(values)) ** 2))
    return coefficients, (1 - residual / total if total > 1e-15 else float("nan"))


def fit_friction_model(velocities, currents) -> FrictionFit:
    v, i = np.asarray(velocities, dtype=float), np.asarray(currents, dtype=float)
    if v.ndim != 1 or v.shape != i.shape:
        raise ValueError("速度和电流必须等长")
    mask = np.isfinite(v) & np.isfinite(i) & (np.abs(v) > 1e-6)
    v, i = v[mask], i[mask]
    if v.size < 6 or not (np.any(v < 0) and np.any(v > 0)):
        raise ValueError("摩擦拟合需要正反转的有符号电流与多档速度")
    c, r2 = _least_squares(np.column_stack((v, np.sign(v), np.ones(v.size))), i)
    return FrictionFit(float(c[0]), float(c[1]), float(c[2]), r2)


@dataclass
class InertiaFit:
    j_eq: float
    b_eq: float
    coulomb_current: float
    offset_current: float
    r_squared: float
    units: str


def identify_inertia_and_friction(t, vel, iq, torque_constant: float | None = None) -> InertiaFit:
    t, v, i = _finite_series(t, vel, iq, minimum=20)
    acceleration = np.gradient(v, t, edge_order=2)
    # 去除数值微分端点及近零速静摩擦区。
    mask = np.abs(v) > 1e-4
    mask[:2] = mask[-2:] = False
    c, r2 = _least_squares(np.column_stack((acceleration[mask], v[mask], np.sign(v[mask]),
                                          np.ones(np.count_nonzero(mask)))), i[mask])
    scale = 1. if torque_constant is None else torque_constant
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError("转矩常数必须为正数")
    return InertiaFit(float(c[0] * scale), float(c[1] * scale), float(c[2]), float(c[3]), r2,
                      "J/Kt: A·s²/rad，B/Kt: A·s/rad" if torque_constant is None else "J: kg·m²，B: N·m·s/rad")


@dataclass
class CoggingMap:
    angles_rad: np.ndarray
    currents: np.ndarray
    peak_to_peak: float
    rms: float
    orders: np.ndarray
    magnitude: np.ndarray
    dominant_order: int
    bin_counts: np.ndarray


def analyze_cogging_map(angles_rad, currents, bins=128) -> CoggingMap:
    if type(bins) is not int or bins < 8:
        raise ValueError("转角分箱数至少为 8")
    a, i = np.asarray(angles_rad, dtype=float), np.asarray(currents, dtype=float)
    if a.ndim != 1 or a.shape != i.shape:
        raise ValueError("转角与电流必须等长")
    mask = np.isfinite(a) & np.isfinite(i)
    a, i = a[mask], i[mask]
    if a.size < bins or np.ptp(a) < 2 * np.pi * .95:
        raise ValueError("齿槽分析需要覆盖完整机械周的转角与有符号电流")
    indices = np.floor(np.mod(a, 2 * np.pi) / (2 * np.pi) * bins).astype(int) % bins
    counts = np.bincount(indices, minlength=bins)
    if np.count_nonzero(counts) < bins * .75:
        raise ValueError("机械转角分辨率或覆盖率不足，不能可靠识别空间阶次")
    sums = np.bincount(indices, weights=i, minlength=bins)
    centers = (np.arange(bins) + .5) * 2 * np.pi / bins
    valid = counts > 0
    wave = np.interp(centers, centers[valid], sums[valid] / counts[valid], period=2 * np.pi)
    ripple = wave - np.mean(wave)
    spectrum = np.abs(np.fft.rfft(ripple)) * 2 / bins
    spectrum[-1] /= 2
    orders = np.arange(spectrum.size)
    dominant = int(np.argmax(spectrum[1:]) + 1)
    return CoggingMap(centers, wave, float(np.ptp(wave)), float(np.sqrt(np.mean(ripple ** 2))),
                       orders, spectrum, dominant, counts)
