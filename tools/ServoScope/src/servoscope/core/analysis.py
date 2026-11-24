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
    t = np.asarray(timestamps_s, dtype=np.float64)
    y = np.asarray(signal, dtype=np.float64)
    if t.size < 10 or y.size != t.size:
        raise ValueError("Need at least 10 matching timestamp and signal samples")

    # Estimate baseline from first 10% and steady state from last 15%
    n = y.size
    n_init = max(3, int(n * 0.10))
    n_final = max(3, int(n * 0.15))

    if reference is not None and reference.size == n:
        ref = np.asarray(reference, dtype=np.float64)
        diff_ref = np.abs(np.diff(ref))
        step_idx = int(np.argmax(diff_ref)) if diff_ref.max() > 1e-6 else 0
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

    amp = y_ss - y0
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
    t = np.asarray(timestamps_s, dtype=np.float64)
    y = np.asarray(signal, dtype=np.float64)
    if t.size < 16 or y.size != t.size:
        raise ValueError("Need at least 16 samples to compute FFT")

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
