from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum


class WaveformType(str, Enum):
    STEP = "step"
    SQUARE = "square"
    SINE = "sine"
    RAMP = "ramp"
    CHIRP = "chirp"


@dataclass
class SignalConfig:
    waveform: WaveformType = WaveformType.SQUARE
    amplitude: float = 20.0
    offset: float = 0.0
    frequency_hz: float = 0.5
    step_delay_s: float = 0.2
    end_frequency_hz: float = 10.0
    duration_s: float = 10.0
    logarithmic: bool = False


class ExcitationGenerator:
    """Generates Step / Square / Sine setpoints for closed-loop dynamic response testing."""

    def __init__(self) -> None:
        self.config = SignalConfig()
        self.active = False
        self._start_t = 0.0

    def start(self, now_s: float, config: SignalConfig | None = None) -> None:
        if config is not None:
            self.config = config
        cfg = self.config
        if not all(math.isfinite(v) for v in (cfg.amplitude, cfg.offset, cfg.frequency_hz, cfg.end_frequency_hz, cfg.duration_s, cfg.step_delay_s)):
            raise ValueError("激励参数必须有限")
        if cfg.frequency_hz <= 0 or cfg.end_frequency_hz <= 0 or cfg.duration_s <= 0 or cfg.step_delay_s < 0:
            raise ValueError("频率、时长必须为正且阶跃延时不能为负")
        self._start_t = now_s
        self.active = True

    def stop(self) -> None:
        self.active = False

    def evaluate(self, now_s: float) -> float:
        elapsed = max(0.0, now_s - self._start_t)
        cfg = self.config
        if cfg.waveform == WaveformType.STEP:
            return cfg.offset + (cfg.amplitude if elapsed >= cfg.step_delay_s else 0.0)
        if cfg.waveform == WaveformType.SQUARE:
            phase = (elapsed * max(1e-4, cfg.frequency_hz)) % 1.0
            return cfg.offset + (cfg.amplitude if phase < 0.5 else -cfg.amplitude)
        if cfg.waveform == WaveformType.RAMP:
            phase = (elapsed * cfg.frequency_hz) % 1.0
            return cfg.offset + cfg.amplitude * (1 - 4 * abs(phase - .5))
        if cfg.waveform == WaveformType.CHIRP:
            # 扫频结束保持偏置；不无限循环重复注入高频。
            if elapsed >= cfg.duration_s:
                self.active = False
                return cfg.offset
            ratio = cfg.end_frequency_hz / cfg.frequency_hz
            if cfg.logarithmic and abs(math.log(ratio)) > 1e-12:
                phase = cfg.frequency_hz * cfg.duration_s / math.log(ratio) * (ratio ** (elapsed / cfg.duration_s) - 1)
            else:
                phase = cfg.frequency_hz * elapsed + .5 * (cfg.end_frequency_hz - cfg.frequency_hz) / cfg.duration_s * elapsed ** 2
            return cfg.offset + cfg.amplitude * math.sin(2 * math.pi * phase)
        # 正弦激励。
        return cfg.offset + cfg.amplitude * math.sin(2.0 * math.pi * cfg.frequency_hz * elapsed)
