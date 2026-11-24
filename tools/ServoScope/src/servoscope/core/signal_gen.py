from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum


class WaveformType(str, Enum):
    STEP = "step"
    SQUARE = "square"
    SINE = "sine"


@dataclass
class SignalConfig:
    waveform: WaveformType = WaveformType.SQUARE
    amplitude: float = 20.0
    offset: float = 0.0
    frequency_hz: float = 0.5
    step_delay_s: float = 0.2


class ExcitationGenerator:
    """Generates Step / Square / Sine setpoints for closed-loop dynamic response testing."""

    def __init__(self) -> None:
        self.config = SignalConfig()
        self.active = False
        self._start_t = 0.0

    def start(self, now_s: float, config: SignalConfig | None = None) -> None:
        if config is not None:
            self.config = config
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
        # SINE
        return cfg.offset + cfg.amplitude * math.sin(2.0 * math.pi * cfg.frequency_hz * elapsed)
