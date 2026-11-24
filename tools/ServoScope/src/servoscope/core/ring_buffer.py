from __future__ import annotations

import threading
import numpy as np


class TelemetryRingBuffer:
    """Thread-safe, pre-allocated NumPy ring buffer for high-rate multi-channel telemetry."""

    def __init__(self, num_channels: int = 8, capacity: int = 60_000) -> None:
        if num_channels <= 0 or capacity <= 0:
            raise ValueError("num_channels and capacity must be positive")
        self.num_channels = num_channels
        self.capacity = capacity
        self._timestamps = np.zeros(capacity, dtype=np.float64)
        self._data = np.zeros((num_channels, capacity), dtype=np.float32)
        self._write_idx = 0
        self._size = 0
        self._lock = threading.Lock()

    @property
    def size(self) -> int:
        with self._lock:
            return self._size

    def clear(self) -> None:
        with self._lock:
            self._write_idx = 0
            self._size = 0

    def append(self, timestamp_s: float, values: tuple[float, ...] | list[float]) -> None:
        with self._lock:
            idx = self._write_idx
            self._timestamps[idx] = timestamp_s
            n = min(len(values), self.num_channels)
            for c in range(n):
                self._data[c, idx] = values[c]
            if n < self.num_channels:
                self._data[n:, idx] = 0.0
            self._write_idx = (idx + 1) % self.capacity
            if self._size < self.capacity:
                self._size += 1

    def get_all(self) -> tuple[np.ndarray, np.ndarray]:
        """Return chronologically ordered (timestamps[N], data[C, N]) copies."""
        with self._lock:
            if self._size == 0:
                return (
                    np.empty(0, dtype=np.float64),
                    np.empty((self.num_channels, 0), dtype=np.float32),
                )
            if self._size < self.capacity:
                return (
                    self._timestamps[: self._size].copy(),
                    self._data[:, : self._size].copy(),
                )
            start = self._write_idx
            ts = np.concatenate((self._timestamps[start:], self._timestamps[:start]))
            data = np.concatenate((self._data[:, start:], self._data[:, :start]), axis=1)
            return ts, data

    def get_window(self, window_s: float) -> tuple[np.ndarray, np.ndarray]:
        """Return chronologically ordered samples within the latest `window_s` seconds."""
        ts, data = self.get_all()
        if ts.size == 0 or window_s <= 0:
            return ts, data
        t_min = ts[-1] - window_s
        idx = int(np.searchsorted(ts, t_min, side="left"))
        return ts[idx:], data[:, idx:]
