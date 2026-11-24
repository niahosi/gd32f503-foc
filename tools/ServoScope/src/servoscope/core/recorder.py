from __future__ import annotations

import csv
from pathlib import Path
import numpy as np


def export_telemetry_csv(
    path: Path | str,
    timestamps_s: np.ndarray,
    data: np.ndarray,
    channel_names: list[str],
) -> int:
    """Export multi-channel telemetry arrays to standard CSV. Returns rows written."""
    n_samples = int(timestamps_s.size)
    n_ch = int(data.shape[0]) if data.ndim == 2 else 0
    headers = ["timestamp_s"] + [
        channel_names[i] if i < len(channel_names) else f"ch{i}" for i in range(n_ch)
    ]
    with Path(path).open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(headers)
        for i in range(n_samples):
            row = [f"{float(timestamps_s[i]):.6f}"] + [
                f"{float(data[c, i]):.6f}" for c in range(n_ch)
            ]
            writer.writerow(row)
    return n_samples


def load_telemetry_csv(path: Path | str) -> tuple[np.ndarray, np.ndarray, list[str]]:
    """Load standard ServoScope CSV file for offline scope inspection."""
    with Path(path).open("r", encoding="utf-8", newline="") as f:
        reader = csv.reader(f)
        header = next(reader, None)
        if not header or len(header) < 2:
            raise ValueError("Invalid telemetry CSV header")
        ch_names = header[1:]
        rows: list[list[float]] = []
        for row in reader:
            if not row:
                continue
            rows.append([float(x) for x in row])

    if not rows:
        return (
            np.empty(0, dtype=np.float64),
            np.empty((len(ch_names), 0), dtype=np.float32),
            ch_names,
        )

    arr = np.asarray(rows, dtype=np.float64)
    ts = arr[:, 0]
    data = arr[:, 1:].T.astype(np.float32)
    return ts, data, ch_names
