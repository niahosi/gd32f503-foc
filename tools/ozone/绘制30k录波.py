#!/usr/bin/env python3
"""@brief 解析 Ozone Watch 导出的 30 kHz RAM 录波 CSV 并绘制三相电流对比图。

支持以下两种使用方式：
1. 合并多个分通道导出的 CSV（例如 1.csv 2.csv 3.csv 4.csv）：
   python3 tools/ozone/绘制30k录波.py tools/ozone/1.csv tools/ozone/2.csv tools/ozone/3.csv tools/ozone/4.csv
2. 直接解析展开全部通道后的单个 CSV：
   python3 tools/ozone/绘制30k录波.py tools/ozone/all.csv
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

import matplotlib
import matplotlib.pyplot as plt
import numpy as np

SAMPLE_HZ = 30000.0
CHANNELS = ("ia", "ib", "ic", "ic_recon")


def parse_ozone_csv(paths: list[Path]) -> tuple[dict[str, np.ndarray], dict[str, str]]:
    """@brief 从一个或多个 Ozone Watch CSV 文件中提取 app_scope 数组与关键元数据。"""
    raw_arrays: dict[str, dict[int, float]] = {ch: {} for ch in CHANNELS}
    meta: dict[str, str] = {}

    for path in paths:
        in_scope = False
        current_array: str | None = None
        with path.open("r", encoding="utf-8-sig", newline="") as f:
            reader = csv.reader(f)
            for row in reader:
                if len(row) < 3:
                    continue
                level_str = row[0].strip()
                if not level_str.isdigit():
                    continue
                level = int(level_str)
                expr = row[1].strip()
                val = row[2].strip()

                if level == 0:
                    in_scope = expr == "app_scope"
                    current_array = None
                    continue

                if level == 1:
                    current_array = None
                    if expr in ("open_loop_vq_v", "open_loop_vd_v", "open_loop_hz", "open_loop_max_duty"):
                        meta[expr] = val
                    if in_scope:
                        if expr in ("uq_mod_snapshot", "count", "done"):
                            meta[expr] = val
                        elif expr in CHANNELS:
                            current_array = expr
                    continue

                if level == 2 and in_scope and current_array is not None:
                    if expr.startswith("[") and expr.endswith("]"):
                        try:
                            idx = int(expr[1:-1])
                            raw_arrays[current_array][idx] = float(val)
                        except ValueError:
                            pass

    arrays: dict[str, np.ndarray] = {}
    for ch, mapping in raw_arrays.items():
        if mapping:
            n = max(mapping.keys()) + 1
            arr = np.full(n, np.nan, dtype=float)
            for idx, v in mapping.items():
                arr[idx] = v
            arrays[ch] = arr
    return arrays, meta


def estimate_freq_hz(signal: np.ndarray, fs: float = SAMPLE_HZ) -> float:
    """@brief 使用去均值 FFT 粗估主频（Hz）。"""
    valid = signal[np.isfinite(signal)]
    if len(valid) < 16:
        return 0.0
    centered = valid - np.mean(valid)
    windowed = centered * np.hanning(len(centered))
    spec = np.abs(np.fft.rfft(windowed))
    freqs = np.fft.rfftfreq(len(windowed), d=1.0 / fs)
    if len(spec) <= 1:
        return 0.0
    peak_idx = int(np.argmax(spec[1:]) + 1)
    return float(freqs[peak_idx])


def configure_fonts() -> None:
    """@brief 尽量选择可用中文字体，避免图例出现方框。"""
    matplotlib.rcParams["axes.unicode_minus"] = False
    for font in ("Noto Sans CJK SC", "WenQuanYi Micro Hei", "SimHei", "Microsoft YaHei", "DejaVu Sans"):
        try:
            matplotlib.font_manager.findfont(font, fallback_to_default=False)
            matplotlib.rcParams["font.sans-serif"] = [font, "DejaVu Sans"]
            return
        except Exception:
            continue


def main() -> None:
    parser = argparse.ArgumentParser(description="绘制 Ozone 30 kHz RAM 录波 CSV 波形")
    parser.add_argument("csv_files", nargs="+", type=Path, help="一个或多个 Ozone 导出的 CSV 文件")
    parser.add_argument("-o", "--output", type=Path, default=None, help="输出 PNG 图片路径")
    parser.add_argument("--show", action="store_true", help="绘图后弹出交互窗口")
    args = parser.parse_args()

    arrays, meta = parse_ozone_csv(args.csv_files)
    if not arrays:
        raise SystemExit("未在指定 CSV 中找到 app_scope 波形数组（请确认导出前在 Ozone 中展开了 ia/ib/ic/ic_recon）。")

    if "ia" in arrays and "ib" in arrays and "ic_recon" not in arrays:
        arrays["ic_recon"] = -arrays["ia"] - arrays["ib"]

    length = max(len(a) for a in arrays.values())
    t_ms = np.arange(length) * (1000.0 / SAMPLE_HZ)

    ref_sig = arrays.get("ia", next(iter(arrays.values())))
    freq_hz = estimate_freq_hz(ref_sig)

    print("=== 30 kHz RAM 录波统计 ===")
    if "open_loop_vq_v" in meta:
        print(f"open_loop_vq_v   = {meta['open_loop_vq_v']} V")
    if "uq_mod_snapshot" in meta:
        uq_mod = float(meta["uq_mod_snapshot"])
        print(f"uq_mod_snapshot  = {uq_mod:.4f} ({uq_mod * 100:.2f}%)")
    print(f"估算电频率       = {freq_hz:.1f} Hz (约 {freq_hz * 20:.0f} rpm)")
    for ch in CHANNELS:
        if ch in arrays:
            arr = arrays[ch]
            rms = float(np.sqrt(np.mean(arr**2)))
            print(
                f"{ch:8s}: min={np.min(arr):+.4f} A, max={np.max(arr):+.4f} A, "
                f"mean={np.mean(arr):+.4f} A, rms={rms:.4f} A"
            )
    if "ic" in arrays and "ic_recon" in arrays:
        diff = arrays["ic"] - arrays["ic_recon"]
        diff_rms = float(np.sqrt(np.mean(diff**2)))
        print(f"ic - ic_recon (三相和): max_abs={np.max(np.abs(diff)):.4f} A, rms={diff_rms:.4f} A")

    configure_fonts()
    fig, axes = plt.subplots(3, 1, figsize=(13, 9.5), dpi=140)

    uq_str = ""
    if "uq_mod_snapshot" in meta:
        uq_str = f" | uq_mod={float(meta['uq_mod_snapshot']) * 100:.1f}%"
    vq_str = f" | vq={meta['open_loop_vq_v']}V" if "open_loop_vq_v" in meta else ""
    fig.suptitle(f"30 kHz Dual-ADC RAM Scope ({length} samples, fe~{freq_hz:.0f} Hz{vq_str}{uq_str})", fontsize=13)

    colors = {"ia": "#1f77b4", "ib": "#ff7f0e", "ic": "#2ca02c", "ic_recon": "#d62728"}
    styles = {"ia": "-", "ib": "-", "ic": "-", "ic_recon": "--"}
    labels = {"ia": "IA (ADC0 rank0)", "ib": "IB (ADC1 rank0)", "ic": "IC meas (ADC0 rank1)", "ic_recon": "IC recon (-IA-IB)"}

    # 1. 全景图
    ax0 = axes[0]
    for ch in CHANNELS:
        if ch in arrays:
            ax0.plot(t_ms, arrays[ch], color=colors[ch], linestyle=styles[ch], linewidth=1.2, label=labels[ch])
    ax0.set_title("Full Capture (17.07 ms @ 30 kHz)")
    ax0.set_ylabel("Current (A)")
    ax0.grid(True, alpha=0.35)
    ax0.legend(loc="upper right", ncol=4, fontsize=9)

    # 2. 局部放大（约 3 个电周期，带采样点）
    ax1 = axes[1]
    zoom_samples = int(min(length, max(60, round(3.0 * SAMPLE_HZ / max(freq_hz, 50.0)))))
    for ch in CHANNELS:
        if ch in arrays:
            ax1.plot(
                t_ms[:zoom_samples],
                arrays[ch][:zoom_samples],
                color=colors[ch],
                linestyle=styles[ch],
                marker="o",
                markersize=2.8,
                linewidth=1.3,
                label=labels[ch],
            )
    ax1.set_title(f"Zoomed (~3 Electrical Cycles, first {zoom_samples} samples)")
    ax1.set_ylabel("Current (A)")
    ax1.grid(True, alpha=0.35)
    ax1.legend(loc="upper right", ncol=4, fontsize=9)

    # 3. IC 实测 vs 重构差值（三相和 IA + IB + IC）
    ax2 = axes[2]
    if "ic" in arrays and "ic_recon" in arrays:
        diff = arrays["ic"] - arrays["ic_recon"]
        ax2.plot(t_ms, diff, color="#9467bd", linewidth=1.1, label="IC_meas - IC_recon (IA + IB + IC)")
        ax2.axhline(0.0, color="black", linewidth=0.7, linestyle=":")
        ax2.set_title("Phase Sum Residual: IC_meas - (-IA - IB)")
    else:
        ax2.set_title("Residual unavailable (need ia, ib, ic)")
    ax2.set_xlabel("Time (ms)")
    ax2.set_ylabel("Error (A)")
    ax2.grid(True, alpha=0.35)
    ax2.legend(loc="upper right", fontsize=9)

    plt.tight_layout(rect=(0, 0, 1, 0.96))

    output_path = args.output or (args.csv_files[0].parent / "scope_30k_plot.png")
    fig.savefig(output_path)
    print(f"已生成波形图：{output_path}")

    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
