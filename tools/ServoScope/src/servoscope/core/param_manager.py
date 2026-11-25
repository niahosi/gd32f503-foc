from __future__ import annotations

import json
import re
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None  # type: ignore[assignment]


@dataclass
class ChannelConfig:
    index: int
    name: str
    unit: str = ""
    color: str = "#4ECDC4"
    visible: bool = True


@dataclass
class ParamMeta:
    param_id: int
    group: str
    name: str
    label: str
    dtype: str
    default: float
    min_val: float
    max_val: float
    unit: str = ""
    writable: bool = True

    # Runtime state
    device_value: float = 0.0
    edit_value: float = 0.0
    synced: bool = False

    def __post_init__(self) -> None:
        self.device_value = float(self.default)
        self.edit_value = float(self.default)

    @property
    def is_dirty(self) -> bool:
        return abs(self.edit_value - self.device_value) > 1e-12


def _parse_scalar(text: str) -> Any:
    s = text.strip()
    if (s.startswith('"') and s.endswith('"')) or (s.startswith("'") and s.endswith("'")):
        return s[1:-1]
    low = s.lower()
    if low == "true":
        return True
    if low == "false":
        return False
    try:
        if "." in s or "e" in low:
            return float(s)
        return int(s)
    except ValueError:
        return s


def _fallback_parse_config_yaml(raw: str) -> dict[str, Any]:
    """Minimal YAML subset parser used only if PyYAML is not installed."""
    data: dict[str, Any] = {"telemetry_channels": [], "parameters": []}
    section: str | None = None
    current_item: dict[str, Any] | None = None

    for line in raw.splitlines():
        stripped = line.strip()
        if not stripped or stripped.startswith("#"):
            continue
        if stripped.startswith("telemetry_channels:"):
            section = "telemetry_channels"
            current_item = None
            continue
        if stripped.startswith("parameters:"):
            section = "parameters"
            current_item = None
            continue

        if section == "telemetry_channels" and stripped.startswith("- {"):
            inner = stripped[3:].rstrip("}")
            item: dict[str, Any] = {}
            for part in inner.split(","):
                k, v = part.split(":", 1)
                item[k.strip()] = _parse_scalar(v)
            data["telemetry_channels"].append(item)
        elif section == "parameters":
            if stripped.startswith("- "):
                current_item = {}
                data["parameters"].append(current_item)
                kv = stripped[2:]
                k, v = kv.split(":", 1)
                current_item[k.strip()] = _parse_scalar(v)
            elif current_item is not None and ":" in stripped:
                k, v = stripped.split(":", 1)
                current_item[k.strip()] = _parse_scalar(v)
    return data


def default_config_path() -> Path:
    """Locate `config/params.yaml` relative to repository root or package."""
    candidates = [
        Path(getattr(sys, "_MEIPASS", "")) / "config" / "params.yaml",
        Path.cwd() / "config" / "params.yaml",
        Path(__file__).resolve().parents[3] / "config" / "params.yaml",
    ]
    for p in candidates:
        if p.exists():
            return p
    return candidates[0]


class ParamManager:
    """Loads metadata-driven parameter definitions and tracks edited vs synced values."""

    def __init__(self, config_path: Path | str | None = None) -> None:
        self.channels: list[ChannelConfig] = []
        self.params: dict[int, ParamMeta] = {}
        self._order: list[int] = []
        path = Path(config_path) if config_path else default_config_path()
        if path.exists():
            self.load_config(path)
        else:
            self._load_builtin_defaults()

    def load_config(self, path: Path) -> None:
        raw = path.read_text(encoding="utf-8")
        if yaml is not None:
            cfg = yaml.safe_load(raw) or {}
        else:
            cfg = _fallback_parse_config_yaml(raw)

        self.channels = [
            ChannelConfig(
                index=int(ch["index"]),
                name=str(ch["name"]),
                unit=str(ch.get("unit", "")),
                color=str(ch.get("color", "#4ECDC4")),
                visible=bool(ch.get("visible", True)),
            )
            for ch in cfg.get("telemetry_channels", [])
        ]
        self.channels.sort(key=lambda c: c.index)

        self.params.clear()
        self._order.clear()
        for item in cfg.get("parameters", []):
            pid = int(item["id"])
            meta = ParamMeta(
                param_id=pid,
                group=str(item.get("group", "General")),
                name=str(item["name"]),
                label=str(item.get("label", item["name"])),
                dtype=str(item.get("type", "float32")),
                default=float(item.get("default", 0.0)),
                min_val=float(item.get("min", -1e9)),
                max_val=float(item.get("max", 1e9)),
                unit=str(item.get("unit", "")),
                writable=bool(item.get("writable", True)),
            )
            self.params[pid] = meta
            self._order.append(pid)

    def _load_builtin_defaults(self) -> None:
        colors = [
            "#FF6B6B", "#4ECDC4", "#95A5A6", "#FFD166",
            "#06D6A0", "#A78BFA", "#38BDF8", "#FB923C",
        ]
        names = ["Iq_ref", "Iq_fb", "Id_fb", "Vel_ref", "Vel_fb", "Pos_ref", "Pos_fb", "Vbus"]
        self.channels = [
            ChannelConfig(i, names[i], "", colors[i], visible=(i in (0, 1, 3, 4)))
            for i in range(8)
        ]

    def ordered_params(self) -> list[ParamMeta]:
        return [self.params[pid] for pid in self._order]

    def groups(self) -> dict[str, list[ParamMeta]]:
        grouped: dict[str, list[ParamMeta]] = {}
        for meta in self.ordered_params():
            grouped.setdefault(meta.group, []).append(meta)
        return grouped

    def set_edit_value(self, param_id: int, value: float) -> float:
        meta = self.params[param_id]
        clamped = max(meta.min_val, min(meta.max_val, float(value)))
        if meta.dtype in ("int32", "uint32"):
            clamped = float(int(round(clamped)))
        meta.edit_value = clamped
        return clamped

    def apply_device_value(self, param_id: int, value: float) -> ParamMeta | None:
        meta = self.params.get(param_id)
        if meta is None:
            return None
        meta.device_value = float(value)
        meta.edit_value = float(value)
        meta.synced = True
        return meta

    def dirty_params(self) -> list[ParamMeta]:
        return [m for m in self.ordered_params() if m.writable and m.is_dirty]

    def export_json(self, path: Path | str) -> None:
        payload = {
            meta.name: {"id": meta.param_id, "value": meta.edit_value, "unit": meta.unit}
            for meta in self.ordered_params()
        }
        Path(path).write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")

    def import_json(self, path: Path | str) -> int:
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
        by_name = {m.name: m.param_id for m in self.params.values()}
        updated = 0
        for key, entry in raw.items():
            if isinstance(entry, dict) and "id" in entry and int(entry["id"]) in self.params:
                pid = int(entry["id"])
                val = float(entry["value"])
            elif key in by_name:
                pid = by_name[key]
                val = float(entry["value"] if isinstance(entry, dict) else entry)
            else:
                continue
            self.set_edit_value(pid, val)
            updated += 1
        return updated

    def export_c_header(self, path: Path | str) -> None:
        """导出当前编辑值；名称只使用合法的 C11 标识符，冲突加寄存器编号。"""
        import math
        lines = ["/* ServoScope 参数导出；请核对单位与固件比例。 */", "#pragma once", ""]
        used = set()
        for meta in self.ordered_params():
            name = "SERVO_" + re.sub(r"[^A-Za-z0-9_]", "_", meta.name).upper()
            if name in used:
                name += f"_{meta.param_id:04X}"
            used.add(name)
            value = meta.edit_value
            if not math.isfinite(value):
                raise ValueError(f"参数 {meta.name} 不是有限数")
            if meta.dtype in ("uint32", "int32"):
                number = str(round(value)) + ("U" if meta.dtype == "uint32" else "")
            else:
                number = format(value, ".9g")
                if "." not in number and "e" not in number.lower():
                    number += ".0"
                number += "f"
            lines.append(f"#define {name} ({number})")
        Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")
