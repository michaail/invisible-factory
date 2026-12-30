"""Lichtblick / Foxglove native Protobuf `.mcap` recorder and generic multi-channel SVG plotter.

Records canonical product `TelemetryFrame` and `CommandFrame` Protobuf messages into
standard `.mcap` files readable directly by Lichtblick & Foxglove Studio, and renders
lightweight zero-dependency dual-panel SVG plots for any Stage 6 CI artifact.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path
from typing import Any


class FactoryMcapRecorder:
    """Context-managed native Protobuf MCAP writer for Lichtblick / Foxglove replay."""

    def __init__(self, out_path: Path, topic_prefix: str = "/product") -> None:
        self.out_path = out_path
        self.topic_prefix = topic_prefix.rstrip("/")
        self._fh: Any = None
        self._writer: Any = None
        self.message_count = 0

    @staticmethod
    def is_available() -> bool:
        return importlib.util.find_spec("mcap_protobuf") is not None

    def __enter__(self) -> FactoryMcapRecorder:
        from mcap_protobuf.writer import Writer as ProtobufMcapWriter  # type: ignore[import-not-found]

        self.out_path.parent.mkdir(parents=True, exist_ok=True)
        self._fh = self.out_path.open("wb")
        self._writer = ProtobufMcapWriter(self._fh)
        return self

    def write_telemetry(self, frame: Any, log_time_ns: int) -> None:
        if self._writer is None:
            raise RuntimeError("FactoryMcapRecorder must be used inside a `with` block")
        self._writer.write_message(
            topic=f"{self.topic_prefix}/telemetry",
            message=frame,
            log_time=log_time_ns,
            publish_time=log_time_ns,
        )
        self.message_count += 1

    def write_command(self, cmd: Any, log_time_ns: int) -> None:
        if self._writer is None:
            raise RuntimeError("FactoryMcapRecorder must be used inside a `with` block")
        self._writer.write_message(
            topic=f"{self.topic_prefix}/command",
            message=cmd,
            log_time=log_time_ns,
            publish_time=log_time_ns,
        )
        self.message_count += 1

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        if self._writer is not None:
            self._writer.finish()
        if self._fh is not None:
            self._fh.close()


# Backwards-compatible alias for Phase 2 tests and callers
PanTiltMcapRecorder = FactoryMcapRecorder


def write_multi_channel_svg(
    out_path: Path,
    *,
    title: str,
    times_ms: list[float],
    top_series: list[tuple[str, list[float], str, float, float, float | None]],
    bottom_series: list[tuple[str, list[float], str, float, float]],
    top_unit: str,
    bottom_unit: str,
    bottom_label: str,
) -> Path:
    """Render a crisp dual-panel SVG plot for any product's Stage 6 evaluation traces."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    w, h = 880, 480
    pad_l, pad_r = 68, 28
    plot_w = w - pad_l - pad_r
    max_t = max(times_ms[-1], 1.0) if times_ms else 1200.0

    def _polyline(
        ys: list[float], y_min: float, y_max: float, top: float, height: float
    ) -> str:
        pts: list[str] = []
        step = max(1, len(times_ms) // 300)
        for idx in range(0, len(times_ms), step):
            x = pad_l + (times_ms[idx] / max_t) * plot_w
            norm = (ys[idx] - y_min) / max(y_max - y_min, 1e-6)
            y = top + height - max(0.0, min(1.0, norm)) * height
            pts.append(f"{x:.1f},{y:.1f}")
        return " ".join(pts)

    def _y_px(val: float, y_min: float, y_max: float, top: float, height: float) -> float:
        return top + height - ((val - y_min) / max(y_max - y_min, 1e-6)) * height

    p1_top, p1_h = 46.0, 175.0
    p2_top, p2_h = 268.0, 165.0

    lines: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" '
        f'viewBox="0 0 {w} {h}">',
        '  <rect width="100%" height="100%" fill="#0f172a"/>',
        f'  <text x="{pad_l}" y="28" fill="#f8fafc" font-family="monospace" '
        f'font-size="15" font-weight="bold">{title}</text>',
        f'  <rect x="{pad_l}" y="{p1_top}" width="{plot_w}" height="{p1_h}" '
        'fill="#1e293b" stroke="#334155"/>',
    ]

    legend_x = pad_l + 8
    for label, ys, color, y_min, y_max, ref_val in top_series:
        if ref_val is not None:
            ref_y = _y_px(ref_val, y_min, y_max, p1_top, p1_h)
            lines.append(
                f'  <line x1="{pad_l}" y1="{ref_y:.1f}" x2="{pad_l + plot_w}" '
                f'y2="{ref_y:.1f}" stroke="{color}" stroke-dasharray="5,4" opacity="0.6"/>'
            )
        pts = _polyline(ys, y_min, y_max, p1_top, p1_h)
        lines.append(
            f'  <polyline fill="none" stroke="{color}" stroke-width="2.2" points="{pts}"/>'
        )
        lines.append(
            f'  <text x="{legend_x}" y="{p1_top + 18}" fill="{color}" '
            f'font-family="monospace" font-size="12">{label}</text>'
        )
        legend_x += max(180, len(label) * 8 + 18)

    lines.extend(
        [
            f'  <text x="12" y="{p1_top + 95}" fill="#94a3b8" '
            f'font-family="monospace" font-size="11">{top_unit}</text>',
            f'  <rect x="{pad_l}" y="{p2_top}" width="{plot_w}" height="{p2_h}" '
            'fill="#1e293b" stroke="#334155"/>',
        ]
    )

    if bottom_series:
        b_min, b_max = bottom_series[0][3], bottom_series[0][4]
        if b_min < 0.0 < b_max:
            zero_y = _y_px(0.0, b_min, b_max, p2_top, p2_h)
            lines.append(
                f'  <line x1="{pad_l}" y1="{zero_y:.1f}" x2="{pad_l + plot_w}" '
                f'y2="{zero_y:.1f}" stroke="#475569"/>'
            )
        for _lbl, ys, color, y_min, y_max in bottom_series:
            pts = _polyline(ys, y_min, y_max, p2_top, p2_h)
            lines.append(
                f'  <polyline fill="none" stroke="{color}" stroke-width="2.0" points="{pts}"/>'
            )

    lines.extend(
        [
            f'  <text x="{pad_l + 8}" y="{p2_top + 18}" fill="#cbd5e1" '
            f'font-family="monospace" font-size="12">{bottom_label}</text>',
            f'  <text x="16" y="{p2_top + 88}" fill="#94a3b8" '
            f'font-family="monospace" font-size="11">{bottom_unit}</text>',
            f'  <text x="{pad_l + plot_w - 110}" y="{h - 14}" fill="#94a3b8" '
            f'font-family="monospace" font-size="11">0 .. {max_t:.0f} ms</text>',
            "</svg>",
        ]
    )
    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return out_path


def write_step_response_svg(
    out_path: Path,
    times_ms: list[float],
    pan_deg: list[float],
    tilt_deg: list[float],
    pan_target_deg: float,
    tilt_target_deg: float,
    pan_tau_nm: list[float],
    tilt_tau_nm: list[float],
) -> Path:
    """Backwards-compatible dual-axis step-response SVG helper (EVAL-NOM-01)."""
    return write_multi_channel_svg(
        out_path,
        title="Stage 6 Closed-Loop MuJoCo SiL (EVAL-NOM-01 Step Response)",
        times_ms=times_ms,
        top_series=[
            (
                f"Axis 1 (target {pan_target_deg:.0f} deg)",
                pan_deg,
                "#38bdf8",
                -10.0,
                105.0,
                pan_target_deg,
            ),
            (
                f"Axis 2 (target {tilt_target_deg:.0f} deg)",
                tilt_deg,
                "#fb923c",
                -10.0,
                105.0,
                tilt_target_deg,
            ),
        ],
        bottom_series=[
            ("Axis 1", pan_tau_nm, "#38bdf8", -1.2, 1.2),
            ("Axis 2", tilt_tau_nm, "#fb923c", -1.2, 1.2),
        ],
        top_unit="deg",
        bottom_unit="Nm",
        bottom_label="Joint Torques (Nm)",
    )
