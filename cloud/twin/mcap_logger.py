"""Lichtblick / Foxglove native Protobuf `.mcap` recorder and SVG step-response plotter.

Records canonical `pan_tilt.v1.TelemetryFrame` and `pan_tilt.v1.CommandFrame` Protobuf
messages into standard `.mcap` files readable directly by Lichtblick & Foxglove Studio,
and renders lightweight zero-dependency SVG step-response plots for CI artifacts.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path
from typing import Any


class PanTiltMcapRecorder:
    """Context-managed native Protobuf MCAP writer for Lichtblick / Foxglove replay."""

    def __init__(self, out_path: Path, topic_prefix: str = "/pan_tilt") -> None:
        self.out_path = out_path
        self.topic_prefix = topic_prefix.rstrip("/")
        self._fh: Any = None
        self._writer: Any = None
        self.message_count = 0

    @staticmethod
    def is_available() -> bool:
        return importlib.util.find_spec("mcap_protobuf") is not None

    def __enter__(self) -> PanTiltMcapRecorder:
        from mcap_protobuf.writer import Writer as ProtobufMcapWriter  # type: ignore[import-not-found]

        self.out_path.parent.mkdir(parents=True, exist_ok=True)
        self._fh = self.out_path.open("wb")
        self._writer = ProtobufMcapWriter(self._fh)
        return self

    def write_telemetry(self, frame: Any, log_time_ns: int) -> None:
        if self._writer is None:
            raise RuntimeError("PanTiltMcapRecorder must be used inside a `with` block")
        self._writer.write_message(
            topic=f"{self.topic_prefix}/telemetry",
            message=frame,
            log_time=log_time_ns,
            publish_time=log_time_ns,
        )
        self.message_count += 1

    def write_command(self, cmd: Any, log_time_ns: int) -> None:
        if self._writer is None:
            raise RuntimeError("PanTiltMcapRecorder must be used inside a `with` block")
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
    """Render a crisp dual-panel SVG plot (angles + torques) for EVAL-NOM-01."""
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

    pan_pts = _polyline(pan_deg, -10.0, 105.0, p1_top, p1_h)
    tilt_pts = _polyline(tilt_deg, -10.0, 105.0, p1_top, p1_h)
    pan_ref_y = _y_px(pan_target_deg, -10.0, 105.0, p1_top, p1_h)
    tilt_ref_y = _y_px(tilt_target_deg, -10.0, 105.0, p1_top, p1_h)

    tau_pan_pts = _polyline(pan_tau_nm, -1.2, 1.2, p2_top, p2_h)
    tau_tilt_pts = _polyline(tilt_tau_nm, -1.2, 1.2, p2_top, p2_h)
    tau_zero_y = _y_px(0.0, -1.2, 1.2, p2_top, p2_h)

    svg = "\n".join(
        [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" '
            f'viewBox="0 0 {w} {h}">',
            '  <rect width="100%" height="100%" fill="#0f172a"/>',
            f'  <text x="{pad_l}" y="28" fill="#f8fafc" font-family="monospace" '
            'font-size="15" font-weight="bold">',
            "    pan_tilt_v01 — Stage 6 Closed-Loop MuJoCo SiL (EVAL-NOM-01 Step Response)",
            "  </text>",
            f'  <rect x="{pad_l}" y="{p1_top}" width="{plot_w}" height="{p1_h}" '
            'fill="#1e293b" stroke="#334155"/>',
            f'  <line x1="{pad_l}" y1="{pan_ref_y:.1f}" x2="{pad_l + plot_w}" '
            f'y2="{pan_ref_y:.1f}" stroke="#38bdf8" stroke-dasharray="5,4" opacity="0.6"/>',
            f'  <line x1="{pad_l}" y1="{tilt_ref_y:.1f}" x2="{pad_l + plot_w}" '
            f'y2="{tilt_ref_y:.1f}" stroke="#fb923c" stroke-dasharray="5,4" opacity="0.6"/>',
            f'  <polyline fill="none" stroke="#38bdf8" stroke-width="2.2" points="{pan_pts}"/>',
            f'  <polyline fill="none" stroke="#fb923c" stroke-width="2.2" points="{tilt_pts}"/>',
            f'  <text x="{pad_l + 8}" y="{p1_top + 18}" fill="#38bdf8" '
            f'font-family="monospace" font-size="12">Pan (target {pan_target_deg:.0f} deg)</text>',
            f'  <text x="{pad_l + 190}" y="{p1_top + 18}" fill="#fb923c" '
            'font-family="monospace" font-size="12">'
            f"Tilt (target {tilt_target_deg:.0f} deg)</text>",
            f'  <text x="12" y="{p1_top + 95}" fill="#94a3b8" '
            'font-family="monospace" font-size="11">deg</text>',
            f'  <rect x="{pad_l}" y="{p2_top}" width="{plot_w}" height="{p2_h}" '
            'fill="#1e293b" stroke="#334155"/>',
            f'  <line x1="{pad_l}" y1="{tau_zero_y:.1f}" x2="{pad_l + plot_w}" '
            f'y2="{tau_zero_y:.1f}" stroke="#475569"/>',
            f'  <polyline fill="none" stroke="#38bdf8" stroke-width="2.0" '
            f'points="{tau_pan_pts}"/>',
            f'  <polyline fill="none" stroke="#fb923c" stroke-width="2.0" '
            f'points="{tau_tilt_pts}"/>',
            f'  <text x="{pad_l + 8}" y="{p2_top + 18}" fill="#cbd5e1" '
            'font-family="monospace" font-size="12">Joint Torques (Nm, limit +/-1.04 Nm)</text>',
            f'  <text x="16" y="{p2_top + 88}" fill="#94a3b8" '
            'font-family="monospace" font-size="11">Nm</text>',
            f'  <text x="{pad_l + plot_w - 110}" y="{h - 14}" fill="#94a3b8" '
            f'font-family="monospace" font-size="11">0 .. {max_t:.0f} ms</text>',
            "</svg>",
        ]
    ) + "\n"
    out_path.write_text(svg, encoding="utf-8")
    return out_path
