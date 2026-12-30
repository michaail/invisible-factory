"""Generate deterministic README showcase visuals for `pan_tilt_v01`.

Executes the real compiled C11 firmware (`libpan_tilt_v01_core`) closed-loop against
the MuJoCo 4.2 rigid-body physics model (`products/pan_tilt_v01/artifacts/sim/robot.mjcf`)
and parses authentic CalculiX 2.21 FEA nodal results (`.frd` / `fea_summary.json`) to emit:

  1. `docs/assets/pan_tilt_digital_twin.gif` — 20 FPS closed-loop Digital Twin recording
     covering nominal step response, figure-8 continuous tracking, Stage 6 overcurrent/jam
     fault injection (<1 ms trip), and fault-clear homing recovery.
  2. `docs/assets/pan_tilt_mcad_and_fea.png` — Stage 2 shaded 3D CAD assembly with datum
     callouts paired with Stage 3 CalculiX 2.21 Von Mises stress contour plots.
  3. `docs/assets/pan_tilt_e2e_pipeline.svg` — Vector 6-stage deterministic factory
     architecture & verification gate diagram for `pan_tilt_v01`.
"""

from __future__ import annotations

import argparse
import html
import json
import math
import sys
import tempfile
from collections import Counter
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

REPO_ROOT_DEFAULT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT_DEFAULT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT_DEFAULT))

from cloud.twin.mcap_logger import PanTiltMcapRecorder  # noqa: E402
from factory.workspace import load_product_sil_runner  # noqa: E402

BG_DARK = (11, 18, 32)
PANEL_BG = (22, 32, 51)
CARD_BG = (30, 41, 59)
BORDER = (51, 65, 85)
TEXT_MAIN = (248, 250, 252)
TEXT_MUTED = (148, 163, 184)
CYAN = (56, 189, 248)
ORANGE = (251, 146, 60)
GREEN = (34, 197, 94)
RED = (239, 68, 68)
AMBER = (245, 158, 11)


def _load_font(
    size: int, mono: bool = False, bold: bool = False
) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates: list[str] = []
    if mono:
        candidates.extend(
            [
                "/System/Library/Fonts/SFNSMono.ttf",
                "/System/Library/Fonts/Supplemental/Menlo.ttc",
                "/System/Library/Fonts/Menlo.ttc",
                "/System/Library/Fonts/Monaco.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf"
                if bold
                else "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
            ]
        )
    else:
        candidates.extend(
            [
                "/System/Library/Fonts/SFNS.ttf",
                "/System/Library/Fonts/HelveticaNeue.ttc",
                "/System/Library/Fonts/Supplemental/Arial Bold.ttf"
                if bold
                else "/System/Library/Fonts/Supplemental/Arial.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
                if bold
                else "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
            ]
        )
    for path in candidates:
        if Path(path).is_file():
            try:
                return ImageFont.truetype(path, size=size)
            except OSError:
                continue
    return ImageFont.load_default()


def _scenario_at_time(
    t: float,
) -> tuple[str, tuple[int, int, int], dict[str, float], dict[str, bool], bool]:
    """Return (phase_title, badge_rgb, targets_deg, faults, clear_latched) at time `t`."""
    faults = {
        "estop": False,
        "jam": False,
        "enc_drop": False,
        "brownout": False,
        "can_loss": False,
    }
    if t < 0.25:
        return (
            "HOME STANDBY · Ready (0.50 kg Payload)",
            CYAN,
            {"pan": 0.0, "tilt": 0.0},
            faults,
            False,
        )
    if t < 1.65:
        return (
            "EVAL-NOM-01 · Step Response (0 -> +90° Pan, +45° Tilt)",
            CYAN,
            {"pan": 90.0, "tilt": 45.0},
            faults,
            False,
        )
    if t < 5.35:
        tau = t - 1.65
        # Smooth ramp into figure-8 over 0.35 s so transition from (90, 45) is continuous
        alpha = min(1.0, tau / 0.35)
        fig_pan = 65.0 * math.sin(math.pi * 0.85 * tau)
        fig_tilt = 18.0 + 26.0 * math.sin(2.0 * math.pi * 0.85 * tau)
        pan_tgt = (1.0 - alpha) * 90.0 + alpha * fig_pan
        tilt_tgt = (1.0 - alpha) * 45.0 + alpha * fig_tilt
        return (
            "EVAL-NOM-02 · Coupled Figure-8 Auto Tracking",
            GREEN,
            {"pan": pan_tgt, "tilt": tilt_tgt},
            faults,
            False,
        )
    if t < 6.75:
        faults_jam = dict(faults)
        faults_jam["jam"] = True
        return (
            "STAGE 6 FAULT · Overcurrent / Joint Jam (<1 ms Trip)",
            RED,
            {"pan": -45.0, "tilt": 35.0},
            faults_jam,
            False,
        )
    clear_pulse = 6.75 <= t < 6.84
    return (
        "FAULT CLEARED · Safe Homing Recovery (-> 0° / 0°)",
        AMBER if t < 7.6 else GREEN,
        {"pan": 0.0, "tilt": 0.0},
        faults,
        clear_pulse,
    )


def record_digital_twin_gif(repo_root: Path, out_gif: Path) -> dict[str, Any]:
    """Run closed-loop C11 firmware + MuJoCo simulation and render synchronized Digital Twin GIF."""
    product_root = repo_root / "products/pan_tilt_v01"
    mjcf_path = product_root / "artifacts/sim/robot.mjcf"

    sil_mod = load_product_sil_runner(product_root)
    controller = sil_mod.create_twin_controller(product_root)
    controller.reset()

    model = mujoco.MjModel.from_xml_path(str(mjcf_path))
    # Ensure high offscreen framebuffer dimensions
    model.vis.global_.offwidth = 1280
    model.vis.global_.offheight = 1040
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    dt = float(model.opt.timestep)  # 0.001 s (1000 Hz)
    fps = 16
    steps_per_frame = int(round((1.0 / fps) / dt))
    duration_s = 8.4
    total_frames = int(round(duration_s * fps))

    # Supersampled 3D renderer for crisp anti-aliased edges
    vp_w, vp_h = 530, 500
    renderer = mujoco.Renderer(model, height=vp_h * 2, width=vp_w * 2)
    inset_w, inset_h = 152, 132
    inset_renderer = mujoco.Renderer(model, height=inset_h * 2, width=inset_w * 2)

    cam_main = mujoco.MjvCamera()
    mujoco.mjv_defaultFreeCamera(model, cam_main)
    cam_main.lookat[:] = [0.0, 0.0, 0.102]
    cam_main.distance = 0.375
    cam_main.elevation = -23.0

    cam_top = mujoco.MjvCamera()
    mujoco.mjv_defaultFreeCamera(model, cam_top)
    cam_top.lookat[:] = [0.0, 0.0, 0.09]
    cam_top.distance = 0.34
    cam_top.elevation = -88.0
    cam_top.azimuth = 90.0

    f_title = _load_font(16, bold=True)
    f_sub = _load_font(12, mono=True)
    f_badge = _load_font(12, mono=True, bold=True)
    f_label = _load_font(11, mono=True)
    f_val = _load_font(16, mono=True, bold=True)
    f_small = _load_font(10, mono=True)

    hist_t: list[float] = []
    hist_pan: list[float] = []
    hist_tilt: list[float] = []
    hist_pan_tgt: list[float] = []
    hist_tilt_tgt: list[float] = []
    hist_pan_trq: list[float] = []
    hist_tilt_trq: list[float] = []
    hist_fault: list[int] = []

    frames: list[Image.Image] = []
    canvas_w, canvas_h = 1100, 580

    with tempfile.TemporaryDirectory() as tmpdir:
        mcap_tmp = Path(tmpdir) / "twin_demo.mcap"
        recorder = (
            PanTiltMcapRecorder(mcap_tmp, topic_prefix="/pan_tilt_v01")
            if PanTiltMcapRecorder.is_available()
            else None
        )
        if recorder is not None:
            recorder.__enter__()

        try:
            last_efforts = [0.0, 0.0]
            last_status: dict[str, Any] = {
                "active_fault": 0,
                "safety_enabled": True,
                "bus_voltage_v": 24.0,
            }
            phase_title = ""
            badge_rgb = CYAN
            targets = {"pan": 0.0, "tilt": 0.0}

            for seq in range(1, total_frames + 1):
                for _ in range(steps_per_frame):
                    sim_t = float(data.time)
                    phase_title, badge_rgb, targets, faults, clear_pulse = _scenario_at_time(sim_t)
                    last_efforts, last_status = controller.step(
                        dt=dt,
                        qpos=data.qpos,
                        qvel=data.qvel,
                        targets=targets,
                        faults=faults,
                        enabled=True,
                        clear_latched=clear_pulse,
                    )
                    data.ctrl[0] = float(last_efforts[0])
                    data.ctrl[1] = float(last_efforts[1])
                    mujoco.mj_step(model, data)

                sim_t = float(data.time)
                if recorder is not None:
                    msg = controller.build_telemetry_proto(
                        sim_t, seq, data.qpos, last_efforts, last_status
                    )
                    recorder.write_telemetry(msg, int(sim_t * 1e9))

                pan_deg = math.degrees(float(data.qpos[0]))
                tilt_deg = math.degrees(float(data.qpos[1]))
                hist_t.append(sim_t)
                hist_pan.append(pan_deg)
                hist_tilt.append(tilt_deg)
                hist_pan_tgt.append(float(targets["pan"]))
                hist_tilt_tgt.append(float(targets["tilt"]))
                hist_pan_trq.append(float(last_efforts[0]))
                hist_tilt_trq.append(float(last_efforts[1]))
                hist_fault.append(int(last_status["active_fault"]))

                # Fixed studio isometric azimuth for crisp readout & high GIF delta compression
                cam_main.azimuth = 135.0
                renderer.update_scene(data, camera=cam_main)
                rgb_hi = Image.fromarray(renderer.render())
                rgb_3d = rgb_hi.resize((vp_w, vp_h), resample=Image.Resampling.LANCZOS)

                inset_renderer.update_scene(data, camera=cam_top)
                rgb_top = Image.fromarray(inset_renderer.render()).resize(
                    (inset_w, inset_h), resample=Image.Resampling.LANCZOS
                )

                canvas = Image.new("RGB", (canvas_w, canvas_h), BG_DARK)
                draw = ImageDraw.Draw(canvas)

                # Header bar
                draw.rectangle([0, 0, canvas_w, 50], fill=(15, 23, 42))
                draw.line([0, 50, canvas_w, 50], fill=BORDER, width=1)
                draw.ellipse([18, 19, 30, 31], fill=RED if last_status["active_fault"] else GREEN)
                draw.text(
                    (38, 10),
                    "Invisible Factory — pan_tilt_v01 Live Digital Twin Simulation",
                    fill=TEXT_MAIN,
                    font=f_title,
                )
                draw.text(
                    (38, 30),
                    "C11 HAL Firmware (1000 Hz) <-> MuJoCo 4.2 RK4 + Proto3 MCAP Telemetry",
                    fill=TEXT_MUTED,
                    font=f_sub,
                )

                # Phase pill on top-right
                pill_w = 452
                pill_x = canvas_w - pill_w - 16
                draw.rounded_rectangle(
                    [pill_x, 11, canvas_w - 16, 40],
                    radius=8,
                    fill=(badge_rgb[0] // 5, badge_rgb[1] // 5, badge_rgb[2] // 5),
                    outline=badge_rgb,
                    width=2,
                )
                draw.text((pill_x + 12, 18), phase_title, fill=TEXT_MAIN, font=f_badge)

                # Left 3D Viewport Card
                vx, vy = 16, 64
                draw.rounded_rectangle(
                    [vx - 2, vy - 2, vx + vp_w + 2, vy + vp_h + 2],
                    radius=10,
                    fill=PANEL_BG,
                    outline=RED if last_status["active_fault"] else BORDER,
                    width=2,
                )
                canvas.paste(rgb_3d, (vx, vy))

                # Top-down ortho inset inside 3D viewport
                ix, iy = vx + vp_w - inset_w - 10, vy + 10
                draw.rectangle(
                    [ix - 2, iy - 2, ix + inset_w + 2, iy + inset_h + 2],
                    fill=BG_DARK,
                    outline=BORDER,
                )
                canvas.paste(rgb_top, (ix, iy))
                draw.text((ix + 6, iy + 4), "TOP-DOWN (JNT_pan_z)", fill=TEXT_MUTED, font=f_small)

                # 3D Viewport HUD overlay bottom-left
                draw.rounded_rectangle(
                    [vx + 10, vy + vp_h - 60, vx + 335, vy + vp_h - 10],
                    radius=7,
                    fill=(15, 23, 42),
                    outline=BORDER,
                )
                draw.text(
                    (vx + 18, vy + vp_h - 53),
                    f"t = {sim_t:5.2f} s  |  MCAP Frame #{seq:03d}  |  Mass: 0.735 kg + 0.50 kg",
                    fill=TEXT_MAIN,
                    font=f_small,
                )
                draw.text(
                    (vx + 18, vy + vp_h - 36),
                    "Meshes: build123d STEP/STL (PETG-GF + Al 6061-T6)",
                    fill=CYAN,
                    font=f_small,
                )

                # Fault banner overlay inside 3D view when Stage 6 fault is active
                is_fault = int(last_status["active_fault"]) != 0
                if is_fault:
                    draw.rounded_rectangle(
                        [vx + 12, vy + 12, vx + 356, vy + 54],
                        radius=7,
                        fill=(69, 10, 10),
                        outline=RED,
                        width=2,
                    )
                    draw.text(
                        (vx + 22, vy + 18),
                        "INTERLOCK TRIPPED: FAULT_JOINT_JAM_OVERCURRENT",
                        fill=(254, 202, 202),
                        font=f_small,
                    )
                    draw.text(
                        (vx + 22, vy + 33),
                        "PWM High-Z Latched (<1 ms) · Motor Torque = 0.000 Nm",
                        fill=TEXT_MAIN,
                        font=f_small,
                    )

                # Right-side Telemetry & Oscilloscope Console
                rx = vx + vp_w + 16
                rw = canvas_w - rx - 16

                # 4 KPI Cards (2x2 grid)
                card_w = (rw - 10) // 2
                card_h = 64
                util_pct = 100.0 * max(abs(last_efforts[0]), abs(last_efforts[1])) / 1.53
                cards = [
                    (
                        "JNT_pan_z (Base Yaw)",
                        f"{pan_deg:+6.1f}°",
                        f"target {targets['pan']:+5.1f}°  |  {last_efforts[0]:+.2f} Nm",
                        CYAN,
                    ),
                    (
                        "JNT_tilt_y (Yoke Pitch)",
                        f"{tilt_deg:+6.1f}°",
                        f"target {targets['tilt']:+5.1f}°  |  {last_efforts[1]:+.2f} Nm",
                        ORANGE,
                    ),
                    (
                        "Actuator Utilization",
                        f"{util_pct:5.1f}%",
                        "rated 1.53 Nm  |  budget <= 70%",
                        GREEN if util_pct <= 70.0 else RED,
                    ),
                    (
                        "Safety & 24V Bus",
                        "FAULT_JAM" if is_fault else "ACTIVE_OK",
                        (
                            f"VBUS {last_status['bus_voltage_v']:.1f} V  |  "
                            f"Safety={'ON' if last_status['safety_enabled'] else 'OFF'}"
                        ),
                        RED if is_fault else GREEN,
                    ),
                ]
                for c_idx, (c_lbl, c_val, c_sub, c_col) in enumerate(cards):
                    cx = rx + (c_idx % 2) * (card_w + 10)
                    cy = vy + (c_idx // 2) * (card_h + 8)
                    draw.rounded_rectangle(
                        [cx, cy, cx + card_w, cy + card_h],
                        radius=8,
                        fill=CARD_BG,
                        outline=c_col if (c_idx == 3 and is_fault) else BORDER,
                        width=2 if (c_idx == 3 and is_fault) else 1,
                    )
                    draw.text((cx + 10, cy + 5), c_lbl, fill=TEXT_MUTED, font=f_small)
                    draw.text((cx + 10, cy + 20), c_val, fill=c_col, font=f_val)
                    draw.text((cx + 10, cy + 45), c_sub, fill=TEXT_MUTED, font=f_small)

                # Plot 1: Joint Angles (deg) vs time [0 .. 8.4 s]
                p1_y = vy + 2 * (card_h + 8) + 4
                p1_h = 166
                _draw_oscilloscope(
                    draw=draw,
                    box=(rx, p1_y, rx + rw, p1_y + p1_h),
                    title="Joint Position (deg) — Solid: Actual | Dotted: Setpoint",
                    y_min=-80.0,
                    y_max=105.0,
                    y_zero=0.0,
                    duration_s=duration_s,
                    times=hist_t,
                    series=[
                        (hist_pan_tgt, (56, 189, 248), True),
                        (hist_tilt_tgt, (251, 146, 60), True),
                        (hist_pan, CYAN, False),
                        (hist_tilt, ORANGE, False),
                    ],
                    fault_Window=(5.35, 6.75),
                    legend=[("Pan deg", CYAN), ("Tilt deg", ORANGE)],
                    f_label=f_label,
                    f_small=f_small,
                )

                # Plot 2: Actuator Torques (Nm) vs time [0 .. 8.4 s]
                p2_y = p1_y + p1_h + 10
                p2_h = (vy + vp_h) - p2_y
                _draw_oscilloscope(
                    draw=draw,
                    box=(rx, p2_y, rx + rw, p2_y + p2_h),
                    title="Motor Torque (Nm) — Dashed Limit +/-1.04 Nm (68%)",
                    y_min=-1.25,
                    y_max=1.25,
                    y_zero=0.0,
                    duration_s=duration_s,
                    times=hist_t,
                    series=[
                        (hist_pan_trq, CYAN, False),
                        (hist_tilt_trq, ORANGE, False),
                    ],
                    limit_lines=[1.04, -1.04],
                    fault_Window=(5.35, 6.75),
                    legend=[("Pan Nm", CYAN), ("Tilt Nm", ORANGE)],
                    f_label=f_label,
                    f_small=f_small,
                )

                frames.append(canvas)
        finally:
            if recorder is not None:
                recorder.__exit__(None, None, None)
            renderer.close()
            inset_renderer.close()

    out_gif.parent.mkdir(parents=True, exist_ok=True)
    # Shared adaptive palette sampled across key frames to prevent flicker
    sample_strip = Image.new("RGB", (canvas_w, canvas_h * 4))
    for idx, sample_f in enumerate(
        [frames[10], frames[len(frames) // 2], frames[int(len(frames) * 0.72)], frames[-5]]
    ):
        sample_strip.paste(sample_f, (0, idx * canvas_h))
    master_palette = sample_strip.quantize(colors=256, method=Image.Quantize.MEDIANCUT)
    quantized_frames = [
        f.quantize(palette=master_palette, dither=Image.Dither.NONE) for f in frames
    ]
    quantized_frames[0].save(
        out_gif,
        save_all=True,
        append_images=quantized_frames[1:],
        duration=int(1000 / fps),
        loop=0,
        optimize=True,
    )
    return {
        "gif_path": str(out_gif),
        "frames": len(frames),
        "size_kb": round(out_gif.stat().st_size / 1024.0, 1),
    }


def _draw_oscilloscope(
    draw: ImageDraw.ImageDraw,
    box: tuple[int, int, int, int],
    title: str,
    y_min: float,
    y_max: float,
    y_zero: float,
    duration_s: float,
    times: list[float],
    series: list[tuple[list[float], tuple[int, int, int], bool]],
    fault_Window: tuple[float, float],
    legend: list[tuple[str, tuple[int, int, int]]],
    f_label: Any,
    f_small: Any,
    limit_lines: list[float] | None = None,
) -> None:
    x0, y0, x1, y1 = box
    draw.rounded_rectangle([x0, y0, x1, y1], radius=8, fill=PANEL_BG, outline=BORDER, width=1)
    draw.text((x0 + 10, y0 + 6), title, fill=TEXT_MAIN, font=f_small)

    lx = x1 - 156
    for l_txt, l_col in legend:
        draw.rectangle([lx, y0 + 9, lx + 10, y0 + 15], fill=l_col)
        draw.text((lx + 14, y0 + 6), l_txt, fill=TEXT_MUTED, font=f_small)
        lx += 76

    px0, py0, px1, py1 = x0 + 44, y0 + 26, x1 - 12, y1 - 18
    pw, ph = px1 - px0, py1 - py0
    draw.rectangle([px0, py0, px1, py1], fill=(15, 23, 42), outline=(38, 50, 72))

    def _tx(t_val: float) -> float:
        return px0 + (t_val / duration_s) * pw

    def _ty(v_val: float) -> float:
        clamped = max(y_min, min(y_max, v_val))
        return py1 - ((clamped - y_min) / (y_max - y_min)) * ph

    # Shade Stage 6 fault injection window once reached
    if times and times[-1] >= fault_Window[0]:
        fx0 = int(_tx(fault_Window[0]))
        fx1 = int(_tx(min(times[-1], fault_Window[1])))
        if fx1 > fx0:
            draw.rectangle([fx0, py0 + 1, fx1, py1 - 1], fill=(58, 16, 24))

    # Zero axis and grid lines
    yz = int(_ty(y_zero))
    draw.line([px0, yz, px1, yz], fill=(51, 65, 85), width=1)
    draw.text(
        (x0 + 6, int(_ty(y_max)) - 4),
        f"{y_max:+.1f}" if abs(y_max) < 10 else f"{y_max:+.0f}",
        fill=TEXT_MUTED,
        font=f_small,
    )
    draw.text((x0 + 6, yz - 5), " 0", fill=TEXT_MUTED, font=f_small)
    draw.text(
        (x0 + 6, int(_ty(y_min)) - 8),
        f"{y_min:+.1f}" if abs(y_min) < 10 else f"{y_min:+.0f}",
        fill=TEXT_MUTED,
        font=f_small,
    )

    if limit_lines:
        for lim in limit_lines:
            yl = int(_ty(lim))
            for sx in range(px0, px1, 10):
                draw.line([sx, yl, min(px1, sx + 5), yl], fill=(239, 68, 68), width=1)

    for vals, col, dotted in series:
        if len(vals) < 2:
            continue
        pts = [(_tx(t), _ty(v)) for t, v in zip(times, vals, strict=True)]
        if dotted:
            for idx in range(0, len(pts) - 1, 2):
                draw.line(
                    [pts[idx], pts[idx + 1]], fill=(col[0] // 2, col[1] // 2, col[2] // 2), width=1
                )
        else:
            draw.line(pts, fill=col, width=2)

    # Playhead vertical cursor
    if times:
        cx = int(_tx(times[-1]))
        draw.line([cx, py0 + 1, cx, py1 - 1], fill=(148, 163, 184), width=1)


def _parse_calculix_frd(
    frd_path: Path,
) -> tuple[dict[int, np.ndarray], list[tuple[int, int, int, int]], dict[int, float]]:
    """Parse CalculiX 2.21 ASCII `.frd` nodes, C3D4 elements, and nodal Von Mises stress (MPa)."""
    nodes: dict[int, np.ndarray] = {}
    tets: list[tuple[int, int, int, int]] = []
    vm_mpa: dict[int, float] = {}

    lines = frd_path.read_text(encoding="utf-8", errors="replace").splitlines()
    i = 0
    n = len(lines)
    section = ""
    while i < n:
        line = lines[i]
        if line.startswith("    2C"):
            section = "NODES"
            i += 1
            continue
        if line.startswith("    3C"):
            section = "ELEMS"
            i += 1
            continue
        if line.startswith(" -4  STRESS"):
            section = "STRESS"
            i += 1
            continue
        if line.startswith(" -3"):
            section = ""
            i += 1
            continue

        if section == "NODES" and line.startswith(" -1"):
            nid = int(line[3:13])
            x = float(line[13:25])
            y = float(line[25:37])
            z = float(line[37:49])
            nodes[nid] = np.array([x, y, z], dtype=float)
        elif section == "ELEMS" and line.startswith(" -1"):
            if i + 1 < n and lines[i + 1].startswith(" -2"):
                nline = lines[i + 1]
                n1 = int(nline[3:13])
                n2 = int(nline[13:23])
                n3 = int(nline[23:33])
                n4 = int(nline[33:43])
                tets.append((n1, n2, n3, n4))
                i += 2
                continue
        elif section == "STRESS" and line.startswith(" -1"):
            nid = int(line[3:13])
            sxx = float(line[13:25])
            syy = float(line[25:37])
            szz = float(line[37:49])
            sxy = float(line[49:61])
            syz = float(line[61:73])
            szx = float(line[73:85])
            vm = math.sqrt(
                0.5 * ((sxx - syy) ** 2 + (syy - szz) ** 2 + (szz - sxx) ** 2)
                + 3.0 * (sxy**2 + syz**2 + szx**2)
            )
            vm_mpa[nid] = vm
        i += 1
    return nodes, tets, vm_mpa


def _viridis_like(t: float) -> tuple[int, int, int]:
    """Smooth scientific stress colormap (deep navy -> cyan -> emerald -> amber -> crimson)."""
    stops = [
        (0.00, (30, 58, 138)),
        (0.28, (14, 165, 233)),
        (0.55, (34, 197, 94)),
        (0.80, (250, 204, 21)),
        (1.00, (239, 68, 68)),
    ]
    c = max(0.0, min(1.0, t))
    for idx in range(len(stops) - 1):
        t0, rgb0 = stops[idx]
        t1, rgb1 = stops[idx + 1]
        if c <= t1:
            u = (c - t0) / max(1e-9, (t1 - t0))
            return (
                int(round(rgb0[0] + u * (rgb1[0] - rgb0[0]))),
                int(round(rgb0[1] + u * (rgb1[1] - rgb0[1]))),
                int(round(rgb0[2] + u * (rgb1[2] - rgb0[2]))),
            )
    return stops[-1][1]


def _render_fea_mesh_card(
    canvas: Image.Image,
    box: tuple[int, int, int, int],
    frd_path: Path,
    title: str,
    stats_line: str,
    summary_max_vm: float,
    az_deg: float,
    el_deg: float,
) -> None:
    draw = ImageDraw.Draw(canvas)
    x0, y0, x1, y1 = box
    draw.rounded_rectangle([x0, y0, x1, y1], radius=10, fill=PANEL_BG, outline=BORDER, width=1)

    f_hdr = _load_font(14, bold=True)
    f_sub = _load_font(11, mono=True)
    f_small = _load_font(10, mono=True)
    draw.text((x0 + 14, y0 + 10), title, fill=TEXT_MAIN, font=f_hdr)
    draw.text((x0 + 14, y0 + 30), stats_line, fill=CYAN, font=f_sub)

    nodes, tets, vm_mpa = _parse_calculix_frd(frd_path)
    # Extract exterior boundary triangles (appear once across all tetrahedra)
    face_counts: Counter[tuple[int, int, int]] = Counter()
    face_oriented: dict[tuple[int, int, int], tuple[int, int, int]] = {}
    for n1, n2, n3, n4 in tets:
        tet_center = (nodes[n1] + nodes[n2] + nodes[n3] + nodes[n4]) * 0.25
        for a, b, c in ((n1, n2, n3), (n1, n2, n4), (n1, n3, n4), (n2, n3, n4)):
            key = tuple(sorted((a, b, c)))
            face_counts[key] += 1  # type: ignore[index]
            nrm = np.cross(nodes[b] - nodes[a], nodes[c] - nodes[a])
            if float(np.dot(nrm, nodes[a] - tet_center)) < 0.0:
                face_oriented[key] = (a, c, b)  # type: ignore[index]
            else:
                face_oriented[key] = (a, b, c)  # type: ignore[index]

    boundary_tris = [face_oriented[k] for k, cnt in face_counts.items() if cnt == 1]

    # Isometric / rotated 3D projection
    az = math.radians(az_deg)
    el = math.radians(el_deg)
    rz = np.array(
        [[math.cos(az), -math.sin(az), 0.0], [math.sin(az), math.cos(az), 0.0], [0.0, 0.0, 1.0]]
    )
    rx = np.array(
        [[1.0, 0.0, 0.0], [0.0, math.cos(el), -math.sin(el)], [0.0, math.sin(el), math.cos(el)]]
    )
    rot = rx @ rz

    all_pts = np.array(list(nodes.values()))
    center = 0.5 * (all_pts.min(axis=0) + all_pts.max(axis=0))
    proj_nodes: dict[int, np.ndarray] = {nid: rot @ (pt - center) for nid, pt in nodes.items()}
    p_arr = np.array(list(proj_nodes.values()))

    plot_w = (x1 - x0) - 70
    plot_h = (y1 - y0) - 90
    span_x = max(1e-6, float(p_arr[:, 0].max() - p_arr[:, 0].min()))
    span_z = max(1e-6, float(p_arr[:, 2].max() - p_arr[:, 2].min()))
    scale = 0.82 * min(plot_w / span_x, plot_h / span_z)
    cx = x0 + 18 + plot_w * 0.5
    cy = y0 + 56 + plot_h * 0.52

    light_dir = np.array([-0.45, -0.65, 0.61], dtype=float)
    tri_vms = [
        (vm_mpa.get(a, 0.0) + vm_mpa.get(b, 0.0) + vm_mpa.get(c, 0.0)) / 3.0
        for a, b, c in boundary_tris
    ]
    nodal_vmax = max(1e-6, float(np.percentile(tri_vms, 99.5)) if tri_vms else summary_max_vm)

    # Painter's algorithm sorted by depth Y (back-to-front)
    tri_records: list[tuple[float, list[tuple[float, float]], tuple[int, int, int]]] = []
    for (a, b, c), vm_tri in zip(boundary_tris, tri_vms, strict=True):
        pa, pb, pc = proj_nodes[a], proj_nodes[b], proj_nodes[c]
        depth = float((pa[1] + pb[1] + pc[1]) / 3.0)
        nrm = np.cross(pb - pa, pc - pa)
        n_len = float(np.linalg.norm(nrm)) or 1.0
        nrm = nrm / n_len
        shade = 0.65 + 0.35 * abs(float(np.dot(nrm, light_dir)))
        norm_val = min(1.0, (vm_tri / nodal_vmax) ** 0.72)
        base_rgb = _viridis_like(norm_val)
        lit_rgb = (
            min(255, int(base_rgb[0] * shade)),
            min(255, int(base_rgb[1] * shade)),
            min(255, int(base_rgb[2] * shade)),
        )
        pts_2d = [
            (cx + float(pa[0]) * scale, cy - float(pa[2]) * scale),
            (cx + float(pb[0]) * scale, cy - float(pb[2]) * scale),
            (cx + float(pc[0]) * scale, cy - float(pc[2]) * scale),
        ]
        tri_records.append((depth, pts_2d, lit_rgb))

    tri_records.sort(key=lambda item: item[0], reverse=True)
    for _depth, pts_2d, fill_rgb in tri_records:
        draw.polygon(pts_2d, fill=fill_rgb, outline=(20, 30, 48))

    # Colorbar on right of FEA card
    cb_x = x1 - 44
    cb_y0 = y0 + 66
    cb_h = (y1 - y0) - 115
    for row in range(cb_h):
        frac = 1.0 - (row / max(1, cb_h - 1))
        draw.line([cb_x, cb_y0 + row, cb_x + 12, cb_y0 + row], fill=_viridis_like(frac))
    draw.rectangle([cb_x, cb_y0, cb_x + 12, cb_y0 + cb_h], outline=BORDER)
    draw.text((cb_x - 6, cb_y0 - 14), "MPa", fill=TEXT_MUTED, font=f_small)
    draw.text((cb_x + 15, cb_y0 - 3), f"{nodal_vmax:.2f}", fill=TEXT_MAIN, font=f_small)
    draw.text(
        (cb_x + 15, cb_y0 + cb_h // 2 - 5), f"{nodal_vmax * 0.5:.2f}", fill=TEXT_MUTED, font=f_small
    )
    draw.text((cb_x + 15, cb_y0 + cb_h - 10), "0.00", fill=TEXT_MUTED, font=f_small)


def generate_mcad_and_fea_showcase(
    repo_root: Path, fea_frd_dir: Path, out_png: Path
) -> dict[str, Any]:
    """Generate Stage 2 3D CAD + Stage 3 CalculiX 2.21 FEA composite visual."""
    product_root = repo_root / "products/pan_tilt_v01"
    fea_summary = json.loads(
        (product_root / "artifacts/fea/fea_summary.json").read_text(encoding="utf-8")
    )

    model = mujoco.MjModel.from_xml_path(str(product_root / "artifacts/sim/robot.mjcf"))
    model.vis.global_.offwidth = 1200
    model.vis.global_.offheight = 1000
    data = mujoco.MjData(model)
    data.qpos[0] = math.radians(24.0)
    data.qpos[1] = math.radians(28.0)
    mujoco.mj_forward(model, data)

    cad_w, cad_h = 430, 294
    renderer = mujoco.Renderer(model, height=cad_h * 2, width=cad_w * 2)
    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultFreeCamera(model, cam)
    cam.lookat[:] = [0.0, 0.0, 0.095]
    cam.distance = 0.355
    cam.elevation = -21.0
    cam.azimuth = 136.0
    renderer.update_scene(data, camera=cam)
    cad_img = Image.fromarray(renderer.render()).resize(
        (cad_w, cad_h), resample=Image.Resampling.LANCZOS
    )
    renderer.close()

    w, h = 1280, 540
    canvas = Image.new("RGB", (w, h), BG_DARK)
    draw = ImageDraw.Draw(canvas)
    f_title = _load_font(16, bold=True)
    f_sub = _load_font(12, mono=True)
    f_small = _load_font(11, mono=True)

    # Header
    draw.rectangle([0, 0, w, 52], fill=(15, 23, 42))
    draw.line([0, 52, w, 52], fill=BORDER, width=1)
    draw.text(
        (20, 9),
        (
            "pan_tilt_v01 — Stage 2 Parametric 3D MCAD (build123d) "
            "& Stage 3 Linear Static FEA (CalculiX 2.21)"
        ),
        fill=TEXT_MAIN,
        font=f_title,
    )
    draw.text(
        (20, 31),
        (
            "Watertight B-Rep: 6/6 parts · Dry Mass: 0.735 kg (<= 1.20 kg budget) · "
            "0 Interferences · 121/121 Collision-Free Workspace · Worst-Case 1.53 Nm Stall FEA"
        ),
        fill=TEXT_MUTED,
        font=f_sub,
    )

    # Left Card: Stage 2 Shaded CAD + Callouts
    lx, ly = 16, 66
    lw, lh = 446, 458
    draw.rounded_rectangle([lx, ly, lx + lw, ly + lh], radius=10, fill=PANEL_BG, outline=BORDER)
    draw.text(
        (lx + 14, ly + 10),
        "Stage 2 · build123d Master Geometry",
        fill=TEXT_MAIN,
        font=_load_font(14, bold=True),
    )
    draw.text(
        (lx + 14, ly + 30),
        "116 x 132.5 x 135 mm envelope · SHA-256 locked",
        fill=CYAN,
        font=f_small,
    )
    canvas.paste(cad_img, (lx + 8, ly + 48))

    callouts = [
        (lx + 16, ly + 356, "Payload: 0.50 kg Camera/Sensor + Al 6061 Plate", GREEN),
        (lx + 16, ly + 375, "JNT_tilt_y (Z=115 mm): -45°..+90° · 5:1 BLDC", ORANGE),
        (lx + 16, ly + 394, "JNT_pan_z  (Z=65 mm): ±170° · Ø24 mm Cable Bore", CYAN),
        (lx + 16, ly + 413, "Base (PETG-GF): 70x70 mm PCB Bay + 2.4GHz Window", TEXT_MUTED),
    ]
    draw.rounded_rectangle(
        [lx + 10, ly + 348, lx + lw - 10, ly + 448], radius=8, fill=(15, 23, 42), outline=BORDER
    )
    for cx_t, cy_t, txt, col in callouts:
        draw.text((cx_t, cy_t), txt, fill=col, font=f_small)

    # Middle Card: CalculiX FEA pan_yoke
    py_stats = fea_summary["parts"]["pan_yoke"]
    _render_fea_mesh_card(
        canvas=canvas,
        box=(476, 66, 868, 524),
        frd_path=fea_frd_dir / "pan_yoke_stall.frd",
        title="Stage 3 FEA · pan_yoke (Al 6061-T6)",
        stats_line=(
            f"Gauss peak = {py_stats['max_von_mises_mpa']:.2f} MPa  |  "
            f"SF = {py_stats['safety_factor']:.2f} (>= 2.0)"
        ),
        summary_max_vm=float(py_stats["max_von_mises_mpa"]),
        az_deg=42.0,
        el_deg=24.0,
    )
    draw.text(
        (490, 498),
        (
            f"3,552 C3D4 tets · 34.0 N stall load · "
            f"u_max = {py_stats['max_displacement_mm'] * 1000:.2f} um"
        ),
        fill=TEXT_MUTED,
        font=f_small,
    )

    # Right Card: CalculiX FEA tilt_bracket
    tb_stats = fea_summary["parts"]["tilt_bracket"]
    _render_fea_mesh_card(
        canvas=canvas,
        box=(882, 66, 1264, 524),
        frd_path=fea_frd_dir / "tilt_bracket_stall.frd",
        title="Stage 3 FEA · tilt_bracket (Al 6061-T6)",
        stats_line=(
            f"Gauss peak = {tb_stats['max_von_mises_mpa']:.2f} MPa  |  "
            f"SF = {tb_stats['safety_factor']:.2f} (>= 2.0)"
        ),
        summary_max_vm=float(tb_stats["max_von_mises_mpa"]),
        az_deg=38.0,
        el_deg=24.0,
    )
    draw.text(
        (896, 498),
        (
            f"4,222 C3D4 tets · Yield 276 MPa · "
            f"u_max = {tb_stats['max_displacement_mm'] * 1000:.2f} um"
        ),
        fill=TEXT_MUTED,
        font=f_small,
    )

    out_png.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(out_png, optimize=True)
    return {"png_path": str(out_png), "size_kb": round(out_png.stat().st_size / 1024.0, 1)}


def _t(
    x: int,
    y: int,
    fill: str,
    size: float | int,
    text: str,
    weight: str = "",
    mono: bool = True,
) -> str:
    ff = (
        "SFMono-Regular,Menlo,Consolas,monospace"
        if mono
        else "-apple-system,Segoe UI,Roboto,Helvetica,sans-serif"
    )
    fw = f' font-weight="{weight}"' if weight else ""
    return (
        f'<text x="{x}" y="{y}" fill="{fill}" font-family="{ff}" '
        f'font-size="{size}"{fw}>{html.escape(text)}</text>'
    )


def generate_e2e_pipeline_svg(out_svg: Path) -> dict[str, Any]:
    """Write a razor-sharp vector SVG visualizing the 6-stage `pan_tilt_v01` end-to-end flow."""
    stages = [
        (
            "STAGE 1 · Spec & Codegen",
            "Pydantic v2 + Jinja2 + protoc",
            "• JSON Schema & SI check",
            "• Bus & GPIO conflict scan",
            "Compiled Outputs:",
            ["icd_pins.h / icd_limits.h", "telemetry_wire.c/.h (C11)", "telemetry_pb2.py + params"],
            "PASS · GATE 1",
            "0 errors · 29 pins clean",
        ),
        (
            "STAGE 2 · Parametric CAD",
            "build123d + trimesh B-Rep",
            "• 6 parametric 3D solids",
            "• PCB bay & RF window check",
            "Git-LFS Neutral Outputs:",
            ["pan_tilt_assembly.step/.glb", "COL_*.stl convex hulls", "mass_properties.json"],
            "PASS · GATE 2",
            "0.735/1.20 kg · 0 clashes",
        ),
        (
            "STAGE 3 · Dynamics & FEA",
            "MuJoCo 4.2 + Gmsh/CalculiX",
            "• CAD->MJCF auto-compile",
            "• 121-pt collision & sizing",
            "Physics & Stress Outputs:",
            [
                "artifacts/sim/robot.mjcf",
                "actuator_sizing.json (21.5%)",
                "fea_summary.json (34 N stall)",
            ],
            "PASS · GATE 3",
            "100% reach · SF = 119.14",
        ),
        (
            "STAGE 4 · ECAD & Harness",
            "kicad-cli 9 + WireViz",
            "• Headless ERC/DRC + net diff",
            "• V/I/P derating & AWG check",
            "Electrical Outputs:",
            [
                "netlist.xml · bom.csv · pcb.step",
                "pan_tilt_harness.svg (5 looms)",
                "breadboard_viewer.html",
            ],
            "PASS · GATE 4",
            "0 ERC · 29/29 pins · 0 derate",
        ),
        (
            "STAGE 5 · Firmware & Twin",
            "C11 HAL + FastAPI + Viser",
            "• HAL isolation + cppcheck",
            "• Bit-exact C<->Py proto3",
            "Software Outputs:",
            [
                "ESP32-S3 HAL + libpan_tilt_core",
                "FastAPI /api/v1/telemetry",
                "Viser 3D Twin + MCAP logger",
            ],
            "PASS · GATE 5",
            "gcc -Werror · 100% wire match",
        ),
        (
            "STAGE 6 · SiL & HIL Evals",
            "Closed-Loop C11 <-> MuJoCo",
            "• 3 nominal trajectories",
            "• 5 hardware fault interlocks",
            "Verification Outputs:",
            [
                "traceability_report.json",
                "sil_step_response.svg/.mcap",
                "hil_report.json (HITL gated)",
            ],
            "PASS · GATE 6",
            "8/8 SiL · 206/407 ms settle",
        ),
    ]

    card_w = 212
    gap = 14
    x_start = 24
    total_w = x_start * 2 + 6 * card_w + 5 * gap

    fan_arrows: list[str] = []
    stage_groups: list[str] = []
    horiz_arrows: list[str] = []

    for idx, (st_hdr, tool, b1, b2, out_hdr, outs, g_title, g_sub) in enumerate(stages):
        sx = x_start + idx * (card_w + gap)
        cx = sx + card_w // 2
        fan_arrows.append(
            f'  <line x1="{cx}" y1="134" x2="{cx}" y2="162" '
            'stroke="#38bdf8" stroke-width="1.6" marker-end="url(#arrowCyan)"/>'
        )
        if idx < 5:
            ax0 = sx + card_w
            ax1 = ax0 + gap - 2
            horiz_arrows.append(
                f'  <line x1="{ax0}" y1="289" x2="{ax1}" y2="289" '
                'stroke="#38bdf8" stroke-width="1.5" marker-end="url(#arrowCyan)"/>'
            )
        card_lines = [
            f'  <g transform="translate({sx},166)">',
            f'    <rect width="{card_w}" height="246" rx="10" '
            'fill="#162033" stroke="#334155" stroke-width="1.4"/>',
            f'    <rect width="{card_w}" height="32" rx="10" fill="#1e293b"/>',
            f"    {_t(12, 21, '#38bdf8', 11.5, st_hdr, '700')}",
            f"    {_t(12, 52, '#e2e8f0', 12, tool, '600', mono=False)}",
            f"    {_t(12, 74, '#94a3b8', 10.2, b1)}",
            f"    {_t(12, 92, '#94a3b8', 10.2, b2)}",
            f"    {_t(12, 116, '#cbd5e1', 10.5, out_hdr, '700')}",
            f"    {_t(12, 134, '#94a3b8', 9.8, outs[0])}",
            f"    {_t(12, 150, '#94a3b8', 9.8, outs[1])}",
            f"    {_t(12, 166, '#94a3b8', 9.8, outs[2])}",
            f'    <rect x="10" y="186" width="{card_w - 20}" height="48" rx="7" '
            'fill="#052e16" stroke="#22c55e" stroke-width="1.2"/>',
            f"    {_t(18, 204, '#4ade80', 10.5, g_title, '700')}",
            f"    {_t(18, 222, '#dcfce7', 9.8, g_sub)}",
            "  </g>",
        ]
        stage_groups.append("\n".join(card_lines))

    inner_w = total_w - 2 * x_start
    left_plane_w = 656
    right_gov_x = x_start + left_plane_w + 16
    right_gov_w = inner_w - left_plane_w - 16
    iter_x = total_w - x_start - 208

    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{total_w}" height="530" '
        f'viewBox="0 0 {total_w} 530">',
        "  <defs>",
        '    <linearGradient id="bgGrad" x1="0" y1="0" x2="1" y2="1">',
        '      <stop offset="0%" stop-color="#0b1220"/>',
        '      <stop offset="100%" stop-color="#111c33"/>',
        "    </linearGradient>",
        '    <linearGradient id="ssotGrad" x1="0" y1="0" x2="1" y2="0">',
        '      <stop offset="0%" stop-color="#0c4a6e"/>',
        '      <stop offset="50%" stop-color="#1e3a8a"/>',
        '      <stop offset="100%" stop-color="#0c4a6e"/>',
        "    </linearGradient>",
        '    <marker id="arrowCyan" viewBox="0 0 10 10" refX="8" refY="5" '
        'markerWidth="6" markerHeight="6" orient="auto-start-reverse">',
        '      <path d="M 0 1 L 10 5 L 0 9 z" fill="#38bdf8"/>',
        "    </marker>",
        "  </defs>",
        f'  <rect width="{total_w}" height="530" rx="14" '
        'fill="url(#bgGrad)" stroke="#334155" stroke-width="1.5"/>',
        "  "
        + _t(
            x_start,
            34,
            "#f8fafc",
            19,
            "pan_tilt_v01 — End-to-End Deterministic Cyber-Physical Factory Pipeline (Stages 1–6)",
            "700",
            mono=False,
        ),
        "  "
        + _t(
            x_start,
            54,
            "#94a3b8",
            12,
            "One canonical specification compiles & gates Mechanical CAD, MuJoCo Dynamics, "
            "CalculiX FEA, KiCad 9 ECAD, C11 Firmware, and Live 3D Digital Twin",
        ),
        f'  <rect x="{x_start}" y="70" width="{inner_w}" height="64" rx="10" '
        'fill="url(#ssotGrad)" stroke="#38bdf8" stroke-width="1.6"/>',
        "  " + _t(x_start + 18, 95, "#38bdf8", 12, "SINGLE SOURCE OF TRUTH (SSOT)", "700"),
        "  "
        + _t(
            x_start + 258,
            95,
            "#f8fafc",
            13.5,
            "products/pan_tilt_v01/spec/icd.yaml  +  requirements.yaml  +  "
            "contracts/telemetry.proto",
            "700",
        ),
        "  "
        + _t(
            x_start + 18,
            118,
            "#cbd5e1",
            11.2,
            "SI Units: mm · kg · deg · Nm · V · A · Hz  |  SHA-256: 47884ae4…  |  "
            "2-DOF Gimbal · 24V DRV8316 FOC · ESP32-S3 · Dual 14-bit AS5048A SPI",
        ),
        f'  <rect x="{iter_x}" y="81" width="194" height="42" rx="7" '
        'fill="#0f172a" stroke="#f59e0b" stroke-width="1.3"/>',
        f"  {_t(iter_x + 12, 99, '#fbbf24', 11, 'factory diff / iterate', '700')}",
        f"  {_t(iter_x + 12, 115, '#94a3b8', 10, 'Cascades KPI deltas + ledger')}",
        *fan_arrows,
        *stage_groups,
        *horiz_arrows,
        f'  <rect x="{x_start}" y="428" width="{left_plane_w}" height="82" rx="10" '
        'fill="#131c31" stroke="#38bdf8" stroke-dasharray="5,3" stroke-width="1.3"/>',
        "  "
        + _t(
            x_start + 16,
            450,
            "#38bdf8",
            11.5,
            "TWO-PLANE EXECUTION ARCHITECTURE (R-01 MITIGATION)",
            "700",
        ),
        "  "
        + _t(
            x_start + 16,
            471,
            "#e2e8f0",
            10.2,
            "Authoring Plane: Scoped Read-Only MCPs (<= 40 tools: build123d_mcp, kicad_mcp) "
            "+ Desktop CAD/ECAD",
        ),
        "  "
        + _t(
            x_start + 16,
            491,
            "#94a3b8",
            10.2,
            "Verification Plane: Headless Docker linux/amd64 CI consuming strictly Git "
            "& Git-LFS neutral artifacts",
        ),
        f'  <rect x="{right_gov_x}" y="428" width="{right_gov_w}" height="82" rx="10" '
        'fill="#231815" stroke="#f59e0b" stroke-width="1.4"/>',
        "  "
        + _t(
            right_gov_x + 16,
            450,
            "#fbbf24",
            11.5,
            "HUMAN-IN-THE-LOOP (HITL) GOVERNANCE GATES (EXPLICIT SIGN-OFF REQUIRED)",
            "700",
        ),
        "  "
        + _t(
            right_gov_x + 16,
            471,
            "#fde68a",
            10.2,
            "1. Live Fusion/KiCad writes   2. High-current (24V DRV8316) & 2.4GHz RF PCB "
            "layout commits",
        ),
        "  "
        + _t(
            right_gov_x + 16,
            491,
            "#fcd34d",
            10.2,
            "3. ERC/DRC/FEA warning waivers   4. Physical HIL motor motion   "
            "5. Fab release (factory ecad release)",
        ),
        "</svg>",
        "",
    ]
    out_svg.parent.mkdir(parents=True, exist_ok=True)
    out_svg.write_text("\n".join(parts), encoding="utf-8")
    return {"svg_path": str(out_svg), "size_kb": round(out_svg.stat().st_size / 1024.0, 1)}


def generate_ecad_architecture_svg(out_svg: Path) -> dict[str, Any]:
    """Write a Stage 4 Electrical Architecture, Derating & ESP32-S3 29-Pin Map SVG."""
    parts = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1390" height="440" viewBox="0 0 1390 440">',
        "  <defs>",
        '    <linearGradient id="ecadBg" x1="0" y1="0" x2="1" y2="1">',
        '      <stop offset="0%" stop-color="#0b1220"/>',
        '      <stop offset="100%" stop-color="#111c33"/>',
        "    </linearGradient>",
        '    <marker id="arrPwr" viewBox="0 0 10 10" refX="8" refY="5" '
        'markerWidth="6" markerHeight="6" orient="auto">',
        '      <path d="M 0 1 L 10 5 L 0 9 z" fill="#ef4444"/>',
        "    </marker>",
        '    <marker id="arrSig" viewBox="0 0 10 10" refX="8" refY="5" '
        'markerWidth="6" markerHeight="6" orient="auto">',
        '      <path d="M 0 1 L 10 5 L 0 9 z" fill="#38bdf8"/>',
        "    </marker>",
        "  </defs>",
        '  <rect width="1390" height="440" rx="14" fill="url(#ecadBg)" '
        'stroke="#334155" stroke-width="1.5"/>',
        "  "
        + _t(
            24,
            32,
            "#f8fafc",
            18,
            "pan_tilt_v01 — Stage 4 Semantic ECAD Architecture, Derating Tree & "
            "29-Pin ESP32-S3 Allocation",
            "700",
            mono=False,
        ),
        "  "
        + _t(
            24,
            52,
            "#94a3b8",
            11.5,
            "kicad-cli 9.x Headless ERC (0 errors)  |  100% Netlist-to-ICD Pin Match (29/29)  |  "
            ">=30% V & >=25% I/P Derating (R-03)  |  Offline Bench Breadboard Viewer",
        ),
        '  <g transform="translate(24,72)">',
        '    <rect width="380" height="344" rx="10" fill="#162033" '
        'stroke="#334155" stroke-width="1.4"/>',
        '    <rect width="380" height="32" rx="10" fill="#1e293b"/>',
        f"    {_t(14, 21, '#f87171', 12, '1. DERATED POWER TREE (96 W BUDGET)', '700')}",
        '    <rect x="16" y="48" width="348" height="68" rx="8" '
        'fill="#2a1215" stroke="#ef4444" stroke-width="1.3"/>',
        f"    {_t(28, 68, '#fca5a5', 11.5, 'VBUS_24V (21.6..26.4 V · max 4.0 A · 18 AWG)', '700')}",
        f"    {_t(28, 86, '#e2e8f0', 10.2, '• SMBJ24A TVS Clamp (<= 28.0 V surge ceiling)')}",
        f"    {_t(28, 103, '#94a3b8', 10.2, '• INA226 (I2C 0x40) High-Side V/I/Power + UVLO')}",
        '    <line x1="190" y1="116" x2="190" y2="136" stroke="#ef4444" '
        'stroke-width="1.6" marker-end="url(#arrPwr)"/>',
        '    <rect x="16" y="140" width="348" height="58" rx="8" '
        'fill="#1f1a14" stroke="#f59e0b" stroke-width="1.3"/>',
        f"    {_t(28, 160, '#fcd34d', 11.5, 'VAUX_5V — TI LMR33630 Sync Buck (1.5 A)', '700')}",
        f"    {_t(28, 180, '#cbd5e1', 10.2, '• 36V input rated (30% margin @ 25.2V) · OCP/OVP')}",
        '    <line x1="190" y1="198" x2="190" y2="218" stroke="#ef4444" '
        'stroke-width="1.6" marker-end="url(#arrPwr)"/>',
        '    <rect x="16" y="222" width="348" height="58" rx="8" '
        'fill="#0f241d" stroke="#22c55e" stroke-width="1.3"/>',
        f"    {_t(28, 242, '#86efac', 11.5, 'VLOGIC_3V3 — TI TLV75533 LDO (1.0 A)', '700')}",
        f"    {_t(28, 262, '#cbd5e1', 10.2, '• Powers ESP32-S3, 2x AS5048A, SN65HVD230, TMP117')}",
        '    <rect x="16" y="292" width="348" height="38" rx="7" '
        'fill="#052e16" stroke="#22c55e" stroke-width="1.1"/>',
        f"    {_t(26, 315, '#4ade80', 10, 'R-03 Gate: V <= 0.70*Vmax | I,P <= 0.75*Max', '700')}",
        "  </g>",
        '  <g transform="translate(422,72)">',
        '    <rect width="532" height="344" rx="10" fill="#162033" '
        'stroke="#38bdf8" stroke-width="1.5"/>',
        '    <rect width="532" height="32" rx="10" fill="#1e293b"/>',
        "    "
        + _t(
            14,
            21,
            "#38bdf8",
            12,
            "2. ESP32-S3-WROOM-1 PIN CONTRACT (29 ACTIVE PINS · 0 COLLISIONS)",
            "700",
        ),
        '    <rect x="16" y="46" width="242" height="114" rx="8" '
        'fill="#0f172a" stroke="#38bdf8" stroke-width="1.2"/>',
        f"    {_t(26, 65, '#38bdf8', 11, 'drv_pan (MCPWM0 + ADC + SPI)', '700')}",
        f"    {_t(26, 84, '#cbd5e1', 10, 'GPIO 4,5,6  : PAN_PWM_A/B/C (25kHz)')}",
        f"    {_t(26, 101, '#cbd5e1', 10, 'GPIO 1      : PAN_ISENSE_ADC')}",
        f"    {_t(26, 118, '#cbd5e1', 10, 'GPIO 7,8    : NSLEEP / NFAULT')}",
        f"    {_t(26, 135, '#cbd5e1', 10, 'GPIO 40     : DRV_PAN_CS_N')}",
        '    <rect x="274" y="46" width="242" height="114" rx="8" '
        'fill="#0f172a" stroke="#fb923c" stroke-width="1.2"/>',
        f"    {_t(284, 65, '#fb923c', 11, 'drv_tilt (MCPWM1 + ADC + SPI)', '700')}",
        f"    {_t(284, 84, '#cbd5e1', 10, 'GPIO 9,10,11: TILT_PWM_A/B/C (25kHz)')}",
        f"    {_t(284, 101, '#cbd5e1', 10, 'GPIO 2      : TILT_ISENSE_ADC')}",
        f"    {_t(284, 118, '#cbd5e1', 10, 'GPIO 12,13  : NSLEEP / NFAULT')}",
        f"    {_t(284, 135, '#cbd5e1', 10, 'GPIO 41     : DRV_TILT_CS_N')}",
        '    <rect x="16" y="172" width="242" height="106" rx="8" '
        'fill="#0f172a" stroke="#22c55e" stroke-width="1.2"/>',
        f"    {_t(26, 191, '#4ade80', 11, 'SPI2 (4 MHz) & I2C0 (400 kHz)', '700')}",
        f"    {_t(26, 210, '#cbd5e1', 10, 'GPIO 35..37 : SPI_MOSI / SCK / MISO')}",
        f"    {_t(26, 227, '#cbd5e1', 10, 'GPIO 38,39  : ENC_PAN / TILT_CS_N')}",
        f"    {_t(26, 244, '#cbd5e1', 10, 'GPIO 15,16  : SYS_I2C_SDA / SCL')}",
        f"    {_t(26, 261, '#cbd5e1', 10, 'GPIO 42     : INA226_ALERT_N')}",
        '    <rect x="274" y="172" width="242" height="106" rx="8" '
        'fill="#0f172a" stroke="#eab308" stroke-width="1.2"/>',
        f"    {_t(284, 191, '#facc15', 11, 'TWAI CAN 2.0B, USB & Safety', '700')}",
        f"    {_t(284, 210, '#cbd5e1', 10, 'GPIO 17,18  : CAN_TX / RX (500 kbps)')}",
        f"    {_t(284, 227, '#cbd5e1', 10, 'GPIO 19,20  : Native USB-JTAG D-/D+')}",
        f"    {_t(284, 244, '#fca5a5', 10, 'GPIO 14,21  : SAFETY_EN / ESTOP_IN')}",
        f"    {_t(284, 261, '#cbd5e1', 10, 'GPIO 48     : STATUS_LED')}",
        '    <rect x="16" y="290" width="500" height="40" rx="7" fill="#1e293b" stroke="#475569"/>',
        "    "
        + _t(
            26,
            314,
            "#94a3b8",
            10,
            "Reserved System / Flash / Boot Guard Blocked: GPIOs [0, 3, 26..32, 45, 46]",
        ),
        "  </g>",
        '  <g transform="translate(972,72)">',
        '    <rect width="394" height="344" rx="10" fill="#162033" '
        'stroke="#334155" stroke-width="1.4"/>',
        '    <rect width="394" height="32" rx="10" fill="#1e293b"/>',
        f"    {_t(14, 21, '#4ade80', 12, '3. ACTUATORS, HARNESS & BENCH', '700')}",
        '    <rect x="16" y="48" width="362" height="82" rx="8" fill="#0f172a" stroke="#334155"/>',
        f"    {_t(28, 68, '#f8fafc', 11, '2x TI DRV8316 -> Dual 5:1 Gimbal BLDC', '700')}",
        f"    {_t(28, 87, '#94a3b8', 10.2, '• 20 AWG Silicone 3-Phase Looms (11A rated vs 2.5A)')}",
        f"    {_t(28, 104, '#94a3b8', 10.2, '• Peak utilization: 21.5% RMS / 5.0 W electrical')}",
        f"    {_t(28, 120, '#38bdf8', 10, '• Tilt loom routed via Ø24 mm hollow pan bore')}",
        '    <rect x="16" y="142" width="362" height="74" rx="8" fill="#0f172a" stroke="#334155"/>',
        f"    {_t(28, 162, '#f8fafc', 11, '2x AS5048A 14-Bit Magnetic Encoders', '700')}",
        f"    {_t(28, 181, '#94a3b8', 10.2, '• 0.022 deg resolution · 26 AWG shielded JST-GH')}",
        f"    {_t(28, 199, '#94a3b8', 10.2, '• CRC dropout interlock latches PWM High-Z <10 ms')}",
        '    <rect x="16" y="228" width="362" height="102" rx="8" '
        'fill="#0c2438" stroke="#38bdf8" stroke-width="1.2"/>',
        f"    {_t(28, 249, '#38bdf8', 11, 'Dual Stage 4 Build Targets from 1 ICD:', '700')}",
        f"    {_t(28, 269, '#e2e8f0', 10.2, '1. Custom PCB: pan_tilt_controller.kicad_sch')}",
        f"    {_t(28, 287, '#e2e8f0', 10.2, '   + 70x70x1.6 mm pcb.step inside base_housing')}",
        f"    {_t(28, 305, '#e2e8f0', 10.2, '2. Bench Prototype: breadboard_viewer.html')}",
        "    "
        + _t(
            28,
            321,
            "#94a3b8",
            9.8,
            "   (ESP32-S3-DevKitC-1 J1/J3 pin spotlight + checklist)",
        ),
        "  </g>",
        '  <line x1="404" y1="244" x2="420" y2="244" stroke="#ef4444" '
        'stroke-width="1.6" marker-end="url(#arrPwr)"/>',
        '  <line x1="954" y1="244" x2="970" y2="244" stroke="#38bdf8" '
        'stroke-width="1.6" marker-end="url(#arrSig)"/>',
        "</svg>",
        "",
    ]
    out_svg.parent.mkdir(parents=True, exist_ok=True)
    out_svg.write_text("\n".join(parts), encoding="utf-8")
    return {"svg_path": str(out_svg), "size_kb": round(out_svg.stat().st_size / 1024.0, 1)}


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate README media assets for pan_tilt_v01")
    parser.add_argument(
        "--repo-root",
        type=Path,
        default=Path(__file__).resolve().parents[1],
        help="Target repository / worktree root",
    )
    parser.add_argument(
        "--fea-frd-dir",
        type=Path,
        default=None,
        help="Directory containing CalculiX .frd files",
    )
    parser.add_argument(
        "--skip-gif",
        action="store_true",
        help="Skip regenerating the Digital Twin GIF (fast SVG-only update)",
    )
    args = parser.parse_args()
    repo_root: Path = args.repo_root.resolve()
    assets_dir = repo_root / "docs/assets"
    frd_dir = (
        args.fea_frd_dir.resolve()
        if args.fea_frd_dir is not None
        else repo_root / "products/pan_tilt_v01/artifacts/fea"
    )

    svg_info = generate_e2e_pipeline_svg(assets_dir / "pan_tilt_e2e_pipeline.svg")
    print("Generated pipeline SVG:", json.dumps(svg_info))

    ecad_info = generate_ecad_architecture_svg(assets_dir / "pan_tilt_ecad_architecture.svg")
    print("Generated ECAD architecture SVG:", json.dumps(ecad_info))

    if not args.skip_gif:
        twin_info = record_digital_twin_gif(repo_root, assets_dir / "pan_tilt_digital_twin.gif")
        print("Recorded Digital Twin GIF:", json.dumps(twin_info))

    if (frd_dir / "pan_yoke_stall.frd").is_file() and (
        frd_dir / "tilt_bracket_stall.frd"
    ).is_file():
        fea_info = generate_mcad_and_fea_showcase(
            repo_root, frd_dir, assets_dir / "pan_tilt_mcad_and_fea.png"
        )
        print("Generated MCAD & FEA showcase PNG:", json.dumps(fea_info))
    else:
        print(f"[skip] CalculiX .frd files not found in {frd_dir}")


if __name__ == "__main__":
    main()
