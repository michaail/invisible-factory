"""Generic live interactive Viser 3D Digital Twin for any Physical Factory product (`P2-D01`).

Dynamically loads `<product>/spec/icd.yaml`, `<product>/artifacts/mcad/mass_properties.json`,
`<product>/artifacts/sim/robot.mjcf`, and the product's compiled C11 firmware via
`evals/sil/sil_runner.py:create_twin_controller`, supporting revolute, prismatic, and
underactuated/passive kinematic chains in any desktop browser (`http://localhost:8080`).
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path
from typing import Any

from factory.icd.validator import load_and_validate_icd
from factory.plugins.profiles import resolve_domain_profile
from factory.plugins.registry import get_default_registry

MATERIAL_COLORS_RGBA: dict[str, tuple[int, int, int, int]] = {
    "PETG_GF": (51, 61, 74, 255),
    "PLA_MATTE": (220, 216, 208, 225),
    "Al_6061_T6": (190, 198, 210, 255),
    "BLDC_COTS_EQ": (31, 31, 36, 255),
    "STEEL_304": (140, 148, 160, 255),
    "BRASS_C360": (218, 165, 32, 255),
}

LINK_ACCENT_PALETTE: tuple[tuple[int, int, int, int], ...] = (
    (56, 133, 214, 255),
    (230, 122, 41, 255),
    (41, 173, 133, 255),
)


def _quat_from_axis_angle(axis: list[float], rad: float) -> tuple[float, float, float, float]:
    ax, ay, az = float(axis[0]), float(axis[1]), float(axis[2])
    norm = math.sqrt(ax * ax + ay * ay + az * az) or 1.0
    ax, ay, az = ax / norm, ay / norm, az / norm
    half = rad * 0.5
    s = math.sin(half)
    return (math.cos(half), ax * s, ay * s, az * s)


def run_viser_digital_twin(
    product_root: Path,
    host: str = "127.0.0.1",
    port: int = 8080,
    record_mcap: Path | None = None,
    headless_steps: int | None = None,
) -> dict[str, Any]:
    """Launch the interactive Viser 3D digital twin for any product workspace."""
    import trimesh  # type: ignore[import-not-found]
    import viser  # type: ignore[import-not-found]

    from cloud.twin.mcap_logger import FactoryMcapRecorder

    icd, _req, issues = load_and_validate_icd(
        product_root / "spec/icd.yaml", repo_root=product_root
    )
    if issues:
        raise RuntimeError(f"ICD invalid for {product_root}: {issues[0].message}")

    profile = resolve_domain_profile(icd)
    eval_plugin = get_default_registry().get_eval(profile.eval_runner_id)
    controller = eval_plugin.create_viser_bridge(product_root, icd)

    mcad_dir = product_root / "artifacts/mcad"
    mp: dict[str, Any] = json.loads((mcad_dir / "mass_properties.json").read_text(encoding="utf-8"))
    joints = icd.kinematic_chain.joints

    # 0-DOF non-kinematic products (e.g., smart-lighting) run without MuJoCo
    if not joints:
        return _run_static_domain_viser_twin(
            product_root=product_root,
            icd=icd,
            mp=mp,
            controller=controller,
            host=host,
            port=port,
            record_mcap=record_mcap,
            headless_steps=headless_steps,
        )

    import mujoco  # type: ignore[import-not-found]

    mjcf_path = product_root / "artifacts/sim/robot.mjcf"
    model = mujoco.MjModel.from_xml_path(str(mjcf_path))
    data = mujoco.MjData(model)
    dt = float(model.opt.timestep)

    # Seed small initial tilt on passive/underactuated joints so live balance is visible immediately
    has_passive = any(not j.actuated for j in joints)
    for idx, j in enumerate(joints):
        if not j.actuated and j.type == "revolute":
            data.qpos[idx] = math.radians(5.0)
    mujoco.mj_forward(model, data)

    server = viser.ViserServer(host=host, port=port)
    server.scene.set_up_direction("+z")
    grid_span = max(
        0.5,
        max(
            icd.mechanical_interfaces.envelope_mm.x,
            icd.mechanical_interfaces.envelope_mm.y,
        )
        / 1000.0
        * 2.2,
    )
    server.scene.add_grid("/grid", width=grid_span, height=grid_span, cell_size=0.05)

    def _load_mm_mesh(part_rec: dict[str, Any], link_idx: int = 0) -> Any:
        name = str(part_rec["name"])
        mesh = trimesh.load_mesh(str(mcad_dir / f"{name}.stl"))
        mesh.apply_scale(0.001)
        if link_idx > 0 and str(part_rec.get("material", "")) == "Al_6061_T6":
            rgba = LINK_ACCENT_PALETTE[(link_idx - 1) % len(LINK_ACCENT_PALETTE)]
        else:
            rgba = MATERIAL_COLORS_RGBA.get(str(part_rec.get("material", "")), (160, 170, 185, 255))
        mesh.visual.face_colors = rgba
        return mesh

    parts_by_link: dict[str, list[dict[str, Any]]] = {}
    for p in mp["parts"]:
        parts_by_link.setdefault(str(p["link_name"]), []).append(p)

    # Mount static base parts
    for p in parts_by_link.get("base", []):
        server.scene.add_mesh_trimesh(f"/base/{p['name']}", _load_mm_mesh(p, link_idx=0))

    # Build kinematic joint frame hierarchy dynamically from ICD
    link_path_map: dict[str, str] = {"base": "/base"}
    link_origin_m: dict[str, tuple[float, float, float]] = {"base": (0.0, 0.0, 0.0)}
    joint_frames: list[tuple[Any, Any, tuple[float, float, float]]] = []

    for j_idx, j in enumerate(joints):
        parent_path = link_path_map.get(j.parent_link, "/base")
        p_orig = link_origin_m.get(j.parent_link, (0.0, 0.0, 0.0))
        j_orig = (j.origin_mm[0] / 1000.0, j.origin_mm[1] / 1000.0, j.origin_mm[2] / 1000.0)
        rel_pos = (j_orig[0] - p_orig[0], j_orig[1] - p_orig[1], j_orig[2] - p_orig[2])
        frame_path = f"{parent_path}/{j.cad_frame}"
        frame_handle = server.scene.add_frame(
            frame_path,
            position=rel_pos,
            axes_length=0.04,
            axes_radius=0.002,
        )
        link_path_map[j.child_link] = frame_path
        link_origin_m[j.child_link] = j_orig
        joint_frames.append((j, frame_handle, rel_pos))

        for p in parts_by_link.get(j.child_link, []):
            server.scene.add_mesh_trimesh(
                f"{frame_path}/{p['name']}",
                _load_mm_mesh(p, link_idx=j_idx + 1),
                position=(-j_orig[0], -j_orig[1], -j_orig[2]),
            )

    # Render representative payload box on terminal link when nominal payload > 0
    if joints and icd.kinematic_chain.payload_profile.nominal_mass_kg > 0:
        term_link = joints[-1].child_link
        term_path = link_path_map[term_link]
        com_off = icd.kinematic_chain.payload_profile.com_offset_mm
        if not any("bob" in str(p["name"]) for p in parts_by_link.get(term_link, [])):
            server.scene.add_box(
                f"{term_path}/payload_sensor",
                dimensions=(0.070, 0.070, 0.060),
                position=(com_off[0] / 1000.0, com_off[1] / 1000.0, com_off[2] / 1000.0),
                color=(41, 173, 133),
            )

    # Dynamic Interactive Operator Control Console
    sliders: dict[str, Any] = {}
    with server.gui.add_folder(f"{icd.product_metadata.id} Command Console"):
        mode_dd = server.gui.add_dropdown(
            "Control Mode", options=("ACTIVE", "DISABLED"), initial_value="ACTIVE"
        )
        for j in joints:
            if not j.actuated:
                continue
            lim = icd.kinematic_chain.motion_limits[j.id]
            if j.type == "revolute":
                lo = float(lim.min_deg or -90.0) + float(lim.soft_margin_deg)
                hi = float(lim.max_deg or 90.0) - float(lim.soft_margin_deg)
                sliders[j.id] = server.gui.add_slider(
                    f"{j.id} Target (deg)", min=lo, max=hi, step=1.0, initial_value=0.0
                )
            else:
                lo = float(lim.min_mm or -150.0) + float(lim.soft_margin_mm)
                hi = float(lim.max_mm or 150.0) - float(lim.soft_margin_mm)
                sliders[j.id] = server.gui.add_slider(
                    f"{j.id} Target (mm)", min=lo, max=hi, step=2.0, initial_value=0.0
                )
        auto_toggle = server.gui.add_checkbox("Run Auto Demo Trajectory", initial_value=False)
        btn_home = server.gui.add_button("Home / Reset Pose")
        btn_step = server.gui.add_button("Step Setpoint")
        btn_push = (
            server.gui.add_button("Apply Pendulum Push (+0.8 rad/s)") if has_passive else None
        )

    with server.gui.add_folder("Safety & Fault Injection (Stage 6)"):
        estop_cb = server.gui.add_checkbox("Hardware E-Stop Asserted", initial_value=False)
        jam_cb = server.gui.add_checkbox("Inject Overcurrent / Jam", initial_value=False)
        enc_drop_cb = server.gui.add_checkbox("Inject Encoder SPI Dropout", initial_value=False)
        brownout_cb = server.gui.add_checkbox("Inject 24 V Brownout (19.5 V)", initial_value=False)
        can_loss_cb = server.gui.add_checkbox("Drop CAN Heartbeat (>250 ms)", initial_value=False)
        btn_clear = server.gui.add_button("Clear Latched Faults")

    with server.gui.add_folder("Live Telemetry (SI Units)"):
        telemetry_md = server.gui.add_markdown("Initializing digital twin...")

    state_flags = {"clear": False, "reset_sim": False, "push": False}

    @btn_home.on_click
    def _on_home(_event: Any) -> None:
        auto_toggle.value = False
        for s in sliders.values():
            s.value = 0.0
        if has_passive:
            state_flags["reset_sim"] = True

    @btn_step.on_click
    def _on_step(_event: Any) -> None:
        auto_toggle.value = False
        for j in joints:
            if j.id in sliders:
                lim = icd.kinematic_chain.motion_limits[j.id]
                if j.type == "prismatic":
                    sliders[j.id].value = round(0.45 * float(lim.max_mm or 150.0), 1)
                else:
                    sliders[j.id].value = round(0.50 * float(lim.max_deg or 90.0), 1)

    if btn_push is not None:

        @btn_push.on_click
        def _on_push(_event: Any) -> None:
            state_flags["push"] = True

    @btn_clear.on_click
    def _on_clear(_event: Any) -> None:
        estop_cb.value = False
        jam_cb.value = False
        enc_drop_cb.value = False
        brownout_cb.value = False
        can_loss_cb.value = False
        state_flags["clear"] = True

    recorder: FactoryMcapRecorder | None = None
    if record_mcap is not None and FactoryMcapRecorder.is_available():
        recorder = FactoryMcapRecorder(record_mcap, topic_prefix=f"/{icd.product_metadata.id}")
        recorder.__enter__()

    seq = 0
    sim_steps_per_frame = max(1, int(round((1.0 / 60.0) / dt)))
    total_steps = 0
    last_efforts: list[float] = [0.0] * sum(1 for j in joints if j.actuated)
    last_status: dict[str, Any] = {"markdown": "", "active_fault": 0, "safety_enabled": True}

    try:
        while True:
            t_frame_start = time.perf_counter()
            if state_flags["reset_sim"]:
                mujoco.mj_resetData(model, data)
                for idx, j in enumerate(joints):
                    if not j.actuated and j.type == "revolute":
                        data.qpos[idx] = math.radians(5.0)
                controller.reset()
                state_flags["reset_sim"] = False
            if state_flags["push"]:
                for idx, j in enumerate(joints):
                    if not j.actuated:
                        data.qvel[idx] += 0.8
                state_flags["push"] = False

            for _ in range(sim_steps_per_frame):
                sim_t = float(data.time)
                if auto_toggle.value:
                    targets = controller.auto_targets(sim_t)
                else:
                    targets = {jid: float(s.value) for jid, s in sliders.items()}

                faults = {
                    "estop": bool(estop_cb.value),
                    "jam": bool(jam_cb.value),
                    "enc_drop": bool(enc_drop_cb.value),
                    "brownout": bool(brownout_cb.value),
                    "can_loss": bool(can_loss_cb.value),
                }
                last_efforts, last_status = controller.step(
                    dt=dt,
                    qpos=data.qpos,
                    qvel=data.qvel,
                    targets=targets,
                    faults=faults,
                    enabled=(mode_dd.value == "ACTIVE"),
                    clear_latched=state_flags["clear"],
                )
                state_flags["clear"] = False
                for c_idx, val in enumerate(last_efforts):
                    data.ctrl[c_idx] = float(val)
                mujoco.mj_step(model, data)
                total_steps += 1
                if headless_steps is not None and total_steps >= headless_steps:
                    break

            for idx, (j, frame_handle, rel_pos) in enumerate(joint_frames):
                q = float(data.qpos[idx])
                if j.type == "revolute":
                    frame_handle.wxyz = _quat_from_axis_angle(j.axis, q)
                else:
                    frame_handle.position = (
                        rel_pos[0] + float(j.axis[0]) * q,
                        rel_pos[1] + float(j.axis[1]) * q,
                        rel_pos[2] + float(j.axis[2]) * q,
                    )

            telemetry_md.content = str(last_status["markdown"])
            seq += 1
            if recorder is not None and hasattr(controller, "build_telemetry_proto"):
                frame_msg = controller.build_telemetry_proto(
                    float(data.time), seq, data.qpos, last_efforts, last_status
                )
                recorder.write_telemetry(frame_msg, int(data.time * 1e9))

            if headless_steps is not None and total_steps >= headless_steps:
                break

            elapsed = time.perf_counter() - t_frame_start
            if elapsed < (1.0 / 60.0):
                time.sleep((1.0 / 60.0) - elapsed)
    except KeyboardInterrupt:
        pass
    finally:
        if recorder is not None:
            recorder.__exit__(None, None, None)
        server.stop()

    return {
        "product_id": icd.product_metadata.id,
        "steps_executed": total_steps,
        "frames_published": seq,
        "mcap_recorded": str(record_mcap) if recorder is not None else None,
    }


def _run_static_domain_viser_twin(
    *,
    product_root: Path,
    icd: Any,
    mp: dict[str, Any],
    controller: Any,
    host: str,
    port: int,
    record_mcap: Path | None,
    headless_steps: int | None,
) -> dict[str, Any]:
    """Interactive 3D Viser digital twin for 0-DOF products (e.g., brownfield smart-lighting)."""
    import numpy as np
    import trimesh  # type: ignore[import-not-found]
    import viser  # type: ignore[import-not-found]

    from cloud.twin.mcap_logger import FactoryMcapRecorder

    mcad_dir = product_root / "artifacts/mcad"
    server = viser.ViserServer(host=host, port=port)
    server.scene.set_up_direction("+z")
    server.scene.add_grid("/grid", width=0.5, height=0.5, cell_size=0.05)

    for p in mp.get("parts", []):
        name = str(p["name"])
        stl_path = mcad_dir / f"{name}.stl"
        if not stl_path.is_file():
            continue
        mesh = trimesh.load_mesh(str(stl_path))
        mesh.apply_scale(0.001)
        rgba = MATERIAL_COLORS_RGBA.get(str(p.get("material", "")), (210, 210, 215, 220))
        mesh.visual.face_colors = rgba
        server.scene.add_mesh_trimesh(f"/assembly/{name}", mesh)

    with server.gui.add_folder(f"{icd.product_metadata.id} Lighting Console"):
        brightness_sl = server.gui.add_slider(
            "Brightness (%)", min=0.0, max=100.0, step=5.0, initial_value=80.0
        )
        mode_dd = server.gui.add_dropdown(
            "Effect Mode",
            options=("WARM_GLOW", "RAINBOW_WAVE", "DISABLED"),
            initial_value="WARM_GLOW",
        )
    with server.gui.add_folder("Live Telemetry"):
        telemetry_md = server.gui.add_markdown("Initializing lighting digital twin...")

    # Pre-sample 3D emitter positions along `CHN_*` routing splines from `mass_properties.json`
    emitter_pts_m = controller.emitter_positions_m(mp)
    point_cloud = (
        server.scene.add_point_cloud(
            "/emitters/leds",
            points=emitter_pts_m,
            colors=np.zeros((len(emitter_pts_m), 3), dtype=np.uint8),
            point_size=0.008,
        )
        if len(emitter_pts_m) > 0
        else None
    )

    recorder: FactoryMcapRecorder | None = None
    if record_mcap is not None and FactoryMcapRecorder.is_available():
        recorder = FactoryMcapRecorder(record_mcap, topic_prefix=f"/{icd.product_metadata.id}")
        recorder.__enter__()

    dt = 1.0 / max(1.0, float(icd.software_contracts.control_loop_hz))
    steps = 0
    frames = 0
    sim_t = 0.0
    try:
        while True:
            t0 = time.perf_counter()
            rgb_colors, status = controller.step_lighting(
                dt=dt,
                sim_t=sim_t,
                brightness_pct=float(brightness_sl.value),
                mode=str(mode_dd.value),
            )
            if point_cloud is not None and len(rgb_colors) == len(emitter_pts_m):
                point_cloud.colors = rgb_colors
            telemetry_md.content = str(status["markdown"])
            steps += 1
            frames += 1
            sim_t += dt
            if recorder is not None and hasattr(controller, "build_telemetry_proto"):
                msg = controller.build_telemetry_proto(sim_t, frames, status)
                recorder.write_telemetry(msg, int(sim_t * 1e9))
            if headless_steps is not None and steps >= headless_steps:
                break
            elapsed = time.perf_counter() - t0
            if elapsed < (1.0 / 30.0):
                time.sleep((1.0 / 30.0) - elapsed)
    except KeyboardInterrupt:
        pass
    finally:
        if recorder is not None:
            recorder.__exit__(None, None, None)
        server.stop()

    return {
        "product_id": icd.product_metadata.id,
        "steps_executed": steps,
        "frames_published": frames,
        "mcap_recorded": str(record_mcap) if recorder is not None else None,
    }
