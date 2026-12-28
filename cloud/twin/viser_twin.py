"""Live interactive Viser 3D Digital Twin for pan_tilt_v01 (`P2-D01` Option A).

Runs the real compiled C firmware (`libpan_tilt_core`) against the real MuJoCo
`artifacts/sim/robot.mjcf` plant in real time, renders our `build123d` STL assembly
in any desktop browser at native Retina resolution (`http://localhost:8080`), provides
interactive pan/tilt target sliders, preset trajectories, E-Stop & fault-injection
controls, and optionally records `.mcap` sessions for Lichtblick / Foxglove Studio.
"""

from __future__ import annotations

import ctypes
import math
import time
from pathlib import Path
from typing import Any

from evals.sil.sil_runner import (
    CTRL_MODE_DISABLED,
    CTRL_MODE_POSITION_DEG,
    FAULT_NAMES,
    PanTiltInputs,
    PanTiltOutputs,
    _load_sil_lib,
)


def _quat_from_z_deg(deg: float) -> tuple[float, float, float, float]:
    half = math.radians(deg) * 0.5
    return (math.cos(half), 0.0, 0.0, math.sin(half))


def _quat_from_y_deg(deg: float) -> tuple[float, float, float, float]:
    half = math.radians(deg) * 0.5
    return (math.cos(half), 0.0, math.sin(half), 0.0)


def run_viser_digital_twin(
    repo_root: Path,
    host: str = "127.0.0.1",
    port: int = 8080,
    record_mcap: Path | None = None,
    headless_steps: int | None = None,
) -> dict[str, Any]:
    """Launch the interactive Viser 3D digital twin (`headless_steps` enables CI smoke testing)."""
    import mujoco  # type: ignore[import-not-found]
    import trimesh  # type: ignore[import-not-found]
    import viser  # type: ignore[import-not-found]

    from cloud.generated import telemetry_pb2
    from cloud.twin.mcap_logger import PanTiltMcapRecorder

    pb: Any = telemetry_pb2
    mjcf_path = repo_root / "artifacts/sim/robot.mjcf"
    mcad_dir = repo_root / "artifacts/mcad"

    lib = _load_sil_lib(repo_root)
    lib.sil_init()
    model = mujoco.MjModel.from_xml_path(str(mjcf_path))
    data = mujoco.MjData(model)
    dt = float(model.opt.timestep)

    server = viser.ViserServer(host=host, port=port)
    server.scene.set_up_direction("+z")
    server.scene.add_grid("/grid", width=0.5, height=0.5, cell_size=0.05)

    def _load_mm_mesh(name: str, rgba: tuple[int, int, int, int]) -> Any:
        mesh = trimesh.load_mesh(str(mcad_dir / f"{name}.stl"))
        mesh.apply_scale(0.001)
        mesh.visual.face_colors = rgba
        return mesh

    # Kinematic scene tree mirroring robot.mjcf (`base` -> `JNT_pan_z` -> `JNT_tilt_y`)
    server.scene.add_mesh_trimesh("/base/housing", _load_mm_mesh("base_housing", (51, 61, 74, 255)))
    server.scene.add_mesh_trimesh("/base/motor_pan", _load_mm_mesh("motor_pan", (31, 31, 36, 255)))

    pan_frame = server.scene.add_frame(
        "/base/JNT_pan_z",
        position=(0.0, 0.0, 0.065),
        axes_length=0.04,
        axes_radius=0.002,
    )
    server.scene.add_mesh_trimesh(
        "/base/JNT_pan_z/pan_yoke",
        _load_mm_mesh("pan_yoke", (194, 201, 212, 255)),
        position=(0.0, 0.0, -0.065),
    )
    server.scene.add_mesh_trimesh(
        "/base/JNT_pan_z/motor_tilt",
        _load_mm_mesh("motor_tilt", (31, 31, 36, 255)),
        position=(0.0, 0.0, -0.065),
    )

    tilt_frame = server.scene.add_frame(
        "/base/JNT_pan_z/JNT_tilt_y",
        position=(0.0, 0.0, 0.050),
        axes_length=0.04,
        axes_radius=0.002,
    )
    server.scene.add_mesh_trimesh(
        "/base/JNT_pan_z/JNT_tilt_y/tilt_bracket",
        _load_mm_mesh("tilt_bracket", (56, 133, 214, 255)),
        position=(0.0, 0.0, -0.115),
    )
    server.scene.add_mesh_trimesh(
        "/base/JNT_pan_z/JNT_tilt_y/payload_plate",
        _load_mm_mesh("payload_plate", (230, 122, 41, 255)),
        position=(0.0, 0.0, -0.115),
    )
    server.scene.add_box(
        "/base/JNT_pan_z/JNT_tilt_y/payload_sensor",
        dimensions=(0.070, 0.070, 0.060),
        position=(0.0, 0.0, 0.045),
        color=(41, 173, 133),
    )

    # Interactive Operator Control Sidebar (Zero JS!)
    with server.gui.add_folder("Pan-Tilt Command Console"):
        mode_dd = server.gui.add_dropdown(
            "Control Mode", options=("POSITION_DEG", "DISABLED"), initial_value="POSITION_DEG"
        )
        pan_slider = server.gui.add_slider(
            "Pan Target (deg)", min=-165.0, max=165.0, step=1.0, initial_value=0.0
        )
        tilt_slider = server.gui.add_slider(
            "Tilt Target (deg)", min=-40.0, max=85.0, step=1.0, initial_value=0.0
        )
        fig8_toggle = server.gui.add_checkbox("Run Figure-8 Auto Sweep", initial_value=False)
        btn_home = server.gui.add_button("Home (0 deg, 0 deg)")
        btn_step = server.gui.add_button("Step Target (+90 deg, +45 deg)")

    with server.gui.add_folder("Safety & Fault Injection (Stage 6)"):
        estop_cb = server.gui.add_checkbox("Hardware E-Stop Asserted", initial_value=False)
        jam_cb = server.gui.add_checkbox("Inject Jam Overcurrent (3.2 A)", initial_value=False)
        enc_drop_cb = server.gui.add_checkbox("Inject Encoder SPI Dropout", initial_value=False)
        brownout_cb = server.gui.add_checkbox("Inject 24 V Brownout (19.5 V)", initial_value=False)
        can_loss_cb = server.gui.add_checkbox("Drop CAN Heartbeat (>250 ms)", initial_value=False)
        btn_clear = server.gui.add_button("Clear Latched Faults")

    with server.gui.add_folder("Live Telemetry (SI Units)"):
        telemetry_md = server.gui.add_markdown("Initializing digital twin...")

    clear_requested = {"flag": False}

    @btn_home.on_click
    def _on_home(_event: Any) -> None:
        fig8_toggle.value = False
        pan_slider.value = 0.0
        tilt_slider.value = 0.0

    @btn_step.on_click
    def _on_step(_event: Any) -> None:
        fig8_toggle.value = False
        pan_slider.value = 90.0
        tilt_slider.value = 45.0

    @btn_clear.on_click
    def _on_clear(_event: Any) -> None:
        estop_cb.value = False
        jam_cb.value = False
        enc_drop_cb.value = False
        brownout_cb.value = False
        can_loss_cb.value = False
        clear_requested["flag"] = True

    recorder: PanTiltMcapRecorder | None = None
    if record_mcap is not None and PanTiltMcapRecorder.is_available():
        recorder = PanTiltMcapRecorder(record_mcap)
        recorder.__enter__()

    out = PanTiltOutputs()
    seq = 0
    sim_steps_per_frame = max(1, int(round((1.0 / 60.0) / dt)))
    total_steps = 0

    try:
        while True:
            t_frame_start = time.perf_counter()
            for _ in range(sim_steps_per_frame):
                sim_t = float(data.time)
                if fig8_toggle.value:
                    p_tgt = 60.0 * math.sin(math.pi * sim_t)
                    t_tgt = 15.0 + 25.0 * math.sin(2.0 * math.pi * sim_t)
                else:
                    p_tgt = float(pan_slider.value)
                    t_tgt = float(tilt_slider.value)

                inp = PanTiltInputs(
                    dt_s=dt,
                    pan_pos_deg=math.degrees(float(data.qpos[0])),
                    pan_vel_deg_s=math.degrees(float(data.qvel[0])),
                    tilt_pos_deg=math.degrees(float(data.qpos[1])),
                    tilt_vel_deg_s=math.degrees(float(data.qvel[1])),
                    pan_current_a=3.2 if jam_cb.value else 0.25,
                    tilt_current_a=3.2 if jam_cb.value else 0.25,
                    bus_voltage_v=19.5 if brownout_cb.value else 24.0,
                    pcb_temp_c=32.0,
                    enc_spi_crc_errors=3 if enc_drop_cb.value else 0,
                    estop_ok=not estop_cb.value,
                    heartbeat_valid=not can_loss_cb.value,
                    clear_latched_faults=clear_requested["flag"],
                    mode=(
                        CTRL_MODE_POSITION_DEG
                        if mode_dd.value == "POSITION_DEG"
                        else CTRL_MODE_DISABLED
                    ),
                    pan_target_deg=p_tgt,
                    tilt_target_deg=t_tgt,
                )
                clear_requested["flag"] = False
                lib.sil_step(ctypes.byref(inp), ctypes.byref(out))
                data.ctrl[0] = float(out.pan_torque_nm)
                data.ctrl[1] = float(out.tilt_torque_nm)
                mujoco.mj_step(model, data)
                total_steps += 1
                if headless_steps is not None and total_steps >= headless_steps:
                    break

            pan_deg = math.degrees(float(data.qpos[0]))
            tilt_deg = math.degrees(float(data.qpos[1]))
            pan_frame.wxyz = _quat_from_z_deg(pan_deg)
            tilt_frame.wxyz = _quat_from_y_deg(tilt_deg)

            fault_name = FAULT_NAMES.get(int(out.active_fault), str(out.active_fault))
            util_pct = 100.0 * max(abs(out.pan_torque_nm), abs(out.tilt_torque_nm)) / 1.53
            telemetry_md.content = (
                f"- **Pan:** `{pan_deg:+.2f} deg` (`{out.pan_torque_nm:+.3f} Nm`)\n"
                f"- **Tilt:** `{tilt_deg:+.2f} deg` (`{out.tilt_torque_nm:+.3f} Nm`)\n"
                f"- **Peak Torque Util:** `{util_pct:.1f}%` (limit `70%`)\n"
                f"- **VBUS_24V:** `{19.5 if brownout_cb.value else 24.0:.1f} V`\n"
                f"- **Safety Enabled:** `{bool(out.safety_enabled)}`\n"
                f"- **Active Fault:** `{fault_name}`"
            )

            seq += 1
            if recorder is not None:
                frame_msg = pb.TelemetryFrame(
                    timestamp_us=int(data.time * 1e6),
                    sequence_id=seq,
                    mode=pb.CONTROL_MODE_POSITION_DEG,
                    bus_voltage_v=19.5 if brownout_cb.value else 24.0,
                    bus_current_a=0.45,
                    pcb_temp_c=32.0,
                    active_fault=int(out.active_fault),
                    safety_enabled=bool(out.safety_enabled),
                )
                frame_msg.pan.position_deg = pan_deg
                frame_msg.pan.torque_nm = float(out.pan_torque_nm)
                frame_msg.tilt.position_deg = tilt_deg
                frame_msg.tilt.torque_nm = float(out.tilt_torque_nm)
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
        "steps_executed": total_steps,
        "frames_published": seq,
        "mcap_recorded": str(record_mcap) if recorder is not None else None,
    }
