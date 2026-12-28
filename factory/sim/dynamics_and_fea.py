"""Stage 3 (`3_kinematics_dynamics_and_fea`) MuJoCo dynamics, reachability, and CalculiX FEA.

Runs strictly in headless Verification Plane:
  1. Compiles `artifacts/sim/robot.mjcf` from CAD + ICD
  2. Sweeps 121-point target workspace in MuJoCo checking 0 self-collisions
  3. Runs inverse dynamics (`mj_inverse`) over nominal duty cycles -> `actuator_sizing.json`
  4. Renders a shaded isometric preview (`artifacts/sim/pan_tilt_render.png`) via OSMesa
  5. Meshes `tilt_bracket.step` with Gmsh and solves linear static FEA with CalculiX (`ccx`)
     under worst-case 1.53 Nm stall torque -> `artifacts/fea/fea_summary.json` (`SF >= 2.0`)
"""

from __future__ import annotations

import json
import math
import shutil
import struct
import subprocess
import zlib
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from factory.icd.validator import compute_sha256, load_and_validate_icd

AL6061_E_MPA = 68900.0
AL6061_NU = 0.33
AL6061_YIELD_MPA = 276.0


@dataclass(frozen=True)
class SimCheckIssue:
    category: str
    message: str


def _write_rgb_png(path: Path, rgb: Any) -> None:
    """Write an (H, W, 3) uint8 RGB array to PNG using stdlib zlib (zero Pillow dep)."""
    height, width, _ = rgb.shape
    raw_rows = b"".join(b"\x00" + rgb[y].tobytes() for y in range(height))

    def _chunk(tag: bytes, payload: bytes) -> bytes:
        crc = zlib.crc32(tag + payload) & 0xFFFFFFFF
        return struct.pack(">I", len(payload)) + tag + payload + struct.pack(">I", crc)

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    png_bytes = (
        b"\x89PNG\r\n\x1a\n"
        + _chunk(b"IHDR", ihdr)
        + _chunk(b"IDAT", zlib.compress(raw_rows, level=6))
        + _chunk(b"IEND", b"")
    )
    path.write_bytes(png_bytes)


def run_workspace_and_inverse_dynamics(repo_root: Path) -> dict[str, Any]:
    """Run MuJoCo reachability sweep, inverse dynamics sizing, and shaded render."""
    import mujoco  # type: ignore[import-not-found]
    import numpy as np  # type: ignore[import-not-found]

    from factory.sim.mjcf_compiler import compile_mjcf

    icd, _req, issues = load_and_validate_icd(repo_root / "spec/icd.yaml", repo_root=repo_root)
    if issues:
        raise RuntimeError(f"ICD invalid: {issues[0].message}")

    mjcf_path = compile_mjcf(repo_root)
    model = mujoco.MjModel.from_xml_path(str(mjcf_path))
    data = mujoco.MjData(model)

    # 1. Target workspace reachability & self-collision check (11 x 11 = 121 points)
    ws = icd.kinematic_chain.target_workspace
    n_side = max(2, int(round(math.sqrt(ws.sample_grid_points))))
    pan_grid = np.linspace(ws.pan_sweep_deg[0], ws.pan_sweep_deg[1], n_side)
    tilt_grid = np.linspace(ws.tilt_sweep_deg[0], ws.tilt_sweep_deg[1], n_side)

    total_pts = 0
    collision_pts: list[dict[str, Any]] = []
    for p_deg in pan_grid:
        for t_deg in tilt_grid:
            total_pts += 1
            data.qpos[0] = math.radians(float(p_deg))
            data.qpos[1] = math.radians(float(t_deg))
            data.qvel[:] = 0.0
            data.qacc[:] = 0.0
            mujoco.mj_forward(model, data)
            if data.ncon > 0:
                # Report deepest penetration contact
                min_dist_mm = min(float(data.contact[k].dist) * 1000.0 for k in range(data.ncon))
                if min_dist_mm < -0.5:
                    collision_pts.append(
                        {
                            "pan_deg": round(float(p_deg), 2),
                            "tilt_deg": round(float(t_deg), 2),
                            "penetration_mm": round(-min_dist_mm, 4),
                        }
                    )

    reachability_pct = 100.0 * (total_pts - len(collision_pts)) / max(1, total_pts)

    # 2. Inverse dynamics over coupled Figure-8 & step-slew duty cycle (4.0 s cycle)
    cycle_s = icd.kinematic_chain.cycle_time_s
    dt = 0.002
    t_arr = np.arange(0.0, cycle_s, dt)
    omega = 2.0 * math.pi / cycle_s

    # Smooth figure-8 trajectory covering +-120 deg pan and -35..+75 deg tilt
    pan_amp = math.radians(120.0)
    tilt_mid = math.radians(20.0)
    tilt_amp = math.radians(55.0)

    pan_tau = np.zeros_like(t_arr)
    tilt_tau = np.zeros_like(t_arr)
    mech_power = np.zeros_like(t_arr)

    for idx, t in enumerate(t_arr):
        q0 = pan_amp * math.sin(omega * t)
        qd0 = pan_amp * omega * math.cos(omega * t)
        qdd0 = -pan_amp * (omega**2) * math.sin(omega * t)

        q1 = tilt_mid + tilt_amp * math.sin(2.0 * omega * t)
        qd1 = tilt_amp * (2.0 * omega) * math.cos(2.0 * omega * t)
        qdd1 = -tilt_amp * ((2.0 * omega) ** 2) * math.sin(2.0 * omega * t)

        data.qpos[0], data.qpos[1] = q0, q1
        data.qvel[0], data.qvel[1] = qd0, qd1
        data.qacc[0], data.qacc[1] = qdd0, qdd1
        mujoco.mj_inverse(model, data)

        tau0 = float(data.qfrc_inverse[0])
        tau1 = float(data.qfrc_inverse[1])
        pan_tau[idx] = tau0
        tilt_tau[idx] = tau1
        mech_power[idx] = abs(tau0 * qd0) + abs(tau1 * qd1)

    pan_j = next(j for j in icd.kinematic_chain.joints if j.id == "pan")
    tilt_j = next(j for j in icd.kinematic_chain.joints if j.id == "tilt")

    pan_peak_nm = float(np.max(np.abs(pan_tau)))
    pan_rms_nm = float(np.sqrt(np.mean(pan_tau**2)))
    tilt_peak_nm = float(np.max(np.abs(tilt_tau)))
    tilt_rms_nm = float(np.sqrt(np.mean(tilt_tau**2)))

    pan_peak_util = 100.0 * pan_peak_nm / pan_j.joint_peak_torque_nm
    pan_rms_util = 100.0 * pan_rms_nm / pan_j.joint_continuous_torque_nm
    tilt_peak_util = 100.0 * tilt_peak_nm / tilt_j.joint_peak_torque_nm
    tilt_rms_util = 100.0 * tilt_rms_nm / tilt_j.joint_continuous_torque_nm

    # Electrical power estimate accounting for drivetrain (0.85) + motor/driver efficiency (0.75)
    # plus ~4.0 W quiescent MCU/sensor logic draw
    peak_mech_w = float(np.max(mech_power))
    peak_elec_w = peak_mech_w / (0.85 * 0.75) + 4.0
    vbus_v = next(
        r.nominal_v for r in icd.electrical_architecture.power_rails if r.id == "VBUS_24V"
    )
    peak_bus_current_a = peak_elec_w / vbus_v

    # 3. Render shaded isometric preview image via OSMesa for visual inspection
    render_path = repo_root / "artifacts/sim/pan_tilt_render.png"
    render_saved = False
    try:
        data.qpos[0] = math.radians(25.0)
        data.qpos[1] = math.radians(20.0)
        data.qvel[:] = 0.0
        mujoco.mj_forward(model, data)
        renderer = mujoco.Renderer(model, height=600, width=800)
        renderer.update_scene(data, camera="iso_view")
        rgb = np.asarray(renderer.render(), dtype=np.uint8)
        _write_rgb_png(render_path, rgb)
        renderer.close()
        render_saved = True
    except Exception as exc:  # noqa: BLE001
        print(f"[warn] MuJoCo OSMesa render skipped: {exc}")

    sizing: dict[str, Any] = {
        "schema_version": "cpf.actuator_sizing/v0.1",
        "product_id": icd.product_metadata.id,
        "source_icd_sha256": compute_sha256(repo_root / "spec/icd.yaml"),
        "mjcf_file": "artifacts/sim/robot.mjcf",
        "render_png": "artifacts/sim/pan_tilt_render.png" if render_saved else None,
        "workspace_check": {
            "grid_points_tested": total_pts,
            "self_collision_count": len(collision_pts),
            "reachability_pct": round(reachability_pct, 2),
            "collisions": collision_pts,
        },
        "joints": {
            "pan": {
                "peak_torque_nm": round(pan_peak_nm, 4),
                "rms_torque_nm": round(pan_rms_nm, 4),
                "rated_peak_nm": pan_j.joint_peak_torque_nm,
                "rated_continuous_nm": pan_j.joint_continuous_torque_nm,
                "peak_utilization_pct": round(pan_peak_util, 2),
                "rms_utilization_pct": round(pan_rms_util, 2),
            },
            "tilt": {
                "peak_torque_nm": round(tilt_peak_nm, 4),
                "rms_torque_nm": round(tilt_rms_nm, 4),
                "rated_peak_nm": tilt_j.joint_peak_torque_nm,
                "rated_continuous_nm": tilt_j.joint_continuous_torque_nm,
                "peak_utilization_pct": round(tilt_peak_util, 2),
                "rms_utilization_pct": round(tilt_rms_util, 2),
            },
        },
        "max_torque_utilization_pct": round(
            max(pan_peak_util, pan_rms_util, tilt_peak_util, tilt_rms_util), 2
        ),
        "power_estimate": {
            "peak_mechanical_w": round(peak_mech_w, 3),
            "peak_electrical_w": round(peak_elec_w, 3),
            "power_budget_w": icd.electrical_architecture.power_budget_w,
            "peak_vbus_current_a": round(peak_bus_current_a, 3),
        },
    }

    out_path = repo_root / "artifacts/sim/actuator_sizing.json"
    out_path.write_text(json.dumps(sizing, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return sizing


def _parse_calculix_dat_max_vm(dat_path: Path) -> tuple[float, float]:
    """Parse max von Mises stress (MPa) and max displacement magnitude (mm) from CalculiX .dat."""
    lines = dat_path.read_text(encoding="utf-8", errors="replace").splitlines()
    mode: str | None = None
    max_vm = 0.0
    max_disp = 0.0

    for line in lines:
        low = line.lower()
        if "displacements (vx,vy,vz)" in low:
            mode = "disp"
            continue
        if "stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz)" in low:
            mode = "stress"
            continue
        parts = line.split()
        if not parts:
            continue
        if mode == "disp" and len(parts) >= 4:
            try:
                int(parts[0])
                vx, vy, vz = float(parts[1]), float(parts[2]), float(parts[3])
                mag = math.sqrt(vx * vx + vy * vy + vz * vz)
                if mag > max_disp:
                    max_disp = mag
            except ValueError:
                continue
        elif mode == "stress" and len(parts) >= 8:
            try:
                int(parts[0])
                int(parts[1])
                sxx, syy, szz = float(parts[2]), float(parts[3]), float(parts[4])
                sxy, sxz, syz = float(parts[5]), float(parts[6]), float(parts[7])
                vm = math.sqrt(
                    0.5
                    * (
                        (sxx - syy) ** 2
                        + (syy - szz) ** 2
                        + (szz - sxx) ** 2
                        + 6.0 * (sxy**2 + sxz**2 + syz**2)
                    )
                )
                if vm > max_vm:
                    max_vm = vm
            except ValueError:
                continue

    return max_vm, max_disp


def _solve_step_linear_fea(
    step_path: Path,
    fea_dir: Path,
    job_name: str,
    total_load_n: float,
    bc_selector: Any,
    mesh_min: float = 3.5,
    mesh_max: float = 6.5,
) -> dict[str, Any]:
    """Mesh a STEP solid with Gmsh C3D4 tetrahedra and solve linear static FEA in CalculiX."""
    import gmsh  # type: ignore[import-not-found]
    import numpy as np

    ccx_bin = shutil.which("ccx")
    if ccx_bin is None:
        raise RuntimeError("CalculiX (`ccx`) not found on PATH")

    fea_dir.mkdir(parents=True, exist_ok=True)
    inp_path = fea_dir / f"{job_name}.inp"

    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    try:
        gmsh.model.add(job_name)
        gmsh.model.occ.importShapes(str(step_path))
        gmsh.model.occ.synchronize()
        gmsh.option.setNumber("Mesh.CharacteristicLengthMin", mesh_min)
        gmsh.option.setNumber("Mesh.CharacteristicLengthMax", mesh_max)
        gmsh.model.mesh.generate(3)

        node_tags, node_coords, _ = gmsh.model.mesh.getNodes()
        coords = np.asarray(node_coords, dtype=float).reshape(-1, 3)
        tag_map = {int(t): idx + 1 for idx, t in enumerate(node_tags)}

        elem_types, _elem_tags, elem_node_tags = gmsh.model.mesh.getElements(dim=3)
        tets: list[tuple[int, int, int, int]] = []
        for etype, enodes in zip(elem_types, elem_node_tags, strict=True):
            if etype == 4:
                arr = np.asarray(enodes, dtype=int).reshape(-1, 4)
                for row in arr:
                    tets.append(
                        (
                            tag_map[int(row[0])],
                            tag_map[int(row[1])],
                            tag_map[int(row[2])],
                            tag_map[int(row[3])],
                        )
                    )
    finally:
        gmsh.finalize()

    if not tets:
        raise RuntimeError(f"Gmsh generated 0 3D tetrahedral elements for {step_path.name}")

    fixed_nodes, load_nodes = bc_selector(coords)
    if not fixed_nodes or not load_nodes:
        raise RuntimeError(
            f"FEA BC selection failed for {job_name}: fixed={len(fixed_nodes)}, "
            f"loaded={len(load_nodes)}"
        )

    fx_per_node = (total_load_n * 0.707) / len(load_nodes)
    fz_per_node = -(total_load_n * 0.707) / len(load_nodes)

    lines: list[str] = [
        f"** Auto-generated CalculiX linear static FEA deck for {job_name} (mm, N, MPa)",
        "*NODE, NSET=NALL",
    ]
    for idx, (x, y, z) in enumerate(coords, start=1):
        lines.append(f"{idx}, {x:.5f}, {y:.5f}, {z:.5f}")

    lines.append("*ELEMENT, TYPE=C3D4, ELSET=EALL")
    for e_idx, (n1, n2, n3, n4) in enumerate(tets, start=1):
        lines.append(f"{e_idx}, {n1}, {n2}, {n3}, {n4}")

    lines.append("*NSET, NSET=NFIXED")
    for k in range(0, len(fixed_nodes), 12):
        lines.append(", ".join(str(n) for n in fixed_nodes[k : k + 12]))

    lines.extend(
        [
            "*MATERIAL, NAME=AL6061T6",
            "*ELASTIC",
            f"{AL6061_E_MPA:.1f}, {AL6061_NU:.3f}",
            "*SOLID SECTION, ELSET=EALL, MATERIAL=AL6061T6",
            "*BOUNDARY",
            "NFIXED, 1, 3",
            "*STEP",
            "*STATIC",
            "*CLOAD",
        ]
    )
    for n in load_nodes:
        lines.append(f"{n}, 1, {fx_per_node:.6f}")
        lines.append(f"{n}, 3, {fz_per_node:.6f}")

    lines.extend(
        [
            "*NODE PRINT, NSET=NALL",
            "U",
            "*EL PRINT, ELSET=EALL",
            "S",
            "*NODE FILE",
            "U",
            "*EL FILE",
            "S",
            "*END STEP",
        ]
    )
    inp_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    proc = subprocess.run(
        [ccx_bin, "-i", job_name],
        cwd=fea_dir,
        capture_output=True,
        text=True,
        check=False,
    )
    dat_path = fea_dir / f"{job_name}.dat"
    if proc.returncode != 0 or not dat_path.is_file():
        raise RuntimeError(
            f"CalculiX solve failed for {job_name} (rc={proc.returncode}):\n"
            f"{proc.stdout}\n{proc.stderr}"
        )

    max_vm_mpa, max_disp_mm = _parse_calculix_dat_max_vm(dat_path)
    if max_vm_mpa <= 0.0:
        raise RuntimeError(f"CalculiX .dat contained zero stress output for {job_name}")

    sf = AL6061_YIELD_MPA / max_vm_mpa
    return {
        "job_name": job_name,
        "material": "Al_6061_T6",
        "applied_force_n": round(total_load_n, 3),
        "mesh_nodes": len(coords),
        "mesh_tetrahedra": len(tets),
        "max_von_mises_mpa": round(max_vm_mpa, 4),
        "max_displacement_mm": round(max_disp_mm, 5),
        "safety_factor": round(sf, 2),
        "inp_file": f"artifacts/fea/{job_name}.inp",
        "frd_file": f"artifacts/fea/{job_name}.frd",
    }


def run_tilt_bracket_linear_fea(repo_root: Path) -> dict[str, Any]:
    """Run CalculiX linear static FEA on both load-bearing brackets (tilt_bracket & pan_yoke)."""
    import numpy as np

    icd, _req, _issues = load_and_validate_icd(repo_root / "spec/icd.yaml", repo_root=repo_root)
    tilt_j = next(j for j in icd.kinematic_chain.joints if j.id == "tilt")
    stall_torque_nm = tilt_j.joint_peak_torque_nm  # 1.53 Nm
    com_offset_mm = icd.mechanical_interfaces.link_parameters.tilt_axis_to_payload_com_mm
    lever_arm_m = float(com_offset_mm) * 1e-3
    total_load_n = stall_torque_nm / max(lever_arm_m, 1e-3)  # 34.0 N

    fea_dir = repo_root / "artifacts/fea"

    def _tilt_bcs(coords: Any) -> tuple[list[int], list[int]]:
        max_z = float(np.max(coords[:, 2]))
        fixed = [i for i, (_x, y, z) in enumerate(coords, 1) if abs(y) >= 44.5 and z <= 118.0]
        loaded = [i for i, (_x, _y, z) in enumerate(coords, 1) if z >= max_z - 0.2]
        return fixed, loaded

    def _yoke_bcs(coords: Any) -> tuple[list[int], list[int]]:
        min_z = float(np.min(coords[:, 2]))
        fixed = [i for i, (_x, _y, z) in enumerate(coords, 1) if z <= min_z + 1.0]
        loaded = [i for i, (_x, y, z) in enumerate(coords, 1) if abs(y) >= 50.0 and z >= 110.0]
        return fixed, loaded

    tilt_res = _solve_step_linear_fea(
        step_path=repo_root / "artifacts/mcad/tilt_bracket.step",
        fea_dir=fea_dir,
        job_name="tilt_bracket_stall",
        total_load_n=total_load_n,
        bc_selector=_tilt_bcs,
    )
    yoke_res = _solve_step_linear_fea(
        step_path=repo_root / "artifacts/mcad/pan_yoke.step",
        fea_dir=fea_dir,
        job_name="pan_yoke_stall",
        total_load_n=total_load_n,
        bc_selector=_yoke_bcs,
        mesh_min=4.5,
        mesh_max=8.5,
    )

    min_sf = min(float(tilt_res["safety_factor"]), float(yoke_res["safety_factor"]))
    target_sf = icd.verification_targets.min_fea_safety_factor

    summary: dict[str, Any] = {
        "schema_version": "cpf.fea_summary/v0.2",
        "product_id": icd.product_metadata.id,
        "source_icd_sha256": compute_sha256(repo_root / "spec/icd.yaml"),
        "part": "tilt_bracket+pan_yoke",
        "material": "Al_6061_T6",
        "yield_strength_mpa": AL6061_YIELD_MPA,
        "solver": "CalculiX_ccx_C3D4",
        "load_case": "worst_case_stall_torque_1.53Nm_combined_shear_bending",
        "applied_force_n": round(total_load_n, 3),
        "max_von_mises_mpa": max(
            float(tilt_res["max_von_mises_mpa"]), float(yoke_res["max_von_mises_mpa"])
        ),
        "max_displacement_mm": max(
            float(tilt_res["max_displacement_mm"]), float(yoke_res["max_displacement_mm"])
        ),
        "safety_factor": round(min_sf, 2),
        "target_min_safety_factor": target_sf,
        "passed": min_sf >= target_sf,
        "parts": {
            "tilt_bracket": tilt_res,
            "pan_yoke": yoke_res,
        },
    }

    summary_path = fea_dir / "fea_summary.json"
    summary_path.write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return summary


def verify_stage3_sim(repo_root: Path) -> tuple[dict[str, Any], list[SimCheckIssue]]:
    """Verify Stage 3 artifacts (`robot.mjcf`, `actuator_sizing.json`, `fea_summary.json`)."""
    issues: list[SimCheckIssue] = []
    icd, _req, s1_issues = load_and_validate_icd(repo_root / "spec/icd.yaml", repo_root=repo_root)
    if s1_issues:
        return {}, [SimCheckIssue("stage1_invalid", i.message) for i in s1_issues]

    expected_sha = compute_sha256(repo_root / "spec/icd.yaml")
    sizing_path = repo_root / "artifacts/sim/actuator_sizing.json"
    mjcf_path = repo_root / "artifacts/sim/robot.mjcf"
    fea_path = repo_root / "artifacts/fea/fea_summary.json"

    if not mjcf_path.is_file():
        issues.append(SimCheckIssue("missing_mjcf", "artifacts/sim/robot.mjcf missing"))
    if not sizing_path.is_file():
        issues.append(
            SimCheckIssue(
                "missing_sizing",
                "artifacts/sim/actuator_sizing.json missing; run `factory sim run`.",
            )
        )
        return {}, issues

    sizing: dict[str, Any] = json.loads(sizing_path.read_text(encoding="utf-8"))
    if sizing.get("source_icd_sha256") != expected_sha:
        issues.append(SimCheckIssue("stale_sim", "actuator_sizing.json SHA != spec/icd.yaml"))

    ws = dict(sizing.get("workspace_check", {}))
    if float(ws.get("reachability_pct", 0.0)) < 100.0 or int(ws.get("self_collision_count", 1)) > 0:
        issues.append(
            SimCheckIssue(
                "workspace_collision",
                f"Workspace reachability={ws.get('reachability_pct')}% with "
                f"{ws.get('self_collision_count')} self-collision(s)",
            )
        )

    max_util = float(sizing.get("max_torque_utilization_pct", 999.0))
    target_util = icd.verification_targets.max_torque_utilization_pct
    if max_util > target_util:
        issues.append(
            SimCheckIssue(
                "torque_utilization_exceeded",
                f"Max torque utilization {max_util:.2f}% exceeds target {target_util:.1f}%",
            )
        )

    peak_w = float(sizing.get("power_estimate", {}).get("peak_electrical_w", 999.0))
    if peak_w > icd.electrical_architecture.power_budget_w:
        issues.append(
            SimCheckIssue(
                "power_budget_exceeded",
                f"Peak electrical power {peak_w:.2f} W exceeds budget "
                f"{icd.electrical_architecture.power_budget_w:.1f} W",
            )
        )

    fea: dict[str, Any] = {}
    if not fea_path.is_file():
        issues.append(SimCheckIssue("missing_fea", "artifacts/fea/fea_summary.json missing"))
    else:
        fea = json.loads(fea_path.read_text(encoding="utf-8"))
        if fea.get("source_icd_sha256") != expected_sha:
            issues.append(SimCheckIssue("stale_fea", "fea_summary.json SHA != spec/icd.yaml"))
        sf = float(fea.get("safety_factor", 0.0))
        if sf < icd.verification_targets.min_fea_safety_factor:
            issues.append(
                SimCheckIssue(
                    "fea_safety_factor_low",
                    f"FEA safety factor {sf:.2f} < target "
                    f"{icd.verification_targets.min_fea_safety_factor:.2f}",
                )
            )

    return {"sizing": sizing, "fea": fea}, issues
