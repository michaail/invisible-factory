"""Generic Stage 3 (`3_kinematics_dynamics_and_fea`) MuJoCo dynamics and CalculiX FEA.

Supports arbitrary multi-product kinematic topologies:
  - Revolute (`deg`/`Nm`) and Prismatic (`mm`/`N`) joints
  - Actuated and passive/underactuated joints (e.g., cart-pole inverted pendulum)
  - Product-declared load-bearing FEA targets in `mass_properties.json` (`fea_targets`)
"""

from __future__ import annotations

import itertools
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
    """Run generic MuJoCo reachability sweep, inverse dynamics sizing, and shaded render."""
    import mujoco
    import numpy as np

    from factory.sim.mjcf_compiler import compile_mjcf

    product_root = repo_root
    icd, _req, issues = load_and_validate_icd(
        product_root / "spec/icd.yaml", repo_root=product_root
    )
    if issues:
        raise RuntimeError(f"ICD invalid: {issues[0].message}")

    mjcf_path = compile_mjcf(product_root)
    model = mujoco.MjModel.from_xml_path(str(mjcf_path))
    data = mujoco.MjData(model)

    joints = icd.kinematic_chain.joints
    ws = icd.kinematic_chain.target_workspace
    sweeps = ws.resolved_sweeps()
    n_dof = len(joints)
    n_per_axis = max(2, int(round(ws.sample_grid_points ** (1.0 / max(1, n_dof)))))

    axes_samples: list[list[float]] = []
    for j in joints:
        lo, hi = sweeps.get(j.id, (0.0, 0.0))
        if j.type == "revolute":
            axes_samples.append([math.radians(float(v)) for v in np.linspace(lo, hi, n_per_axis)])
        else:
            axes_samples.append([float(v) * 1e-3 for v in np.linspace(lo, hi, n_per_axis)])

    total_pts = 0
    collision_pts: list[dict[str, Any]] = []
    for combo in itertools.product(*axes_samples):
        total_pts += 1
        for q_idx, q_val in enumerate(combo):
            data.qpos[q_idx] = q_val
        data.qvel[:] = 0.0
        data.qacc[:] = 0.0
        mujoco.mj_forward(model, data)
        if data.ncon > 0:
            min_dist_mm = min(float(data.contact[k].dist) * 1000.0 for k in range(data.ncon))
            if min_dist_mm < -0.5:
                collision_pts.append(
                    {
                        "qpos": [round(float(v), 4) for v in combo],
                        "penetration_mm": round(-min_dist_mm, 4),
                    }
                )

    reachability_pct = 100.0 * (total_pts - len(collision_pts)) / max(1, total_pts)

    # 2. Generic inverse dynamics over smooth nominal duty cycle
    cycle_s = icd.kinematic_chain.cycle_time_s
    dt = 0.002
    t_arr = np.arange(0.0, cycle_s, dt)
    omega = 2.0 * math.pi / cycle_s

    effort_hist = np.zeros((len(t_arr), n_dof), dtype=float)
    mech_power = np.zeros(len(t_arr), dtype=float)

    for idx, t in enumerate(t_arr):
        for j_idx, j in enumerate(joints):
            lo, hi = sweeps.get(j.id, (0.0, 0.0))
            mid = 0.5 * (lo + hi)
            amp = 0.35 * (hi - lo) if j.actuated else 0.15 * (hi - lo)
            scale = math.pi / 180.0 if j.type == "revolute" else 1e-3
            freq = omega * (j_idx + 1)
            q = (mid + amp * math.sin(freq * t)) * scale
            qd = (amp * freq * math.cos(freq * t)) * scale
            qdd = (-amp * (freq**2) * math.sin(freq * t)) * scale
            data.qpos[j_idx] = q
            data.qvel[j_idx] = qd
            data.qacc[j_idx] = qdd

        mujoco.mj_inverse(model, data)
        p_inst = 0.0
        for j_idx, j in enumerate(joints):
            eff = float(data.qfrc_inverse[j_idx])
            effort_hist[idx, j_idx] = eff
            if j.actuated:
                p_inst += abs(eff * float(data.qvel[j_idx]))
        mech_power[idx] = p_inst

    joint_metrics: dict[str, Any] = {}
    actuated_utils: list[float] = []
    for j_idx, j in enumerate(joints):
        series = effort_hist[:, j_idx]
        peak_eff = float(np.max(np.abs(series)))
        rms_eff = float(np.sqrt(np.mean(series**2)))
        if j.actuated:
            if j.type == "revolute":
                rated_peak = j.joint_peak_torque_nm
                rated_cont = j.joint_continuous_torque_nm
                unit = "Nm"
            else:
                rated_peak = j.joint_peak_force_n
                rated_cont = j.joint_continuous_force_n
                unit = "N"
            peak_util = 100.0 * peak_eff / max(rated_peak, 1e-6)
            rms_util = 100.0 * rms_eff / max(rated_cont, 1e-6)
            actuated_utils.extend([peak_util, rms_util])
            joint_metrics[j.id] = {
                "type": j.type,
                "actuated": True,
                "unit": unit,
                "peak_effort": round(peak_eff, 4),
                "rms_effort": round(rms_eff, 4),
                "rated_peak": rated_peak,
                "rated_continuous": rated_cont,
                "peak_utilization_pct": round(peak_util, 2),
                "rms_utilization_pct": round(rms_util, 2),
            }
        else:
            joint_metrics[j.id] = {
                "type": j.type,
                "actuated": False,
                "unit": "Nm" if j.type == "revolute" else "N",
                "peak_passive_reaction": round(peak_eff, 4),
            }

    peak_mech_w = float(np.max(mech_power))
    peak_elec_w = peak_mech_w / (0.85 * 0.75) + 4.0
    vbus_v = next(
        (r.nominal_v for r in icd.electrical_architecture.power_rails if r.id == "VBUS_24V"),
        icd.electrical_architecture.power_rails[0].nominal_v,
    )
    peak_bus_current_a = peak_elec_w / vbus_v

    # 3. Render shaded isometric preview image via OSMesa
    render_path = product_root / f"artifacts/sim/{icd.product_metadata.id}_render.png"
    render_saved = False
    try:
        for j_idx, j in enumerate(joints):
            lo, hi = sweeps.get(j.id, (0.0, 0.0))
            pose_val = 0.15 * (hi - lo) + 0.5 * (lo + hi) if j.type == "revolute" else 0.0
            data.qpos[j_idx] = math.radians(pose_val) if j.type == "revolute" else pose_val * 1e-3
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
        "schema_version": "cpf.actuator_sizing/v0.2",
        "product_id": icd.product_metadata.id,
        "source_icd_sha256": compute_sha256(product_root / "spec/icd.yaml"),
        "mjcf_file": "artifacts/sim/robot.mjcf",
        "render_png": f"artifacts/sim/{render_path.name}" if render_saved else None,
        "workspace_check": {
            "grid_points_tested": total_pts,
            "self_collision_count": len(collision_pts),
            "reachability_pct": round(reachability_pct, 2),
            "collisions": collision_pts,
        },
        "joints": joint_metrics,
        "max_torque_utilization_pct": round(max(actuated_utils, default=0.0), 2),
        "power_estimate": {
            "peak_mechanical_w": round(peak_mech_w, 3),
            "peak_electrical_w": round(peak_elec_w, 3),
            "power_budget_w": icd.electrical_architecture.power_budget_w,
            "peak_vbus_current_a": round(peak_bus_current_a, 3),
        },
    }

    out_path = product_root / "artifacts/sim/actuator_sizing.json"
    out_path.write_text(json.dumps(sizing, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return sizing


def _parse_calculix_dat_max_vm(dat_path: Path) -> tuple[float, float]:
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
    import gmsh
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


def _generic_z_end_bcs(coords: Any) -> tuple[list[int], list[int]]:
    """Generic fallback BC: fix bottom 8% of Z extent, load top 8% of Z extent."""
    import numpy as np

    min_z = float(np.min(coords[:, 2]))
    max_z = float(np.max(coords[:, 2]))
    span = max(max_z - min_z, 1.0)
    fixed = [i for i, (_x, _y, z) in enumerate(coords, 1) if z <= min_z + 0.08 * span]
    loaded = [i for i, (_x, _y, z) in enumerate(coords, 1) if z >= max_z - 0.08 * span]
    return fixed, loaded


def run_tilt_bracket_linear_fea(repo_root: Path) -> dict[str, Any]:
    """Run CalculiX linear static FEA on load-bearing brackets for any product."""
    import numpy as np

    product_root = repo_root
    icd, _req, _issues = load_and_validate_icd(
        product_root / "spec/icd.yaml", repo_root=product_root
    )
    manifest: dict[str, Any] = json.loads(
        (product_root / "artifacts/mcad/mass_properties.json").read_text(encoding="utf-8")
    )
    fea_dir = product_root / "artifacts/fea"
    part_results: dict[str, dict[str, Any]] = {}

    if (product_root / "artifacts/mcad/tilt_bracket.step").is_file():
        # pan_tilt_v01 dual-bracket stall torque case
        tilt_j = next(j for j in icd.kinematic_chain.joints if j.id == "tilt")
        com_mm = float(
            icd.mechanical_interfaces.link_parameters.model_dump().get(
                "tilt_axis_to_payload_com_mm", 45.0
            )
        )
        total_load_n = tilt_j.joint_peak_torque_nm / max(com_mm * 1e-3, 1e-3)

        def _tilt_bcs(coords: Any) -> tuple[list[int], list[int]]:
            max_z = float(np.max(coords[:, 2]))
            fixed = [i for i, (_x, y, z) in enumerate(coords, 1) if abs(y) >= 44.5 and z <= 118.0]
            loaded = [i for i, (_x, _y, z) in enumerate(coords, 1) if z >= max_z - 0.2]
            return fixed, loaded

        def _yoke_bcs(coords: Any) -> tuple[list[int], list[int]]:
            min_z = float(np.min(coords[:, 2]))
            fixed = [i for i, (_x, _y, z) in enumerate(coords, 1) if z <= min_z + 1.0]
            loaded = [
                i for i, (_x, y, z) in enumerate(coords, 1) if abs(y) >= 50.0 and z >= 110.0
            ]
            return fixed, loaded

        part_results["tilt_bracket"] = _solve_step_linear_fea(
            product_root / "artifacts/mcad/tilt_bracket.step",
            fea_dir,
            "tilt_bracket_stall",
            total_load_n,
            _tilt_bcs,
        )
        part_results["pan_yoke"] = _solve_step_linear_fea(
            product_root / "artifacts/mcad/pan_yoke.step",
            fea_dir,
            "pan_yoke_stall",
            total_load_n,
            _yoke_bcs,
            mesh_min=4.5,
            mesh_max=8.5,
        )
    else:
        # Generic multi-product FEA: solve declared `fea_targets` (e.g., cart_carriage)
        fea_targets = list(manifest.get("fea_targets", []))
        if not fea_targets:
            # Default to first Al_6061_T6 structural part
            al_parts = [p["name"] for p in manifest["parts"] if "Al_" in str(p.get("material", ""))]
            fea_targets = [{"part": al_parts[0], "load_n": 30.0}] if al_parts else []

        for tgt in fea_targets:
            pname = str(tgt["part"])
            load_n = float(tgt.get("load_n", 30.0))
            step_file = product_root / f"artifacts/mcad/{pname}.step"
            part_results[pname] = _solve_step_linear_fea(
                step_file,
                fea_dir,
                f"{pname}_stall",
                load_n,
                _generic_z_end_bcs,
                mesh_min=4.0,
                mesh_max=7.5,
            )

    min_sf = min(float(v["safety_factor"]) for v in part_results.values())
    max_vm = max(float(v["max_von_mises_mpa"]) for v in part_results.values())
    max_disp = max(float(v["max_displacement_mm"]) for v in part_results.values())
    target_sf = icd.verification_targets.min_fea_safety_factor

    summary: dict[str, Any] = {
        "schema_version": "cpf.fea_summary/v0.2",
        "product_id": icd.product_metadata.id,
        "source_icd_sha256": compute_sha256(product_root / "spec/icd.yaml"),
        "part": "+".join(sorted(part_results.keys())),
        "material": "Al_6061_T6",
        "yield_strength_mpa": AL6061_YIELD_MPA,
        "solver": "CalculiX_ccx_C3D4",
        "max_von_mises_mpa": round(max_vm, 4),
        "max_displacement_mm": round(max_disp, 5),
        "safety_factor": round(min_sf, 2),
        "target_min_safety_factor": target_sf,
        "passed": min_sf >= target_sf,
        "parts": part_results,
    }

    summary_path = fea_dir / "fea_summary.json"
    summary_path.write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return summary


def verify_stage3_sim(repo_root: Path) -> tuple[dict[str, Any], list[SimCheckIssue]]:
    """Verify Stage 3 artifacts (`robot.mjcf`, `actuator_sizing.json`, `fea_summary.json`)."""
    product_root = repo_root
    issues: list[SimCheckIssue] = []
    icd, _req, s1_issues = load_and_validate_icd(
        product_root / "spec/icd.yaml", repo_root=product_root
    )
    if s1_issues:
        return {}, [SimCheckIssue("stage1_invalid", i.message) for i in s1_issues]

    expected_sha = compute_sha256(product_root / "spec/icd.yaml")
    sizing_path = product_root / "artifacts/sim/actuator_sizing.json"
    mjcf_path = product_root / "artifacts/sim/robot.mjcf"
    fea_path = product_root / "artifacts/fea/fea_summary.json"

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
                f"Max effort utilization {max_util:.2f}% exceeds target {target_util:.1f}%",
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
