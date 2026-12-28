"""Compile artifacts/mcad/mass_properties.json + spec/icd.yaml -> artifacts/sim/robot.mjcf.

Converts canonical mm/kg/deg CAD exports into SI-meter MuJoCo MJCF while keeping
STL mesh files in canonical mm via `scale="0.001 0.001 0.001"`. Aggregates multi-part
link inertias via the Parallel Axis Theorem.
"""

from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import numpy as np  # type: ignore[import-not-found]

from factory.icd.validator import load_and_validate_icd

MM_TO_M = 1e-3

PART_RGBA: dict[str, str] = {
    "base_housing": "0.20 0.24 0.29 1.0",
    "pan_yoke": "0.76 0.79 0.83 1.0",
    "tilt_bracket": "0.22 0.52 0.84 1.0",
    "payload_plate": "0.90 0.48 0.16 1.0",
    "motor_pan": "0.12 0.12 0.14 1.0",
    "motor_tilt": "0.12 0.12 0.14 1.0",
}


def _inertia_dict_to_mat(d: dict[str, float]) -> np.ndarray:
    return np.array(
        [
            [d["ixx"], d["ixy"], d["ixz"]],
            [d["ixy"], d["iyy"], d["iyz"]],
            [d["ixz"], d["iyz"], d["izz"]],
        ],
        dtype=float,
    )


def _aggregate_link_inertia(
    parts: list[dict[str, Any]],
    body_origin_mm: tuple[float, float, float],
    extra_bodies: list[tuple[float, tuple[float, float, float], np.ndarray]] | None = None,
) -> tuple[float, np.ndarray, np.ndarray]:
    """Compute composite mass (kg), CoM in body frame (m), and full inertia tensor (kg*m^2)."""
    origin_m = np.array(body_origin_mm, dtype=float) * MM_TO_M
    items: list[tuple[float, np.ndarray, np.ndarray]] = []
    for p in parts:
        mass = float(p["mass_kg"])
        com_local_m = np.array(p["center_of_mass_mm"], dtype=float) * MM_TO_M - origin_m
        i_com = _inertia_dict_to_mat(p["inertia_com_kg_m2"])
        items.append((mass, com_local_m, i_com))
    if extra_bodies:
        for mass, pos_world_mm, i_com in extra_bodies:
            com_local_m = np.array(pos_world_mm, dtype=float) * MM_TO_M - origin_m
            items.append((mass, com_local_m, i_com))

    total_mass = sum(m for m, _, _ in items)
    if total_mass <= 0.0:
        return 1e-3, np.zeros(3), np.eye(3) * 1e-6

    com_total = np.zeros(3, dtype=float)
    for m, c, _ in items:
        com_total += m * c
    com_total /= total_mass
    i_total = np.zeros((3, 3), dtype=float)
    for m, c, i_com in items:
        r = c - com_total
        r_sq = float(np.dot(r, r))
        i_shift = m * (r_sq * np.eye(3) - np.outer(r, r))
        i_total += i_com + i_shift

    return float(total_mass), com_total, i_total


def _fmt_vec(vals: Any) -> str:
    return " ".join(f"{float(v):.6f}" for v in vals)


def _fmt_fullinertia(mat: np.ndarray) -> str:
    # MuJoCo fullinertia order: Ixx Iyy Izz Ixy Ixz Iyz
    vals = [mat[0, 0], mat[1, 1], mat[2, 2], mat[0, 1], mat[0, 2], mat[1, 2]]
    return " ".join(f"{float(v):.8e}" for v in vals)


def compile_mjcf(
    repo_root: Path,
    payload_mass_kg: float | None = None,
    out_mjcf: Path | None = None,
) -> Path:
    """Compile artifacts/sim/robot.mjcf from mass_properties.json, STLs, and spec/icd.yaml."""
    icd, _req, issues = load_and_validate_icd(repo_root / "spec/icd.yaml", repo_root=repo_root)
    if issues:
        raise RuntimeError(f"ICD validation failed: {issues[0].message}")

    mp_path = repo_root / "artifacts/mcad/mass_properties.json"
    manifest: dict[str, Any] = json.loads(mp_path.read_text(encoding="utf-8"))

    sim_dir = repo_root / "artifacts/sim"
    sim_dir.mkdir(parents=True, exist_ok=True)
    target_path = out_mjcf if out_mjcf is not None else (sim_dir / "robot.mjcf")

    # Map parts by link_name
    by_link: dict[str, list[dict[str, Any]]] = {"base": [], "pan_yoke": [], "tilt_bracket": []}
    for part in manifest["parts"]:
        by_link.setdefault(str(part["link_name"]), []).append(part)

    pan_joint = next(j for j in icd.kinematic_chain.joints if j.id == "pan")
    tilt_joint = next(j for j in icd.kinematic_chain.joints if j.id == "tilt")
    pan_lim = icd.kinematic_chain.motion_limits["pan"]
    tilt_lim = icd.kinematic_chain.motion_limits["tilt"]

    pan_orig_mm: tuple[float, float, float] = (
        float(pan_joint.origin_mm[0]),
        float(pan_joint.origin_mm[1]),
        float(pan_joint.origin_mm[2]),
    )
    tilt_orig_mm: tuple[float, float, float] = (
        float(tilt_joint.origin_mm[0]),
        float(tilt_joint.origin_mm[1]),
        float(tilt_joint.origin_mm[2]),
    )
    tilt_rel_mm = (
        tilt_orig_mm[0] - pan_orig_mm[0],
        tilt_orig_mm[1] - pan_orig_mm[1],
        tilt_orig_mm[2] - pan_orig_mm[2],
    )

    # Payload inertia (solid cuboid 70x70x60 mm at CoM offset [0, 0, 45] mm above tilt axis)
    p_prof = icd.kinematic_chain.payload_profile
    p_mass = payload_mass_kg if payload_mass_kg is not None else p_prof.nominal_mass_kg
    px, py, pz = (float(v) * MM_TO_M for v in p_prof.bounding_box_mm)
    p_inertia = np.diag(
        [
            p_mass * (py**2 + pz**2) / 12.0,
            p_mass * (px**2 + pz**2) / 12.0,
            p_mass * (px**2 + py**2) / 12.0,
        ]
    )
    payload_world_com_mm = (
        tilt_orig_mm[0] + float(p_prof.com_offset_mm[0]),
        tilt_orig_mm[1] + float(p_prof.com_offset_mm[1]),
        tilt_orig_mm[2] + float(p_prof.com_offset_mm[2]),
    )

    yoke_mass, yoke_com, yoke_inertia = _aggregate_link_inertia(by_link["pan_yoke"], pan_orig_mm)
    tilt_mass, tilt_com, tilt_inertia = _aggregate_link_inertia(
        by_link["tilt_bracket"],
        tilt_orig_mm,
        extra_bodies=[(p_mass, payload_world_com_mm, p_inertia)],
    )

    root = ET.Element("mujoco", model=icd.product_metadata.id)
    ET.SubElement(
        root,
        "compiler",
        angle="degree",
        coordinate="local",
        meshdir="../mcad",
        inertiafromgeom="false",
    )
    ET.SubElement(
        root,
        "option",
        timestep=f"{1.0 / icd.software_contracts.control_loop_hz:.6f}",
        gravity="0 0 -9.81",
        integrator="RK4",
    )

    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "global", offwidth="800", offheight="600")
    ET.SubElement(visual, "headlight", ambient="0.45 0.45 0.45", diffuse="0.7 0.7 0.7")
    ET.SubElement(visual, "rgba", haze="0.12 0.16 0.22 1")

    asset = ET.SubElement(root, "asset")
    ET.SubElement(
        asset,
        "texture",
        name="grid_tex",
        type="2d",
        builtin="checker",
        rgb1="0.18 0.21 0.25",
        rgb2="0.24 0.28 0.33",
        width="256",
        height="256",
    )
    ET.SubElement(
        asset,
        "material",
        name="floor_mat",
        texture="grid_tex",
        texrepeat="8 8",
        reflectance="0.15",
    )

    # Register visual and collision STL meshes (canonical mm -> m via 0.001 scale)
    for part in manifest["parts"]:
        pname = str(part["name"])
        ET.SubElement(
            asset,
            "mesh",
            name=f"vis_{pname}",
            file=f"{pname}.stl",
            scale="0.001 0.001 0.001",
        )
    for link_name, col_file in sorted(manifest["collision_hulls"].items()):
        ET.SubElement(
            asset,
            "mesh",
            name=f"col_{link_name}",
            file=str(col_file),
            scale="0.001 0.001 0.001",
        )

    worldbody = ET.SubElement(root, "worldbody")
    ET.SubElement(
        worldbody,
        "light",
        pos="0.4 -0.4 0.7",
        dir="-0.4 0.4 -0.7",
        diffuse="0.85 0.85 0.85",
    )
    ET.SubElement(
        worldbody,
        "camera",
        name="iso_view",
        pos="0.26 -0.26 0.24",
        xyaxes="0.707 0.707 0.0 -0.35 0.35 0.87",
    )
    ET.SubElement(
        worldbody,
        "geom",
        name="floor",
        type="plane",
        size="0.5 0.5 0.01",
        material="floor_mat",
        contype="0",
        conaffinity="0",
    )

    # Link 0: Fixed base (world origin)
    base_body = ET.SubElement(worldbody, "body", name="base", pos="0 0 0")
    for p in by_link["base"]:
        pname = str(p["name"])
        ET.SubElement(
            base_body,
            "geom",
            name=f"geom_vis_{pname}",
            type="mesh",
            mesh=f"vis_{pname}",
            rgba=PART_RGBA.get(pname, "0.5 0.5 0.5 1.0"),
            contype="0",
            conaffinity="0",
        )
    ET.SubElement(
        base_body,
        "geom",
        name="geom_col_base",
        type="mesh",
        mesh="col_base",
        rgba="0.2 0.2 0.2 0.0",
        contype="1",
        conaffinity="1",
    )

    # Link 1: pan_yoke rotating about JNT_pan_z
    pan_body = ET.SubElement(
        base_body,
        "body",
        name="pan_yoke",
        pos=_fmt_vec(np.array(pan_orig_mm) * MM_TO_M),
    )
    ET.SubElement(
        pan_body,
        "inertial",
        pos=_fmt_vec(yoke_com),
        mass=f"{yoke_mass:.6f}",
        fullinertia=_fmt_fullinertia(yoke_inertia),
    )
    ET.SubElement(
        pan_body,
        "joint",
        name=pan_joint.cad_frame,
        type="hinge",
        axis=_fmt_vec(pan_joint.axis),
        limited="true",
        range=f"{pan_lim.min_deg:.3f} {pan_lim.max_deg:.3f}",
        damping=f"{pan_joint.estimated_damping_nm_s_rad:.6f}",
        frictionloss=f"{pan_joint.estimated_friction_nm:.6f}",
    )
    neg_pan_m = -np.array(pan_orig_mm) * MM_TO_M
    for p in by_link["pan_yoke"]:
        pname = str(p["name"])
        ET.SubElement(
            pan_body,
            "geom",
            name=f"geom_vis_{pname}",
            type="mesh",
            mesh=f"vis_{pname}",
            pos=_fmt_vec(neg_pan_m),
            rgba=PART_RGBA.get(pname, "0.7 0.7 0.7 1.0"),
            contype="0",
            conaffinity="0",
        )
    ET.SubElement(
        pan_body,
        "geom",
        name="geom_col_pan_yoke",
        type="mesh",
        mesh="col_pan_yoke",
        pos=_fmt_vec(neg_pan_m),
        rgba="0.7 0.7 0.7 0.0",
        contype="1",
        conaffinity="1",
    )

    # Link 2: tilt_bracket + payload_plate + optical sensor payload rotating about JNT_tilt_y
    tilt_body = ET.SubElement(
        pan_body,
        "body",
        name="tilt_bracket",
        pos=_fmt_vec(np.array(tilt_rel_mm) * MM_TO_M),
    )
    ET.SubElement(
        tilt_body,
        "inertial",
        pos=_fmt_vec(tilt_com),
        mass=f"{tilt_mass:.6f}",
        fullinertia=_fmt_fullinertia(tilt_inertia),
    )
    ET.SubElement(
        tilt_body,
        "joint",
        name=tilt_joint.cad_frame,
        type="hinge",
        axis=_fmt_vec(tilt_joint.axis),
        limited="true",
        range=f"{tilt_lim.min_deg:.3f} {tilt_lim.max_deg:.3f}",
        damping=f"{tilt_joint.estimated_damping_nm_s_rad:.6f}",
        frictionloss=f"{tilt_joint.estimated_friction_nm:.6f}",
    )
    neg_tilt_m = -np.array(tilt_orig_mm) * MM_TO_M
    for p in by_link["tilt_bracket"]:
        pname = str(p["name"])
        ET.SubElement(
            tilt_body,
            "geom",
            name=f"geom_vis_{pname}",
            type="mesh",
            mesh=f"vis_{pname}",
            pos=_fmt_vec(neg_tilt_m),
            rgba=PART_RGBA.get(pname, "0.2 0.5 0.8 1.0"),
            contype="0",
            conaffinity="0",
        )
    ET.SubElement(
        tilt_body,
        "geom",
        name="geom_col_tilt_bracket",
        type="mesh",
        mesh="col_tilt_bracket",
        pos=_fmt_vec(neg_tilt_m),
        rgba="0.2 0.5 0.8 0.0",
        contype="1",
        conaffinity="1",
    )
    # Optical payload envelope (70x70x60 mm seated above payload_plate, CoM at [0, 0, +45] mm)
    payload_rel_m = np.array(p_prof.com_offset_mm, dtype=float) * MM_TO_M
    ET.SubElement(
        tilt_body,
        "geom",
        name="geom_col_payload",
        type="box",
        pos=_fmt_vec(payload_rel_m),
        size=f"{px / 2.0:.6f} {py / 2.0:.6f} {pz / 2.0:.6f}",
        rgba="0.16 0.68 0.52 0.92",
        contype="1",
        conaffinity="1",
    )

    # Exclude adjacent parent-child joint pairs from contact checks (bearing contact zones)
    contact = ET.SubElement(root, "contact")
    ET.SubElement(contact, "exclude", body1="base", body2="pan_yoke")
    ET.SubElement(contact, "exclude", body1="pan_yoke", body2="tilt_bracket")

    # Actuators bounded to ICD peak joint torque (Nm)
    actuator = ET.SubElement(root, "actuator")
    ET.SubElement(
        actuator,
        "motor",
        name="pan_motor",
        joint=pan_joint.cad_frame,
        ctrlrange=f"{-pan_joint.joint_peak_torque_nm:.4f} {pan_joint.joint_peak_torque_nm:.4f}",
        ctrllimited="true",
    )
    ET.SubElement(
        actuator,
        "motor",
        name="tilt_motor",
        joint=tilt_joint.cad_frame,
        ctrlrange=f"{-tilt_joint.joint_peak_torque_nm:.4f} {tilt_joint.joint_peak_torque_nm:.4f}",
        ctrllimited="true",
    )

    # Sensors (encoders + torque sensors)
    sensor = ET.SubElement(root, "sensor")
    ET.SubElement(sensor, "jointpos", name="enc_pan", joint=pan_joint.cad_frame)
    ET.SubElement(sensor, "jointvel", name="vel_pan", joint=pan_joint.cad_frame)
    ET.SubElement(sensor, "jointpos", name="enc_tilt", joint=tilt_joint.cad_frame)
    ET.SubElement(sensor, "jointvel", name="vel_tilt", joint=tilt_joint.cad_frame)

    ET.indent(root, space="  ")
    xml_str = ET.tostring(root, encoding="unicode", xml_declaration=False)
    header = (
        f"<!-- AUTO-GENERATED FROM spec/icd.yaml + artifacts/mcad/mass_properties.json\n"
        f"     Product: {icd.product_metadata.id} | Payload: {p_mass:.3f} kg\n"
        f"     Source ICD SHA-256: {manifest['source_icd_sha256']}\n"
        f"     Source MCAD SHA-256: {manifest['mcad_source_sha256']} -->\n"
    )
    target_path.write_text(header + xml_str + "\n", encoding="utf-8")
    return target_path


def deg_to_rad(deg: float) -> float:
    return math.radians(deg)
