"""Generic N-DOF CAD -> MuJoCo MJCF compiler (`P3-D01` / `P3-D02`).

Walks `spec/icd.yaml` `kinematic_chain.joints` generically:
  - Supports `revolute` (hinge, deg/Nm) and `prismatic` (slide, mm/N) joints
  - Supports both `actuated: true` (motor actuator) and `actuated: false` (passive/underactuated)
  - Aggregates multi-part CAD inertias via Parallel Axis Theorem
  - Keeps STL mesh assets strictly in canonical mm via `scale="0.001 0.001 0.001"`.
"""

from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import numpy as np

from factory.icd.models import ICDDocument, JointSpec
from factory.icd.validator import load_and_validate_icd

MM_TO_M = 1e-3

DEFAULT_RGBA: dict[str, str] = {
    "base_housing": "0.20 0.24 0.29 1.0",
    "rail_base": "0.20 0.24 0.29 1.0",
    "pan_yoke": "0.76 0.79 0.83 1.0",
    "cart_carriage": "0.22 0.52 0.84 1.0",
    "tilt_bracket": "0.22 0.52 0.84 1.0",
    "pendulum_rod": "0.90 0.48 0.16 1.0",
    "payload_plate": "0.90 0.48 0.16 1.0",
    "motor_pan": "0.12 0.12 0.14 1.0",
    "motor_tilt": "0.12 0.12 0.14 1.0",
    "motor_cart": "0.12 0.12 0.14 1.0",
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
    vals = [mat[0, 0], mat[1, 1], mat[2, 2], mat[0, 1], mat[0, 2], mat[1, 2]]
    return " ".join(f"{float(v):.8e}" for v in vals)


def _part_rgba(part: dict[str, Any]) -> str:
    if "color_rgba" in part:
        return " ".join(f"{float(c):.2f}" for c in part["color_rgba"])
    return DEFAULT_RGBA.get(str(part["name"]), "0.60 0.65 0.70 1.0")


def _add_link_geoms(
    body_elem: ET.Element,
    link_name: str,
    link_parts: list[dict[str, Any]],
    collision_hulls: dict[str, str],
    origin_world_mm: tuple[float, float, float],
) -> None:
    neg_orig_m = -np.array(origin_world_mm, dtype=float) * MM_TO_M
    pos_attr = _fmt_vec(neg_orig_m)
    for p in link_parts:
        pname = str(p["name"])
        ET.SubElement(
            body_elem,
            "geom",
            name=f"geom_vis_{pname}",
            type="mesh",
            mesh=f"vis_{pname}",
            pos=pos_attr,
            rgba=_part_rgba(p),
            contype="0",
            conaffinity="0",
        )
    if link_name in collision_hulls:
        ET.SubElement(
            body_elem,
            "geom",
            name=f"geom_col_{link_name}",
            type="mesh",
            mesh=f"col_{link_name}",
            pos=pos_attr,
            rgba="0.5 0.5 0.5 0.0",
            contype="1",
            conaffinity="1",
        )


def _attach_child_tree(
    parent_elem: ET.Element,
    parent_link: str,
    parent_origin_mm: tuple[float, float, float],
    joints_by_parent: dict[str, list[JointSpec]],
    icd: ICDDocument,
    by_link: dict[str, list[dict[str, Any]]],
    collision_hulls: dict[str, str],
    payload_link: str,
    payload_mass_kg: float,
) -> None:
    p_prof = icd.kinematic_chain.payload_profile
    px, py, pz = (float(v) * MM_TO_M for v in p_prof.bounding_box_mm)
    p_inertia = np.diag(
        [
            payload_mass_kg * (py**2 + pz**2) / 12.0,
            payload_mass_kg * (px**2 + pz**2) / 12.0,
            payload_mass_kg * (px**2 + py**2) / 12.0,
        ]
    )

    for joint in joints_by_parent.get(parent_link, []):
        j_orig_mm: tuple[float, float, float] = (
            float(joint.origin_mm[0]),
            float(joint.origin_mm[1]),
            float(joint.origin_mm[2]),
        )
        rel_mm = (
            j_orig_mm[0] - parent_origin_mm[0],
            j_orig_mm[1] - parent_origin_mm[1],
            j_orig_mm[2] - parent_origin_mm[2],
        )

        extra: list[tuple[float, tuple[float, float, float], np.ndarray]] = []
        if joint.child_link == payload_link:
            payload_world_com_mm = (
                j_orig_mm[0] + float(p_prof.com_offset_mm[0]),
                j_orig_mm[1] + float(p_prof.com_offset_mm[1]),
                j_orig_mm[2] + float(p_prof.com_offset_mm[2]),
            )
            extra.append((payload_mass_kg, payload_world_com_mm, p_inertia))

        link_mass, link_com, link_inertia = _aggregate_link_inertia(
            by_link.get(joint.child_link, []),
            j_orig_mm,
            extra_bodies=extra,
        )

        child_body = ET.SubElement(
            parent_elem,
            "body",
            name=joint.child_link,
            pos=_fmt_vec(np.array(rel_mm) * MM_TO_M),
        )
        ET.SubElement(
            child_body,
            "inertial",
            pos=_fmt_vec(link_com),
            mass=f"{link_mass:.6f}",
            fullinertia=_fmt_fullinertia(link_inertia),
        )

        lim = icd.kinematic_chain.motion_limits[joint.id]
        if joint.type == "revolute":
            assert lim.min_deg is not None and lim.max_deg is not None
            ET.SubElement(
                child_body,
                "joint",
                name=joint.cad_frame,
                type="hinge",
                axis=_fmt_vec(joint.axis),
                limited="true",
                range=f"{lim.min_deg:.3f} {lim.max_deg:.3f}",
                damping=f"{joint.estimated_damping_nm_s_rad:.6f}",
                frictionloss=f"{joint.estimated_friction_nm:.6f}",
            )
        else:
            assert lim.min_mm is not None and lim.max_mm is not None
            ET.SubElement(
                child_body,
                "joint",
                name=joint.cad_frame,
                type="slide",
                axis=_fmt_vec(joint.axis),
                limited="true",
                range=f"{lim.min_mm * MM_TO_M:.6f} {lim.max_mm * MM_TO_M:.6f}",
                damping=f"{joint.estimated_damping_n_s_m:.6f}",
                frictionloss=f"{joint.estimated_friction_n:.6f}",
            )

        _add_link_geoms(
            child_body,
            joint.child_link,
            by_link.get(joint.child_link, []),
            collision_hulls,
            j_orig_mm,
        )

        if joint.child_link == payload_link:
            payload_rel_m = np.array(p_prof.com_offset_mm, dtype=float) * MM_TO_M
            ET.SubElement(
                child_body,
                "geom",
                name="geom_col_payload",
                type="box",
                pos=_fmt_vec(payload_rel_m),
                size=f"{px / 2.0:.6f} {py / 2.0:.6f} {pz / 2.0:.6f}",
                rgba="0.16 0.68 0.52 0.92",
                contype="1",
                conaffinity="1",
            )

        _attach_child_tree(
            parent_elem=child_body,
            parent_link=joint.child_link,
            parent_origin_mm=j_orig_mm,
            joints_by_parent=joints_by_parent,
            icd=icd,
            by_link=by_link,
            collision_hulls=collision_hulls,
            payload_link=payload_link,
            payload_mass_kg=payload_mass_kg,
        )


def compile_mjcf(
    repo_root: Path,
    payload_mass_kg: float | None = None,
    out_mjcf: Path | None = None,
) -> Path:
    """Compile `<product_root>/artifacts/sim/robot.mjcf` generically for any product."""
    product_root = repo_root
    icd, _req, issues = load_and_validate_icd(
        product_root / "spec/icd.yaml", repo_root=product_root
    )
    if issues:
        raise RuntimeError(f"ICD validation failed: {issues[0].message}")

    mp_path = product_root / "artifacts/mcad/mass_properties.json"
    manifest: dict[str, Any] = json.loads(mp_path.read_text(encoding="utf-8"))

    sim_dir = product_root / "artifacts/sim"
    sim_dir.mkdir(parents=True, exist_ok=True)
    target_path = out_mjcf if out_mjcf is not None else (sim_dir / "robot.mjcf")

    by_link: dict[str, list[dict[str, Any]]] = {}
    for part in manifest["parts"]:
        by_link.setdefault(str(part["link_name"]), []).append(part)

    joints = icd.kinematic_chain.joints
    child_links = {j.child_link for j in joints}
    root_link = next((j.parent_link for j in joints if j.parent_link not in child_links), "base")
    payload_link = icd.kinematic_chain.payload_profile.attached_link or joints[-1].child_link

    joints_by_parent: dict[str, list[JointSpec]] = {}
    for j in joints:
        joints_by_parent.setdefault(j.parent_link, []).append(j)

    p_mass = (
        payload_mass_kg
        if payload_mass_kg is not None
        else icd.kinematic_chain.payload_profile.nominal_mass_kg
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

    for part in manifest["parts"]:
        pname = str(part["name"])
        ET.SubElement(
            asset,
            "mesh",
            name=f"vis_{pname}",
            file=f"{pname}.stl",
            scale="0.001 0.001 0.001",
        )
    collision_hulls = dict(manifest.get("collision_hulls", {}))
    for link_name, col_file in sorted(collision_hulls.items()):
        ET.SubElement(
            asset,
            "mesh",
            name=f"col_{link_name}",
            file=str(col_file),
            scale="0.001 0.001 0.001",
        )

    # Frame camera cleanly from assembly bounding box
    bbox_sz = manifest["assembly_bbox_mm"]["size"]
    span_m = max(float(bbox_sz["x"]), float(bbox_sz["y"]), float(bbox_sz["z"])) * MM_TO_M
    cam_dist = max(0.32, span_m * 1.45)

    worldbody = ET.SubElement(root, "worldbody")
    ET.SubElement(
        worldbody,
        "light",
        pos=f"{cam_dist:.2f} {-cam_dist:.2f} {cam_dist * 1.8:.2f}",
        dir="-0.4 0.4 -0.7",
        diffuse="0.85 0.85 0.85",
    )
    ET.SubElement(
        worldbody,
        "camera",
        name="iso_view",
        pos=f"{cam_dist * 0.78:.3f} {-cam_dist * 0.95:.3f} {cam_dist * 0.78:.3f}",
        xyaxes="0.76 0.65 0.0 -0.32 0.38 0.87",
    )
    ET.SubElement(
        worldbody,
        "geom",
        name="floor",
        type="plane",
        size="1.2 1.2 0.01",
        material="floor_mat",
        contype="0",
        conaffinity="0",
    )

    base_body = ET.SubElement(worldbody, "body", name=root_link, pos="0 0 0")
    _add_link_geoms(
        base_body,
        root_link,
        by_link.get(root_link, []),
        collision_hulls,
        (0.0, 0.0, 0.0),
    )

    _attach_child_tree(
        parent_elem=base_body,
        parent_link=root_link,
        parent_origin_mm=(0.0, 0.0, 0.0),
        joints_by_parent=joints_by_parent,
        icd=icd,
        by_link=by_link,
        collision_hulls=collision_hulls,
        payload_link=payload_link,
        payload_mass_kg=p_mass,
    )

    # Exclude adjacent parent-child joint pairs from contact collision checks
    contact = ET.SubElement(root, "contact")
    for j in joints:
        ET.SubElement(contact, "exclude", body1=j.parent_link, body2=j.child_link)

    # Actuators strictly for actuated joints only (passive joints remain unactuated!)
    actuator = ET.SubElement(root, "actuator")
    for j in joints:
        if not j.actuated:
            continue
        peak = j.joint_peak_torque_nm if j.type == "revolute" else j.joint_peak_force_n
        ET.SubElement(
            actuator,
            "motor",
            name=f"{j.id}_motor",
            joint=j.cad_frame,
            ctrlrange=f"{-peak:.4f} {peak:.4f}",
            ctrllimited="true",
        )

    sensor = ET.SubElement(root, "sensor")
    for j in joints:
        ET.SubElement(sensor, "jointpos", name=f"enc_{j.id}", joint=j.cad_frame)
        ET.SubElement(sensor, "jointvel", name=f"vel_{j.id}", joint=j.cad_frame)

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
