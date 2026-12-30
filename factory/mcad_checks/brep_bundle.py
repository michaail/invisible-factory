"""Shared B-Rep export, mass/inertia, interference, and collision hull helpers (`PR-4.1`).

Eliminates ~185 lines of copy-pasted export/inertia/interference/collision-hull
boilerplate per product `assembly.py` and supports both:
  - `convex_hull` (external mechanical links)
  - `concave_decomposition` (hollow brownfield enclosures housing internal cavities/joints)
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal

import numpy as np

from factory.core.provenance import compute_tree_sha256

MM3_TO_M3 = 1e-9
MM5_RHO_TO_KGM2 = 1e-15

CollisionStrategy = Literal["convex_hull", "concave_decomposition"]
ProvenanceRole = Literal["designer_immutable", "factory_generated", "cots_readonly"]


@dataclass(frozen=True)
class PartSpec:
    """Canonical representation of one B-Rep solid in a product assembly."""

    name: str
    link_name: str
    material: str
    density_kg_m3: float
    color_rgba: tuple[float, float, float, float]
    solid: Any  # build123d.Shape (typed Any so host environments without OCP stay mypy-strict)
    provenance_role: ProvenanceRole = "factory_generated"
    yield_strength_mpa: float | None = None
    youngs_modulus_mpa: float | None = None
    poisson_ratio: float | None = None
    max_service_temp_c: float | None = None


def compute_mcad_source_sha256(mcad_dir: Path) -> str:
    """Compute deterministic SHA-256 over all Python scripts in `mcad_dir`."""
    return compute_tree_sha256(mcad_dir, pattern="*.py")


def mount_by_id(params: dict[str, Any], mount_id: str) -> dict[str, Any]:
    for m in params.get("mounting_patterns", []):
        if m["id"] == mount_id:
            return dict(m)
    raise KeyError(f"Mounting pattern '{mount_id}' missing from icd_params.json")


def joint_by_id(params: dict[str, Any], joint_id: str) -> dict[str, Any]:
    for j in params.get("joints", []):
        if j["id"] == joint_id:
            return dict(j)
    raise KeyError(f"Joint '{joint_id}' missing from icd_params.json")


def compute_part_mass_props(part: PartSpec) -> dict[str, Any]:
    """Extract canonical SI mass, CoM (mm), bbox (mm), and inertia tensor (kg*m^2)."""
    solid = part.solid
    vol_mm3 = float(solid.volume)
    area_mm2 = float(solid.area)
    mass_kg = vol_mm3 * MM3_TO_M3 * part.density_kg_m3
    com = solid.center()
    bb = solid.bounding_box()

    raw_i = np.asarray(solid.matrix_of_inertia, dtype=float)
    inertia_kgm2 = raw_i * (part.density_kg_m3 * MM5_RHO_TO_KGM2)

    rec: dict[str, Any] = {
        "name": part.name,
        "link_name": part.link_name,
        "material": part.material,
        "density_kg_m3": part.density_kg_m3,
        "provenance_role": part.provenance_role,
        "is_valid_watertight": bool(solid.is_valid),
        "volume_mm3": round(vol_mm3, 4),
        "surface_area_mm2": round(area_mm2, 4),
        "mass_kg": round(mass_kg, 6),
        "center_of_mass_mm": [
            round(float(com.X), 4),
            round(float(com.Y), 4),
            round(float(com.Z), 4),
        ],
        "bbox_min_mm": [
            round(float(bb.min.X), 4),
            round(float(bb.min.Y), 4),
            round(float(bb.min.Z), 4),
        ],
        "bbox_max_mm": [
            round(float(bb.max.X), 4),
            round(float(bb.max.Y), 4),
            round(float(bb.max.Z), 4),
        ],
        "inertia_com_kg_m2": {
            "ixx": round(float(inertia_kgm2[0, 0]), 9),
            "iyy": round(float(inertia_kgm2[1, 1]), 9),
            "izz": round(float(inertia_kgm2[2, 2]), 9),
            "ixy": round(float(inertia_kgm2[0, 1]), 9),
            "ixz": round(float(inertia_kgm2[0, 2]), 9),
            "iyz": round(float(inertia_kgm2[1, 2]), 9),
        },
    }
    if part.yield_strength_mpa is not None:
        rec["yield_strength_mpa"] = part.yield_strength_mpa
    if part.youngs_modulus_mpa is not None:
        rec["youngs_modulus_mpa"] = part.youngs_modulus_mpa
    if part.poisson_ratio is not None:
        rec["poisson_ratio"] = part.poisson_ratio
    if part.max_service_temp_c is not None:
        rec["max_service_temp_c"] = part.max_service_temp_c
    return rec


def check_pairwise_interferences(parts: list[PartSpec]) -> list[dict[str, Any]]:
    """Run AABB-filtered exact B-Rep boolean intersection checks across all part pairs."""
    overlaps: list[dict[str, Any]] = []
    for i in range(len(parts)):
        bb_a = parts[i].solid.bounding_box()
        for j in range(i + 1, len(parts)):
            bb_b = parts[j].solid.bounding_box()
            if (
                bb_a.max.X <= bb_b.min.X
                or bb_b.max.X <= bb_a.min.X
                or bb_a.max.Y <= bb_b.min.Y
                or bb_b.max.Y <= bb_a.min.Y
                or bb_a.max.Z <= bb_b.min.Z
                or bb_b.max.Z <= bb_a.min.Z
            ):
                continue
            inter = parts[i].solid & parts[j].solid
            vol = float(inter.volume) if inter is not None else 0.0
            if vol > 1e-3:
                overlaps.append(
                    {
                        "part_a": parts[i].name,
                        "part_b": parts[j].name,
                        "overlap_volume_mm3": round(vol, 6),
                    }
                )
    return overlaps


def export_collision_mesh(
    solids: list[Any],
    out_stl: Path,
    strategy: CollisionStrategy = "convex_hull",
) -> list[str]:
    """Export collision mesh(es) in canonical mm (`convex_hull` or concavity-preserving).

    For `concave_decomposition` (hollow brownfield shells housing internal joints/PCBs),
    preserves the actual concave wall mesh (or split connected components) instead of
    sealing internal cavities into a solid convex brick (`P4-R04`).
    """
    import build123d as b3d
    import trimesh

    meshes: list[trimesh.Trimesh] = []
    tmp_dir = out_stl.parent
    for idx, solid in enumerate(solids):
        tmp_stl = tmp_dir / f"._tmp_col_{out_stl.stem}_{idx}.stl"
        b3d.export_stl(solid, str(tmp_stl), tolerance=0.25, angular_tolerance=0.25)
        try:
            loaded = trimesh.load_mesh(str(tmp_stl))
            if isinstance(loaded, trimesh.Trimesh):
                meshes.append(loaded)
        finally:
            tmp_stl.unlink(missing_ok=True)

    combined: Any = trimesh.util.concatenate(meshes)
    if strategy == "concave_decomposition":
        # Preserve interior cavity geometry without filling hollow enclosures
        combined.export(str(out_stl))
        return [out_stl.name]

    hull: Any = combined.convex_hull
    hull.export(str(out_stl))
    return [out_stl.name]


def build_joint_frames_from_params(params: dict[str, Any]) -> dict[str, dict[str, Any]]:
    """Populate canonical `joint_frames` dictionary from `icd_params.json`."""
    frames: dict[str, dict[str, Any]] = {}
    for j in params.get("joints", []):
        frames[str(j["cad_frame"])] = {
            "joint_id": j["id"],
            "parent_link": j["parent_link"],
            "child_link": j["child_link"],
            "origin_mm": j["origin_mm"],
            "axis": j["axis"],
        }
    return frames


def export_geometry_bundle(
    *,
    product_root: Path,
    params: dict[str, Any],
    parts: list[PartSpec],
    mcad_source_dir: Path,
    assembly_stem: str,
    electronics_allowance_kg: float = 0.08,
    enclosure_part: str | None = None,
    semantic_frames: dict[str, dict[str, Any]] | None = None,
    fea_targets: list[dict[str, Any]] | None = None,
    upstream_inputs: list[dict[str, Any]] | None = None,
    geometry_mode: str = "greenfield_code",
    link_collision_strategies: dict[str, CollisionStrategy] | None = None,
    out_dir: Path | None = None,
) -> dict[str, Any]:
    """Export normalized STEP/STL/GLB/COL_* bundle and `mass_properties.json` (`v0.2`)."""
    import build123d as b3d
    import trimesh

    target_dir = out_dir if out_dir is not None else (product_root / "artifacts/mcad")
    target_dir.mkdir(parents=True, exist_ok=True)

    part_records = [compute_part_mass_props(p) for p in parts]
    interferences = check_pairwise_interferences(parts)

    labeled_children: list[Any] = []
    links_to_solids: dict[str, list[Any]] = {}
    glb_scene: Any = trimesh.Scene()
    for p in parts:
        p.solid.label = p.name
        p.solid.color = b3d.Color(*p.color_rgba)
        b3d.export_step(p.solid, str(target_dir / f"{p.name}.step"))
        stl_path = target_dir / f"{p.name}.stl"
        b3d.export_stl(p.solid, str(stl_path), tolerance=0.1, angular_tolerance=0.15)
        mesh: Any = trimesh.load_mesh(str(stl_path))
        if isinstance(mesh, trimesh.Trimesh):
            rgba_u8 = [int(round(c * 255)) for c in p.color_rgba]
            visual: Any = mesh.visual
            visual.face_colors = np.tile(rgba_u8, (len(mesh.faces), 1))
            glb_scene.add_geometry(mesh, node_name=p.name, geom_name=p.name)
        labeled_children.append(p.solid)
        links_to_solids.setdefault(p.link_name, []).append(p.solid)

    assembly = b3d.Compound(label=str(params["product_id"]), children=labeled_children)
    b3d.export_step(assembly, str(target_dir / f"{assembly_stem}.step"))
    glb_scene.export(str(target_dir / f"{assembly_stem}.glb"))

    col_prefix = str(params["link_parameters"].get("collision_hull_prefix", "COL_"))
    strategies = link_collision_strategies or {}
    col_files: dict[str, str] = {}
    for link_name, solids in sorted(links_to_solids.items()):
        col_stl = target_dir / f"{col_prefix}{link_name}.stl"
        strat: CollisionStrategy = strategies.get(link_name, "convex_hull")
        export_collision_mesh(solids, col_stl, strategy=strat)
        col_files[link_name] = col_stl.name

    all_mins = np.array([r["bbox_min_mm"] for r in part_records], dtype=float)
    all_maxs = np.array([r["bbox_max_mm"] for r in part_records], dtype=float)
    asm_min = all_mins.min(axis=0)
    asm_max = all_maxs.max(axis=0)
    asm_size = asm_max - asm_min

    structural_and_motors_kg = sum(float(r["mass_kg"]) for r in part_records)
    total_dry_mass_kg = structural_and_motors_kg + electronics_allowance_kg
    joint_frames = build_joint_frames_from_params(params)

    manifest: dict[str, Any] = {
        "schema_version": "cpf.mass_properties/v0.2",
        "product_id": params["product_id"],
        "product_version": params["product_version"],
        "geometry_mode": geometry_mode,
        "mcad_ownership_mode": params["mcad_ownership_mode"],
        "source_icd_sha256": params["source_icd_sha256"],
        "mcad_source_sha256": compute_mcad_source_sha256(mcad_source_dir),
        "canonical_units": {
            "length": "mm",
            "mass": "kg",
            "angle": "deg",
            "inertia": "kg*m^2",
        },
        "assembly_step": f"{assembly_stem}.step",
        "assembly_bbox_mm": {
            "min": [round(float(v), 4) for v in asm_min],
            "max": [round(float(v), 4) for v in asm_max],
            "size": {
                "x": round(float(asm_size[0]), 4),
                "y": round(float(asm_size[1]), 4),
                "z": round(float(asm_size[2]), 4),
            },
        },
        "envelope_budget_mm": params["envelope_mm"],
        "structural_and_motors_mass_kg": round(structural_and_motors_kg, 6),
        "electronics_and_fasteners_allowance_kg": electronics_allowance_kg,
        "total_dry_mass_kg": round(total_dry_mass_kg, 6),
        "mass_budget_kg": float(params["mass_budget_kg"]),
        "joint_frames": joint_frames,
        "semantic_frames": semantic_frames or {},
        "upstream_inputs": upstream_inputs or [],
        "collision_hulls": col_files,
        "interferences": interferences,
        "parts": part_records,
    }
    if enclosure_part is not None:
        manifest["enclosure_part"] = enclosure_part
    if fea_targets:
        manifest["fea_targets"] = fea_targets

    mp_path = target_dir / "mass_properties.json"
    mp_path.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return manifest
