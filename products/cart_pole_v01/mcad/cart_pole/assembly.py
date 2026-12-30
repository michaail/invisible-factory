"""Parametric Inverted Pendulum on Motorized Linear Slider (`cart_pole_v01`).

Driven strictly by `artifacts/params/icd_params.json` (canonical SI units: mm, kg, deg).
Models hollow aluminum linear rail base with bench-anchor feet, PCB bay + standoffs,
RF keep-out window, end-pulley towers, BLDC drive motor, CNC 6061-T6 sliding cart
carriage (CalculiX FEA target), and cantilevered inverted pendulum rod.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import build123d as b3d
import numpy as np
import trimesh

DENSITY_AL_6061_T6 = 2700.0
DENSITY_PETG_GF = 1270.0
DENSITY_MOTOR_EQ = 4200.0

MM3_TO_M3 = 1e-9
MM5_RHO_TO_KGM2 = 1e-15


@dataclass(frozen=True)
class PartSpec:
    name: str
    link_name: str
    material: str
    density_kg_m3: float
    color_rgba: tuple[float, float, float, float]
    solid: b3d.Shape


def compute_mcad_source_sha256(mcad_dir: Path) -> str:
    h = hashlib.sha256()
    for py_file in sorted(mcad_dir.rglob("*.py")):
        h.update(py_file.relative_to(mcad_dir).as_posix().encode("utf-8"))
        h.update(py_file.read_bytes())
    return h.hexdigest()


def _joint_by_id(params: dict[str, Any], joint_id: str) -> dict[str, Any]:
    for j in params["joints"]:
        if j["id"] == joint_id:
            return dict(j)
    raise KeyError(f"Joint '{joint_id}' missing from icd_params.json")


def _mount_by_id(params: dict[str, Any], mount_id: str) -> dict[str, Any]:
    for m in params["mounting_patterns"]:
        if m["id"] == mount_id:
            return dict(m)
    raise KeyError(f"Mounting pattern '{mount_id}' missing from icd_params.json")


def build_rail_base(params: dict[str, Any]) -> b3d.Shape:
    """Build hollowed 520 mm aluminum linear rail base with anchor feet & PCB enclosure bay."""
    lp = params["link_parameters"]
    anchor = _mount_by_id(params, "rail_base_mount")
    pcb_mount = _mount_by_id(params, "controller_pcb_mount")

    span = float(lp["rail_span_mm"])            # 520.0 mm
    rail_h = float(lp["rail_height_mm"])        # 48.0 mm
    anchor_pitch_x = float(anchor["bolt_circle_or_pitch_mm"])  # 480.0 mm
    anchor_r = float(anchor["hole_diameter_mm"]) / 2.0         # 2.75 mm
    pcb_pitch = float(pcb_mount["bolt_circle_or_pitch_mm"])    # 62.0 mm
    pcb_r = float(pcb_mount["hole_diameter_mm"]) / 2.0         # 1.6 mm

    base_y = 64.0          # Y in [-32, +32] mm
    foot_y = 88.0          # Y in [-44, +44] mm at end anchor flanges
    tower_x = 24.0         # End-pulley towers at X in [+-236, +-260] (clear of cart +-226)
    bay_x = 92.0           # Central electronics bay under rail (X in [-46, +46])

    with b3d.BuildPart() as bp:
        # 1. Main longitudinal rail chassis (Z: 0 -> 48 mm, X: -260..+260, Y: -32..+32)
        with b3d.BuildSketch(b3d.Plane.XY):
            b3d.RectangleRounded(span, base_y, radius=4.0)
        b3d.extrude(amount=rail_h)

        # 2. Bench-anchor mounting feet at both ends (Z: 0 -> 8 mm)
        for sign in (-1.0, 1.0):
            with b3d.BuildSketch(b3d.Plane.XY):
                with b3d.Locations((sign * (span / 2.0 - 20.0), 0.0)):
                    b3d.RectangleRounded(40.0, foot_y, radius=4.0)
            b3d.extrude(amount=8.0)

        # 3. Left and right belt-pulley end towers rising to Z=68 mm (clear of cart max X=226 mm)
        for sign in (-1.0, 1.0):
            with b3d.BuildSketch(b3d.Plane.XY.offset(rail_h)):
                with b3d.Locations((sign * (span / 2.0 - tower_x / 2.0), 0.0)):
                    b3d.RectangleRounded(tower_x, base_y, radius=3.0)
            b3d.extrude(amount=20.0)

        # 4. Hollow longitudinal weight-relief & belt-return channel along rail (X: -232..+232)
        with b3d.BuildSketch(b3d.Plane.XY.offset(6.0)):
            b3d.RectangleRounded(span - 2.0 * tower_x - 8.0, base_y - 12.0, radius=4.0)
        b3d.extrude(amount=rail_h - 12.0, mode=b3d.Mode.SUBTRACT)

        # 5. Four internal M3 controller PCB standoffs in central electronics bay (Z: 6 -> 14 mm)
        with b3d.BuildSketch(b3d.Plane.XY.offset(6.0)):
            with b3d.GridLocations(pcb_pitch, pcb_pitch * 0.7, 2, 2):
                b3d.Circle(radius=3.5)
        b3d.extrude(amount=8.0)

        with b3d.BuildSketch(b3d.Plane.XY.offset(7.0)):
            with b3d.GridLocations(pcb_pitch, pcb_pitch * 0.7, 2, 2):
                b3d.Circle(radius=pcb_r)
        b3d.extrude(amount=8.0, mode=b3d.Mode.SUBTRACT)

        # 6. Four M5 bench-anchor through holes at ends (480 mm X pitch, 72 mm Y pitch)
        with b3d.BuildSketch(b3d.Plane.XY):
            with b3d.GridLocations(anchor_pitch_x, 72.0, 2, 2):
                b3d.Circle(radius=anchor_r)
        b3d.extrude(amount=10.0, mode=b3d.Mode.SUBTRACT)

        # 7. Side access window on -Y face for ESP32-S3 RF antenna keep-out & USB-C/CAN access
        with b3d.BuildSketch(b3d.Plane.XZ.offset(base_y / 2.0 + 2.0)):
            with b3d.Locations((0.0, 22.0)):
                b3d.RectangleRounded(bay_x - 16.0, 22.0, radius=4.0)
        b3d.extrude(amount=-12.0, mode=b3d.Mode.SUBTRACT)

        # 8. Belt drive pulley shaft bores in left & right end towers (Z = 58 mm)
        with b3d.BuildSketch(b3d.Plane.XZ.offset(base_y / 2.0 + 2.0)):
            for sign in (-1.0, 1.0):
                with b3d.Locations((sign * (span / 2.0 - tower_x / 2.0), 58.0)):
                    b3d.Circle(radius=5.0)
        b3d.extrude(amount=-(base_y + 4.0), mode=b3d.Mode.SUBTRACT)

    return bp.part


def build_motor_cart(params: dict[str, Any]) -> b3d.Shape:
    """Build representative BLDC belt-drive motor mounted on -X end tower (1 mm clear)."""
    span = float(params["link_parameters"]["rail_span_mm"])  # 520.0 mm
    x_face = -(span / 2.0 + 1.0)  # -261.0 mm (1 mm clear of rail_base at -260.0 mm)

    with b3d.BuildPart() as bp:
        with b3d.BuildSketch(b3d.Plane.YZ.offset(x_face)):
            with b3d.Locations((0.0, 52.0)):
                b3d.Circle(radius=21.0)
        b3d.extrude(amount=-17.0)  # X: -261 -> -278 mm (total X span 538 mm <= 560 mm)

        with b3d.BuildSketch(b3d.Plane.YZ.offset(x_face + 1.0)):
            with b3d.Locations((0.0, 52.0)):
                b3d.Circle(radius=4.0)
        b3d.extrude(amount=-19.0, mode=b3d.Mode.SUBTRACT)

    return bp.part


def build_cart_carriage(params: dict[str, Any]) -> b3d.Shape:
    """Build CNC 6061-T6 sliding cart carriage with front pendulum pivot bearing boss."""
    lp = params["link_parameters"]
    cart_x = float(lp["cart_width_x_mm"])        # 72.0 mm
    cart_y = float(lp["cart_depth_y_mm"])        # 68.0 mm (Y in [-34, +34])
    z0 = float(lp["rail_height_mm"]) + 2.0       # 50.0 mm (2 mm clearance above rail top Z=48)
    cart_h = 46.0                                # Z: 50 -> 96 mm
    piv_z = float(lp["pendulum_pivot_z_mm"])     # 80.0 mm
    piv_y = float(lp["pendulum_pivot_y_mm"])     # 50.0 mm

    boss_end_y = piv_y - 6.0                     # 44.0 mm (2 mm clear of pendulum_rod at Y=46)

    with b3d.BuildPart() as bp:
        # 1. Main sliding carriage block (Z: 50 -> 96 mm)
        with b3d.BuildSketch(b3d.Plane.XY.offset(z0)):
            b3d.RectangleRounded(cart_x, cart_y, radius=5.0)
        b3d.extrude(amount=cart_h)

        # 2. Front cantilevered bearing boss for JNT_pendulum_y (Y: 34 -> 44 mm around Z=80)
        with b3d.BuildSketch(b3d.Plane.XZ.offset(-(cart_y / 2.0 - 2.0))):
            with b3d.Locations((0.0, piv_z)):
                b3d.Circle(radius=14.0)
        b3d.extrude(amount=-(boss_end_y - (cart_y / 2.0 - 2.0)))

        # 3. Internal linear-bearing weight-reduction pocket (leaves 6 mm walls & top deck)
        with b3d.BuildSketch(b3d.Plane.XY.offset(z0 - 1.0)):
            b3d.RectangleRounded(cart_x - 14.0, cart_y - 16.0, radius=4.0)
        b3d.extrude(amount=cart_h - 10.0, mode=b3d.Mode.SUBTRACT)

        # 4. Pendulum encoder shaft bore through front boss (Ø10 mm at Z=80 mm)
        with b3d.BuildSketch(b3d.Plane.XZ.offset(-(boss_end_y + 2.0))):
            with b3d.Locations((0.0, piv_z)):
                b3d.Circle(radius=5.0)
        b3d.extrude(amount=20.0, mode=b3d.Mode.SUBTRACT)

        # 5. Four M3 top accessory mounting holes (50 x 46 mm pattern)
        with b3d.BuildSketch(b3d.Plane.XY.offset(z0 + cart_h - 12.0)):
            with b3d.GridLocations(50.0, 46.0, 2, 2):
                b3d.Circle(radius=1.7)
        b3d.extrude(amount=14.0, mode=b3d.Mode.SUBTRACT)

    return bp.part


def build_pendulum_rod(params: dict[str, Any]) -> b3d.Shape:
    """Build cantilevered 6061-T6 inverted pendulum rod rotating about JNT_pendulum_y."""
    lp = params["link_parameters"]
    piv_y = float(lp["pendulum_pivot_y_mm"])     # 50.0 mm
    piv_z = float(lp["pendulum_pivot_z_mm"])     # 80.0 mm
    rod_len = float(lp["pendulum_rod_length_mm"])  # 220.0 mm (reaches Z = 300 mm, bob at Z=312)
    thickness_y = 8.0                            # Y in [46, 54] (2 mm clear of cart boss at Y=44)
    rod_w = 14.0

    y_start = piv_y - thickness_y / 2.0          # 46.0 mm

    with b3d.BuildPart() as bp:
        with b3d.BuildSketch(b3d.Plane.XZ.offset(-y_start)):
            # Lower bearing hub around JNT_pendulum_y
            with b3d.Locations((0.0, piv_z)):
                b3d.Circle(radius=11.0)
            # Slender structural pendulum spar rising upward (+Z)
            with b3d.Locations((0.0, piv_z + rod_len / 2.0)):
                b3d.RectangleRounded(rod_w, rod_len, radius=3.0)
            # Upper bob mounting collar
            with b3d.Locations((0.0, piv_z + rod_len - 4.0)):
                b3d.RectangleRounded(24.0, 12.0, radius=3.0)
        b3d.extrude(amount=-thickness_y)

        # Pivot bearing shaft bore (Ø8 mm at Z=80 mm)
        with b3d.BuildSketch(b3d.Plane.XZ.offset(-(y_start - 1.0))):
            with b3d.Locations((0.0, piv_z)):
                b3d.Circle(radius=4.0)
        b3d.extrude(amount=-(thickness_y + 2.0), mode=b3d.Mode.SUBTRACT)

        # Weight-reduction lightening slots along the mid-spar
        with b3d.BuildSketch(b3d.Plane.XZ.offset(-(y_start - 1.0))):
            for z_slot in (piv_z + 55.0, piv_z + 115.0, piv_z + 170.0):
                with b3d.Locations((0.0, z_slot)):
                    b3d.RectangleRounded(6.0, 32.0, radius=2.5)
        b3d.extrude(amount=-(thickness_y + 2.0), mode=b3d.Mode.SUBTRACT)

    return bp.part


def build_cart_pole_parts(params: dict[str, Any]) -> list[PartSpec]:
    return [
        PartSpec(
            "rail_base",
            "base",
            "PETG_GF",
            DENSITY_PETG_GF,
            (0.20, 0.24, 0.29, 1.0),
            build_rail_base(params),
        ),
        PartSpec(
            "motor_cart",
            "base",
            "BLDC_COTS_EQ",
            DENSITY_MOTOR_EQ,
            (0.12, 0.12, 0.14, 1.0),
            build_motor_cart(params),
        ),
        PartSpec(
            "cart_carriage",
            "cart",
            "Al_6061_T6",
            DENSITY_AL_6061_T6,
            (0.22, 0.52, 0.84, 1.0),
            build_cart_carriage(params),
        ),
        PartSpec(
            "pendulum_rod",
            "pendulum",
            "Al_6061_T6",
            DENSITY_AL_6061_T6,
            (0.90, 0.48, 0.16, 1.0),
            build_pendulum_rod(params),
        ),
    ]


def _compute_part_mass_props(part: PartSpec) -> dict[str, Any]:
    solid = part.solid
    vol_mm3 = float(solid.volume)
    area_mm2 = float(solid.area)
    mass_kg = vol_mm3 * MM3_TO_M3 * part.density_kg_m3
    com = solid.center()
    bb = solid.bounding_box()
    raw_i = np.asarray(solid.matrix_of_inertia, dtype=float)
    inertia_kgm2 = raw_i * (part.density_kg_m3 * MM5_RHO_TO_KGM2)

    return {
        "name": part.name,
        "link_name": part.link_name,
        "material": part.material,
        "density_kg_m3": part.density_kg_m3,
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


def _check_pairwise_interferences(parts: list[PartSpec]) -> list[dict[str, Any]]:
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


def _export_convex_collision_mesh(solids: list[b3d.Shape], out_stl: Path) -> None:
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
    combined = trimesh.util.concatenate(meshes)
    hull = combined.convex_hull
    hull.export(str(out_stl))


def build_and_export(
    repo_root: Path,
    out_dir: Path | None = None,
) -> dict[str, Any]:
    """Build cart_pole_v01 STEP/STL/GLB/COL_*/mass_properties.json and return manifest."""
    params_path = repo_root / "artifacts/params/icd_params.json"
    params: dict[str, Any] = json.loads(params_path.read_text(encoding="utf-8"))
    target_dir = out_dir if out_dir is not None else (repo_root / "artifacts/mcad")
    target_dir.mkdir(parents=True, exist_ok=True)

    parts = build_cart_pole_parts(params)
    part_records = [_compute_part_mass_props(p) for p in parts]
    interferences = _check_pairwise_interferences(parts)

    labeled_children: list[b3d.Shape] = []
    links_to_solids: dict[str, list[b3d.Shape]] = {}
    glb_scene = trimesh.Scene()
    for p in parts:
        p.solid.label = p.name
        p.solid.color = b3d.Color(*p.color_rgba)
        b3d.export_step(p.solid, str(target_dir / f"{p.name}.step"))
        stl_path = target_dir / f"{p.name}.stl"
        b3d.export_stl(p.solid, str(stl_path), tolerance=0.1, angular_tolerance=0.15)
        mesh = trimesh.load_mesh(str(stl_path))
        if isinstance(mesh, trimesh.Trimesh):
            rgba_u8 = [int(round(c * 255)) for c in p.color_rgba]
            mesh.visual.face_colors = np.tile(rgba_u8, (len(mesh.faces), 1))
            glb_scene.add_geometry(mesh, node_name=p.name, geom_name=p.name)
        labeled_children.append(p.solid)
        links_to_solids.setdefault(p.link_name, []).append(p.solid)

    assembly = b3d.Compound(label="cart_pole_v01", children=labeled_children)
    b3d.export_step(assembly, str(target_dir / "cart_pole_assembly.step"))
    glb_scene.export(str(target_dir / "cart_pole_assembly.glb"))

    col_prefix = str(params["link_parameters"]["collision_hull_prefix"])
    col_files: dict[str, str] = {}
    for link_name, solids in sorted(links_to_solids.items()):
        col_stl = target_dir / f"{col_prefix}{link_name}.stl"
        _export_convex_collision_mesh(solids, col_stl)
        col_files[link_name] = col_stl.name

    all_mins = np.array([r["bbox_min_mm"] for r in part_records], dtype=float)
    all_maxs = np.array([r["bbox_max_mm"] for r in part_records], dtype=float)
    asm_min = all_mins.min(axis=0)
    asm_max = all_maxs.max(axis=0)
    asm_size = asm_max - asm_min

    electronics_allowance_kg = 0.12  # PCB + GT2 belt + pulleys + linear bearings + fasteners
    structural_and_motors_kg = sum(r["mass_kg"] for r in part_records)
    total_dry_mass_kg = structural_and_motors_kg + electronics_allowance_kg

    cart_j = _joint_by_id(params, "cart")
    pend_j = _joint_by_id(params, "pendulum")

    manifest: dict[str, Any] = {
        "schema_version": "cpf.mass_properties/v0.1",
        "product_id": params["product_id"],
        "product_version": params["product_version"],
        "mcad_ownership_mode": params["mcad_ownership_mode"],
        "source_icd_sha256": params["source_icd_sha256"],
        "mcad_source_sha256": compute_mcad_source_sha256(repo_root / "mcad/cart_pole"),
        "canonical_units": {
            "length": "mm",
            "mass": "kg",
            "angle": "deg",
            "inertia": "kg*m^2",
        },
        "assembly_step": "cart_pole_assembly.step",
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
        "fea_targets": [
            {"part": "cart_carriage", "load_n": float(cart_j["joint_peak_force_n"])},
        ],
        "joint_frames": {
            cart_j["cad_frame"]: {
                "joint_id": "cart",
                "parent_link": cart_j["parent_link"],
                "child_link": cart_j["child_link"],
                "origin_mm": cart_j["origin_mm"],
                "axis": cart_j["axis"],
            },
            pend_j["cad_frame"]: {
                "joint_id": "pendulum",
                "parent_link": pend_j["parent_link"],
                "child_link": pend_j["child_link"],
                "origin_mm": pend_j["origin_mm"],
                "axis": pend_j["axis"],
            },
        },
        "collision_hulls": col_files,
        "interferences": interferences,
        "parts": part_records,
    }

    mp_path = target_dir / "mass_properties.json"
    mp_path.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return manifest


if __name__ == "__main__":
    root = Path(__file__).resolve().parent.parent.parent
    result = build_and_export(root)
    print(
        f"Built {result['product_id']} ({len(result['parts'])} parts): "
        f"dry_mass={result['total_dry_mass_kg']:.3f} kg / {result['mass_budget_kg']:.2f} kg, "
        f"bbox={result['assembly_bbox_mm']['size']} mm, "
        f"interferences={len(result['interferences'])}"
    )
