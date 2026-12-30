"""Parametric 2-DOF Motorized Camera/Sensor Pan-Tilt Gimbal (`pan_tilt_v01`).

Driven strictly by `artifacts/params/icd_params.json` (canonical SI units: mm, kg, deg).
Models real enclosures, wall thicknesses, mounting hole patterns, PCB standoffs,
RF keep-out window, hollow-shaft harness routing channel, bearing seats, and motor
housings. Exports STEP (color-coded assembly + individual parts), simplified convex
collision meshes (`COL_*.stl`), and SHA-256 stamped `mass_properties.json` with
`JNT_pan_z` and `JNT_tilt_y` frames.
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

# Material densities in kg/m^3 (Phase 1 Decision P1-01)
DENSITY_PETG_GF = 1270.0       # RF-transparent base housing (protects ESP32-S3 antenna)
DENSITY_AL_6061_T6 = 2700.0    # Structural pan yoke, tilt bracket, payload plate
DENSITY_MOTOR_EQ = 4200.0      # Representative copper/steel gimbal BLDC stator+rotor density

# Conversion: mm^3 -> m^3 is 1e-9; mm^5 * (kg/m^3) * 1e-15 -> kg*m^2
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


def _mount_by_id(params: dict[str, Any], mount_id: str) -> dict[str, Any]:
    for m in params["mounting_patterns"]:
        if m["id"] == mount_id:
            return dict(m)
    raise KeyError(f"Mounting pattern '{mount_id}' missing from icd_params.json")


def _joint_by_id(params: dict[str, Any], joint_id: str) -> dict[str, Any]:
    for j in params["joints"]:
        if j["id"] == joint_id:
            return dict(j)
    raise KeyError(f"Joint '{joint_id}' missing from icd_params.json")


def build_base_housing(params: dict[str, Any]) -> b3d.Shape:
    """Build RF-transparent base enclosure with M4 mounts, 70x70 PCB standoffs & cable bore."""
    lp = params["link_parameters"]
    base_mount = _mount_by_id(params, "base_mount")
    pcb_mount = _mount_by_id(params, "controller_pcb_mount")

    z_pan = float(lp["base_to_pan_shoulder_mm"])        # 65.0 mm
    wall = float(lp["base_wall_thickness_mm"])          # 4.0 mm
    pcb_x = float(lp["pcb_outline_mm"]["x"])            # 70.0 mm
    pcb_y = float(lp["pcb_outline_mm"]["y"])            # 70.0 mm

    base_pitch = float(base_mount["bolt_circle_or_pitch_mm"])   # 90.0 mm
    base_hole_r = float(base_mount["hole_diameter_mm"]) / 2.0   # 2.25 mm
    pcb_pitch = float(pcb_mount["bolt_circle_or_pitch_mm"])     # 62.0 mm
    pcb_hole_r = float(pcb_mount["hole_diameter_mm"]) / 2.0     # 1.6 mm

    flange_w = base_pitch + 26.0      # 116.0 mm (<= 160 mm envelope)
    flange_h = 6.0
    body_w = max(pcb_x, pcb_y) + 2.0 * wall + 16.0  # 94.0 mm (86 mm internal bay for 70 mm PCB)
    body_h = 42.0
    neck_top_z = z_pan - 2.5          # 62.5 mm (2.5 mm axial bearing clearance to pan_yoke)
    neck_od_r = 33.0
    cable_bore_r = 12.0               # 24 mm diameter hollow cable channel (`harness_service_loop`)

    with b3d.BuildPart() as bp:
        # 1. Base mounting flange (Z: 0 -> 6 mm)
        with b3d.BuildSketch(b3d.Plane.XY):
            b3d.RectangleRounded(flange_w, flange_w, radius=12.0)
        b3d.extrude(amount=flange_h)

        # 2. Main electronics enclosure body (Z: 0 -> 42 mm)
        with b3d.BuildSketch(b3d.Plane.XY):
            b3d.RectangleRounded(body_w, body_w, radius=10.0)
        b3d.extrude(amount=body_h)

        # 3. Upper cylindrical pan turret neck (Z: 42 -> 62.5 mm)
        with b3d.BuildSketch(b3d.Plane.XY.offset(body_h)):
            b3d.Circle(radius=neck_od_r)
        b3d.extrude(amount=neck_top_z - body_h)

        # 4. Hollow internal electronics bay (leaves 4.0 mm bottom floor and 4.0 mm walls)
        bay_w = body_w - 2.0 * wall
        bay_h = body_h - 2.0 * wall
        with b3d.BuildSketch(b3d.Plane.XY.offset(wall)):
            b3d.RectangleRounded(bay_w, bay_w, radius=6.0)
        b3d.extrude(amount=bay_h, mode=b3d.Mode.SUBTRACT)

        # 5. Four internal M3 controller PCB standoffs (Z: 4 -> 12 mm)
        with b3d.BuildSketch(b3d.Plane.XY.offset(wall)):
            with b3d.GridLocations(pcb_pitch, pcb_pitch, 2, 2):
                b3d.Circle(radius=3.8)
        b3d.extrude(amount=8.0)

        with b3d.BuildSketch(b3d.Plane.XY.offset(wall + 1.0)):
            with b3d.GridLocations(pcb_pitch, pcb_pitch, 2, 2):
                b3d.Circle(radius=pcb_hole_r)
        b3d.extrude(amount=8.0, mode=b3d.Mode.SUBTRACT)

        # 6. Four M4 base mounting through-holes (90 mm square pitch)
        with b3d.BuildSketch(b3d.Plane.XY):
            with b3d.GridLocations(base_pitch, base_pitch, 2, 2):
                b3d.Circle(radius=base_hole_r)
        b3d.extrude(amount=flange_h + 2.0, mode=b3d.Mode.SUBTRACT)

        # 7. Pan motor cavity (Ø44 mm, Z: 41.5 -> 62.5 mm) + upper bearing seat (Ø52 mm, 7 mm deep)
        with b3d.BuildSketch(b3d.Plane.XY.offset(body_h - 0.5)):
            b3d.Circle(radius=22.0)
        b3d.extrude(amount=neck_top_z - (body_h - 0.5) + 1.0, mode=b3d.Mode.SUBTRACT)

        with b3d.BuildSketch(b3d.Plane.XY.offset(neck_top_z - 7.0)):
            b3d.Circle(radius=26.0)
        b3d.extrude(amount=8.0, mode=b3d.Mode.SUBTRACT)

        # 8. Central hollow-shaft cable pass-through bore (24 mm dia, Z: 36 -> 63 mm)
        with b3d.BuildSketch(b3d.Plane.XY.offset(body_h - wall - 2.0)):
            b3d.Circle(radius=cable_bore_r)
        b3d.extrude(amount=neck_top_z - body_h + wall + 4.0, mode=b3d.Mode.SUBTRACT)

        # 9. -X IO connector cutout (USB-C + CAN Molex access into electronics bay)
        with b3d.BuildSketch(b3d.Plane.YZ.offset(-body_w / 2.0 - 1.0)):
            with b3d.Locations((0.0, 20.0)):
                b3d.RectangleRounded(28.0, 12.0, radius=2.5)
        b3d.extrude(amount=wall + 4.0, mode=b3d.Mode.SUBTRACT)

        # 10. +X RF antenna relief slot aligned with pcb_rf_antenna_keepout
        with b3d.BuildSketch(b3d.Plane.YZ.offset(body_w / 2.0 - wall - 1.0)):
            with b3d.Locations((0.0, 18.0)):
                b3d.RectangleRounded(22.0, 14.0, radius=3.0)
        b3d.extrude(amount=wall + 4.0, mode=b3d.Mode.SUBTRACT)

    return bp.part


def build_pan_yoke(params: dict[str, Any]) -> b3d.Shape:
    """Build 6061-T6 aluminum U-shaped pan yoke from JNT_pan_z (Z=65) to JNT_tilt_y (Z=115)."""
    lp = params["link_parameters"]
    z_pan = float(lp["base_to_pan_shoulder_mm"])             # 65.0 mm
    z_tilt = z_pan + float(lp["pan_to_tilt_axis_offset_mm"]) # 115.0 mm
    wall = float(lp["yoke_wall_thickness_mm"])               # 5.0 mm

    hub_r = 34.0
    hub_h = 8.0
    cable_bore_r = 12.0       # 24 mm central bore matching harness_service_loop
    arm_inner_y = 51.0        # 102 mm clear inner span between arms
    arm_outer_y = arm_inner_y + wall  # 56.0 mm (112 mm total width <= 160 mm)
    arm_x_width = 34.0        # 34 mm chord along X
    crossbar_z0 = z_pan + 3.0 # 68.0 mm
    crossbar_h = 8.0          # top at 76.0 mm (keeps 4 mm clearance at +90 deg payload tilt)
    boss_r = 17.0             # tilt bearing boss radius around Z = 115 mm

    with b3d.BuildPart() as bp:
        # 1. Rotary pan hub & drive flange (Z: 65 -> 73 mm)
        with b3d.BuildSketch(b3d.Plane.XY.offset(z_pan)):
            b3d.Circle(radius=hub_r)
        b3d.extrude(amount=hub_h)

        # 2. Yoke lower crossbar spanning between left & right arms (Z: 68 -> 76 mm)
        with b3d.BuildSketch(b3d.Plane.XY.offset(crossbar_z0)):
            b3d.RectangleRounded(arm_x_width, 2.0 * arm_outer_y, radius=6.0)
        b3d.extrude(amount=crossbar_h)

        # 3. Left (-Y) and Right (+Y) vertical structural yoke arms rising to tilt axis
        for sign in (-1.0, 1.0):
            y_start = arm_inner_y if sign > 0 else -arm_outer_y
            with b3d.BuildSketch(b3d.Plane.XZ.offset(-y_start)):
                # Note: Plane.XZ normal is -Y, so offset(-y_start) puts plane at Y = y_start
                with b3d.Locations((0.0, (crossbar_z0 + z_tilt) / 2.0)):
                    b3d.Rectangle(arm_x_width, z_tilt - crossbar_z0)
                with b3d.Locations((0.0, z_tilt)):
                    b3d.Circle(radius=boss_r)
            b3d.extrude(amount=-wall)

        # 4. Central hollow cable pass-through bore (24 mm dia through hub & crossbar)
        with b3d.BuildSketch(b3d.Plane.XY.offset(z_pan - 1.0)):
            b3d.Circle(radius=cable_bore_r)
        b3d.extrude(amount=hub_h + crossbar_h + 4.0, mode=b3d.Mode.SUBTRACT)

        # 5. Four M3 pan-drive coupling mounting holes (BCD 46 mm)
        with b3d.BuildSketch(b3d.Plane.XY.offset(z_pan - 1.0)):
            with b3d.PolarLocations(radius=23.0, count=4, start_angle=45.0):
                b3d.Circle(radius=1.7)
        b3d.extrude(amount=hub_h + crossbar_h + 4.0, mode=b3d.Mode.SUBTRACT)

        # 6. Coaxial tilt bearing bores through both arms at JNT_tilt_y (Z = 115 mm)
        with b3d.BuildSketch(b3d.Plane.XZ.offset(arm_outer_y + 2.0)):
            with b3d.Locations((0.0, z_tilt)):
                b3d.Circle(radius=8.0)
        b3d.extrude(amount=-(2.0 * arm_outer_y + 4.0), mode=b3d.Mode.SUBTRACT)

        # 7. Weight-reduction pocket slots in both vertical arms (below bearing boss)
        with b3d.BuildSketch(b3d.Plane.XZ.offset(arm_outer_y + 2.0)):
            with b3d.Locations((0.0, z_pan + 24.0)):
                b3d.RectangleRounded(16.0, 14.0, radius=4.0)
        b3d.extrude(amount=-(2.0 * arm_outer_y + 4.0), mode=b3d.Mode.SUBTRACT)

        # 8. Tilt motor / encoder 4x M3 bolt pattern on +Y arm around tilt axis (BCD 26 mm)
        with b3d.BuildSketch(b3d.Plane.XZ.offset(-arm_inner_y + 1.0)):
            with b3d.Locations((0.0, z_tilt)):
                with b3d.PolarLocations(radius=13.0, count=4, start_angle=45.0):
                    b3d.Circle(radius=1.7)
        b3d.extrude(amount=-(wall + 2.0), mode=b3d.Mode.SUBTRACT)

    return bp.part


def build_tilt_bracket(params: dict[str, Any]) -> b3d.Shape:
    """Build 6061-T6 aluminum tilt cradle rotating about JNT_tilt_y (Z=115 mm)."""
    lp = params["link_parameters"]
    payload_mount = _mount_by_id(params, "payload_mount")

    z_pan = float(lp["base_to_pan_shoulder_mm"])             # 65.0 mm
    z_tilt = z_pan + float(lp["pan_to_tilt_axis_offset_mm"]) # 115.0 mm
    wall = float(lp["tilt_bracket_thickness_mm"])            # 4.0 mm
    payload_pitch = float(payload_mount["bolt_circle_or_pitch_mm"])  # 36.0 mm
    payload_hole_r = float(payload_mount["hole_diameter_mm"]) / 2.0  # 1.7 mm

    cheek_outer_y = 49.0             # 2.0 mm clearance to pan_yoke inner wall at Y = 51.0 mm
    cheek_inner_y = cheek_outer_y - wall  # 45.0 mm
    saddle_z0 = z_tilt + 6.8         # 121.8 mm (puts payload_plate top flush at Z=130.0 mm)
    saddle_z1 = saddle_z0 + wall     # 125.8 mm
    saddle_x = 52.0                  # X in [-26, +26] mm
    cheek_r = 13.0                   # journal cheek radius around Z = 115 mm

    with b3d.BuildPart() as bp:
        # 1. Horizontal payload saddle deck (Z: 124 -> 128 mm)
        with b3d.BuildSketch(b3d.Plane.XY.offset(saddle_z0)):
            b3d.RectangleRounded(saddle_x, 2.0 * cheek_outer_y, radius=4.0)
        b3d.extrude(amount=wall)

        # 2. Left & right tilt pivot cheek plates (descending from Z=128 down to Z=102 mm)
        for sign in (-1.0, 1.0):
            y_start = cheek_inner_y if sign > 0 else -cheek_outer_y
            with b3d.BuildSketch(b3d.Plane.XZ.offset(-y_start)):
                with b3d.Locations((0.0, z_tilt)):
                    b3d.Circle(radius=cheek_r)
                with b3d.Locations((0.0, (z_tilt + saddle_z1) / 2.0)):
                    b3d.Rectangle(2.0 * cheek_r, saddle_z1 - z_tilt)
            b3d.extrude(amount=-wall)

        # 3. Tilt shaft through-bores at JNT_tilt_y (8 mm shaft dia)
        with b3d.BuildSketch(b3d.Plane.XZ.offset(cheek_outer_y + 2.0)):
            with b3d.Locations((0.0, z_tilt)):
                b3d.Circle(radius=4.0)
        b3d.extrude(amount=-(2.0 * cheek_outer_y + 4.0), mode=b3d.Mode.SUBTRACT)

        # 4. Matching 4x M3 payload mounting through-holes on saddle deck (36 mm square pitch)
        with b3d.BuildSketch(b3d.Plane.XY.offset(saddle_z0 - 1.0)):
            with b3d.GridLocations(payload_pitch, payload_pitch, 2, 2):
                b3d.Circle(radius=payload_hole_r)
        b3d.extrude(amount=wall + 2.0, mode=b3d.Mode.SUBTRACT)

        # 5. Central cable relief slot in saddle deck
        with b3d.BuildSketch(b3d.Plane.XY.offset(saddle_z0 - 1.0)):
            b3d.RectangleRounded(16.0, 16.0, radius=4.0)
        b3d.extrude(amount=wall + 2.0, mode=b3d.Mode.SUBTRACT)

    return bp.part


def build_payload_plate(params: dict[str, Any]) -> b3d.Shape:
    """Build 6061-T6 camera mounting plate bolted atop tilt_bracket (Z: 128.2 -> 132.2 mm)."""
    lp = params["link_parameters"]
    payload_mount = _mount_by_id(params, "payload_mount")

    z_pan = float(lp["base_to_pan_shoulder_mm"])             # 65.0 mm
    z_tilt = z_pan + float(lp["pan_to_tilt_axis_offset_mm"]) # 115.0 mm
    bracket_wall = float(lp["tilt_bracket_thickness_mm"])    # 4.0 mm
    payload_pitch = float(payload_mount["bolt_circle_or_pitch_mm"])  # 36.0 mm
    payload_hole_r = float(payload_mount["hole_diameter_mm"]) / 2.0  # 1.7 mm

    plate_z0 = z_tilt + 6.8 + bracket_wall + 0.2  # 126.0 mm (top at 130.0 mm, flush with payload)
    plate_h = 4.0
    plate_w = 72.0

    with b3d.BuildPart() as bp:
        with b3d.BuildSketch(b3d.Plane.XY.offset(plate_z0)):
            b3d.RectangleRounded(plate_w, plate_w, radius=6.0)
        b3d.extrude(amount=plate_h)

        # 4x M3 camera/sensor mounting pattern (36 mm pitch)
        with b3d.BuildSketch(b3d.Plane.XY.offset(plate_z0 - 1.0)):
            with b3d.GridLocations(payload_pitch, payload_pitch, 2, 2):
                b3d.Circle(radius=payload_hole_r)
        b3d.extrude(amount=plate_h + 2.0, mode=b3d.Mode.SUBTRACT)

        # Central 1/4"-20 standard tripod/camera clearance slot (6.6 mm dia)
        with b3d.BuildSketch(b3d.Plane.XY.offset(plate_z0 - 1.0)):
            b3d.Circle(radius=3.3)
        b3d.extrude(amount=plate_h + 2.0, mode=b3d.Mode.SUBTRACT)

    return bp.part


def build_motor_housing(center_xyz: tuple[float, float, float], axis: str) -> b3d.Shape:
    """Build representative gimbal BLDC motor envelope (42 mm OD x 20 mm, hollow shaft)."""
    cx, cy, cz = center_xyz
    if axis == "z":
        plane = b3d.Plane.XY.offset(cz - 10.0)
        with b3d.BuildPart() as bp:
            with b3d.BuildSketch(plane):
                with b3d.Locations((cx, cy)):
                    b3d.Circle(radius=21.0)
            b3d.extrude(amount=20.0)
            with b3d.BuildSketch(plane.offset(-1.0)):
                with b3d.Locations((cx, cy)):
                    b3d.Circle(radius=12.5)
            b3d.extrude(amount=22.0, mode=b3d.Mode.SUBTRACT)
        return bp.part

    # Axis == "y": mounted externally on +Y yoke arm (Y = 56.5 -> 76.5 mm, total Y <= 76.5 < 80 mm)
    plane = b3d.Plane.XZ.offset(-cy)
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch(plane):
            with b3d.Locations((cx, cz)):
                b3d.Circle(radius=20.0)
        b3d.extrude(amount=-18.0)
        with b3d.BuildSketch(plane.offset(1.0)):
            with b3d.Locations((cx, cz)):
                b3d.Circle(radius=5.0)
        b3d.extrude(amount=-20.0, mode=b3d.Mode.SUBTRACT)
    return bp.part


def build_pan_tilt_parts(params: dict[str, Any]) -> list[PartSpec]:
    """Construct all parametric parts of pan_tilt_v01 from icd_params.json."""
    lp = params["link_parameters"]
    z_pan = float(lp["base_to_pan_shoulder_mm"])
    z_tilt = z_pan + float(lp["pan_to_tilt_axis_offset_mm"])
    yoke_outer_y = 51.0 + float(lp["yoke_wall_thickness_mm"])  # 56.0 mm

    base = build_base_housing(params)
    yoke = build_pan_yoke(params)
    tilt = build_tilt_bracket(params)
    plate = build_payload_plate(params)
    motor_pan = build_motor_housing((0.0, 0.0, z_pan - 13.0), axis="z")
    motor_tilt = build_motor_housing((0.0, yoke_outer_y + 0.5, z_tilt), axis="y")

    return [
        PartSpec(
            "base_housing", "base", "PETG_GF", DENSITY_PETG_GF, (0.20, 0.24, 0.29, 1.0), base
        ),
        PartSpec(
            "pan_yoke", "pan_yoke", "Al_6061_T6", DENSITY_AL_6061_T6, (0.76, 0.79, 0.83, 1.0), yoke
        ),
        PartSpec(
            "tilt_bracket",
            "tilt_bracket",
            "Al_6061_T6",
            DENSITY_AL_6061_T6,
            (0.22, 0.52, 0.84, 1.0),
            tilt,
        ),
        PartSpec(
            "payload_plate",
            "tilt_bracket",
            "Al_6061_T6",
            DENSITY_AL_6061_T6,
            (0.90, 0.48, 0.16, 1.0),
            plate,
        ),
        PartSpec(
            "motor_pan",
            "base",
            "BLDC_COTS_EQ",
            DENSITY_MOTOR_EQ,
            (0.12, 0.12, 0.14, 1.0),
            motor_pan,
        ),
        PartSpec(
            "motor_tilt",
            "pan_yoke",
            "BLDC_COTS_EQ",
            DENSITY_MOTOR_EQ,
            (0.12, 0.12, 0.14, 1.0),
            motor_tilt,
        ),
    ]


def _compute_part_mass_props(part: PartSpec) -> dict[str, Any]:
    solid = part.solid
    vol_mm3 = float(solid.volume)
    area_mm2 = float(solid.area)
    mass_kg = vol_mm3 * MM3_TO_M3 * part.density_kg_m3
    com = solid.center()
    bb = solid.bounding_box()

    # build123d matrix_of_inertia is returned around center of mass for unit density in mm^5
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
            # Quick AABB reject before exact B-Rep boolean intersection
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
    """Export simplified convex collision hull (`COL_<link>.stl`) in canonical mm."""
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
    """Build pan_tilt_v01, export STEP/STL/COL_*/mass_properties.json, and return manifest."""
    params_path = repo_root / "artifacts/params/icd_params.json"
    params: dict[str, Any] = json.loads(params_path.read_text(encoding="utf-8"))
    target_dir = out_dir if out_dir is not None else (repo_root / "artifacts/mcad")
    target_dir.mkdir(parents=True, exist_ok=True)

    parts = build_pan_tilt_parts(params)
    part_records = [_compute_part_mass_props(p) for p in parts]
    interferences = _check_pairwise_interferences(parts)

    # Export individual STEP + STL meshes, colored XCAF assembly STEP, and viewer GLB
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

    assembly = b3d.Compound(label="pan_tilt_v01", children=labeled_children)
    b3d.export_step(assembly, str(target_dir / "pan_tilt_assembly.step"))
    glb_scene.export(str(target_dir / "pan_tilt_assembly.glb"))

    # Export simplified convex collision hulls (`COL_<link>.stl`) per SC-02 / R-08
    col_prefix = str(params["link_parameters"]["collision_hull_prefix"])
    col_files: dict[str, str] = {}
    for link_name, solids in sorted(links_to_solids.items()):
        col_stl = target_dir / f"{col_prefix}{link_name}.stl"
        _export_convex_collision_mesh(solids, col_stl)
        col_files[link_name] = col_stl.name

    # Compute overall assembly bounding box & dry mass
    all_mins = np.array([r["bbox_min_mm"] for r in part_records], dtype=float)
    all_maxs = np.array([r["bbox_max_mm"] for r in part_records], dtype=float)
    asm_min = all_mins.min(axis=0)
    asm_max = all_maxs.max(axis=0)
    asm_size = asm_max - asm_min

    # Include 0.08 kg electronics allowance (70x70 mm PCB + fasteners + wiring harness)
    electronics_allowance_kg = 0.08
    structural_and_motors_kg = sum(r["mass_kg"] for r in part_records)
    total_dry_mass_kg = structural_and_motors_kg + electronics_allowance_kg

    pan_j = _joint_by_id(params, "pan")
    tilt_j = _joint_by_id(params, "tilt")

    manifest: dict[str, Any] = {
        "schema_version": "cpf.mass_properties/v0.1",
        "product_id": params["product_id"],
        "product_version": params["product_version"],
        "mcad_ownership_mode": params["mcad_ownership_mode"],
        "source_icd_sha256": params["source_icd_sha256"],
        "mcad_source_sha256": compute_mcad_source_sha256(repo_root / "mcad/pan_tilt"),
        "canonical_units": {
            "length": "mm",
            "mass": "kg",
            "angle": "deg",
            "inertia": "kg*m^2",
        },
        "assembly_step": "pan_tilt_assembly.step",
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
        "joint_frames": {
            pan_j["cad_frame"]: {
                "joint_id": "pan",
                "parent_link": pan_j["parent_link"],
                "child_link": pan_j["child_link"],
                "origin_mm": pan_j["origin_mm"],
                "axis": pan_j["axis"],
            },
            tilt_j["cad_frame"]: {
                "joint_id": "tilt",
                "parent_link": tilt_j["parent_link"],
                "child_link": tilt_j["child_link"],
                "origin_mm": tilt_j["origin_mm"],
                "axis": tilt_j["axis"],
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
