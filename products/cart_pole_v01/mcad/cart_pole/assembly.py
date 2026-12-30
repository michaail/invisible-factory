"""Parametric Inverted Pendulum on Motorized Linear Slider (`cart_pole_v01`).

Driven strictly by `artifacts/params/icd_params.json` (canonical SI units: mm, kg, deg).
Models hollow aluminum linear rail base with bench-anchor feet, PCB bay + standoffs,
RF keep-out window, end-pulley towers, BLDC drive motor, CNC 6061-T6 sliding cart
carriage (CalculiX FEA target), and cantilevered inverted pendulum rod.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import build123d as b3d

from factory.mcad_checks.brep_bundle import (
    PartSpec,
    compute_mcad_source_sha256,
    export_geometry_bundle,
    joint_by_id,
    mount_by_id,
)

DENSITY_AL_6061_T6 = 2700.0
DENSITY_PETG_GF = 1270.0
DENSITY_MOTOR_EQ = 4200.0


def _joint_by_id(params: dict[str, Any], joint_id: str) -> dict[str, Any]:
    return joint_by_id(params, joint_id)


def _mount_by_id(params: dict[str, Any], mount_id: str) -> dict[str, Any]:
    return mount_by_id(params, mount_id)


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


def build_and_export(
    repo_root: Path,
    out_dir: Path | None = None,
) -> dict[str, Any]:
    """Build cart_pole_v01 STEP/STL/GLB/COL_*/mass_properties.json and return manifest."""
    import json

    params_path = repo_root / "artifacts/params/icd_params.json"
    params: dict[str, Any] = json.loads(params_path.read_text(encoding="utf-8"))
    parts = build_cart_pole_parts(params)
    cart_j = _joint_by_id(params, "cart")

    return export_geometry_bundle(
        product_root=repo_root,
        params=params,
        parts=parts,
        mcad_source_dir=repo_root / "mcad/cart_pole",
        assembly_stem="cart_pole_assembly",
        electronics_allowance_kg=0.12,
        fea_targets=[
            {"part": "cart_carriage", "load_n": float(cart_j["joint_peak_force_n"])},
        ],
        out_dir=out_dir,
    )


if __name__ == "__main__":
    _ = compute_mcad_source_sha256
    root = Path(__file__).resolve().parent.parent.parent
    result = build_and_export(root)
    print(
        f"Built {result['product_id']} ({len(result['parts'])} parts): "
        f"dry_mass={result['total_dry_mass_kg']:.3f} kg / {result['mass_budget_kg']:.2f} kg, "
        f"bbox={result['assembly_bbox_mm']['size']} mm, "
        f"interferences={len(result['interferences'])}"
    )
