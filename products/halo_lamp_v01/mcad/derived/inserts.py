"""Non-destructive derived internal PCB carrier insert for `halo_lamp_v01` (`P4-D02`).

Reads resolved `MNT_controller_pcb` frame from `spec/geometry_bindings.yaml` and emits
a drop-in internal carrier tray without touching `mcad/imported/halo_lamp_shade.stl`.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any


def build_derived_meshes(
    *,
    product_root: Path,
    bindings: Any,
    semantic_frames: dict[str, dict[str, Any]],
) -> list[dict[str, Any]]:
    import trimesh

    _ = (product_root, bindings)
    pcb_frame = semantic_frames.get("MNT_controller_pcb", {})
    origin = pcb_frame.get("origin_mm", [0.0, 0.0, 6.0])
    tray: Any = trimesh.creation.box(extents=[64.0, 48.0, 3.0])
    tray.apply_translation([float(origin[0]), float(origin[1]), float(origin[2]) - 1.5])
    return [
        {
            "name": "internal_pcb_carrier",
            "link_name": "base",
            "material": "PETG_GF",
            "density_kg_m3": 1270.0,
            "max_service_temp_c": 75.0,
            "mesh": tray,
        }
    ]
