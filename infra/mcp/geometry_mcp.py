"""Scoped Authoring Plane FastMCP server for Greenfield & Brownfield Geometry (`P4-D06`).

Guardrails (`context/foundation/factory-spec.yaml`):
  - Tool budget strictly <= 40 tools (11 focused read-only tools mounted)
  - Canonical SI units only: mm, kg, deg
  - Read-only / non-destructive inspection of repo-scoped MCAD & brownfield CAD assets
"""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
from typing import Any

from mcp.server.mcpserver import MCPServer

from factory.core.provenance import compute_file_sha256
from factory.icd.validator import compute_sha256, load_and_validate_icd
from factory.mcad_checks.brownfield_dfm import (
    check_cavity_keep_in_box,
    check_mesh_wall_thickness,
    load_geometry_bindings,
    measure_routing_spline,
)
from factory.workspace import discover_products, resolve_product

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
MAX_TOOLS_CAP = 40

mcp = MCPServer("physical-factory-geometry")


def _safe_repo_path(rel_path: str) -> Path:
    candidate = (REPO_ROOT / rel_path).resolve()
    if not candidate.is_relative_to(REPO_ROOT):
        raise ValueError(f"Path escapes repository root: {rel_path}")
    return candidate


@mcp.tool()
def ping_build123d(product_id: str | None = None) -> dict[str, Any]:
    """Check CAD/geometry kernel availability, canonical SI units, and active product ICD."""
    ctx = resolve_product(REPO_ROOT, product_id)
    icd, _req, issues = load_and_validate_icd(ctx.icd_path, repo_root=ctx.product_root)
    b3d_spec = importlib.util.find_spec("build123d")
    trimesh_spec = importlib.util.find_spec("trimesh")
    return {
        "server": "physical-factory-geometry",
        "mode": "read_only_inspect",
        "build123d_installed": b3d_spec is not None,
        "trimesh_installed": trimesh_spec is not None,
        "available_products": discover_products(REPO_ROOT),
        "canonical_units": icd.canonical_units.model_dump(),
        "product_id": icd.product_metadata.id,
        "domain_profile": icd.product_metadata.domain_profile,
        "mcad_ownership_mode": icd.product_metadata.mcad_ownership_mode,
        "icd_sha256": compute_sha256(ctx.icd_path),
        "icd_issue_count": len(issues),
    }


@mcp.tool()
def list_mcad_modules(product_id: str | None = None) -> dict[str, list[str]]:
    """List parametric scripts, imported brownfield shells, derived mounts, and artifacts."""
    ctx = resolve_product(REPO_ROOT, product_id)
    mcad_dir = ctx.mcad_dir
    artifacts_dir = ctx.artifacts_dir / "mcad"
    scripts = sorted(
        str(p.relative_to(REPO_ROOT)) for p in mcad_dir.rglob("*.py") if p.is_file()
    )
    imported_cad = sorted(
        str(p.relative_to(REPO_ROOT))
        for p in ctx.imported_mcad_dir.glob("*")
        if p.is_file() and p.name != ".gitkeep"
    ) if ctx.imported_mcad_dir.is_dir() else []
    vendor_steps = sorted(
        str(p.relative_to(REPO_ROOT))
        for p in (mcad_dir / "vendor").glob("*.st*p")
        if p.is_file()
    ) if (mcad_dir / "vendor").is_dir() else []
    exported = sorted(
        str(p.relative_to(REPO_ROOT))
        for p in artifacts_dir.glob("*")
        if p.is_file() and p.name != ".gitkeep"
    ) if artifacts_dir.is_dir() else []
    return {
        "parametric_scripts": scripts,
        "imported_brownfield_cad": imported_cad,
        "vendor_cots_step": vendor_steps,
        "exported_artifacts": exported,
    }


@mcp.tool()
def get_icd_mechanical_params(product_id: str | None = None) -> dict[str, Any]:
    """Return canonical SI CAD parameters (mm, kg, deg) from artifacts/params/icd_params.json."""
    ctx = resolve_product(REPO_ROOT, product_id)
    params_path = ctx.artifacts_dir / "params/icd_params.json"
    if not params_path.is_file():
        return {
            "status": "missing",
            "hint": f"Run `uv run factory compile -p {ctx.product_id}`",
        }
    data: dict[str, Any] = json.loads(params_path.read_text(encoding="utf-8"))
    return data


@mcp.tool()
def inspect_mass_properties(product_id: str | None = None) -> dict[str, Any]:
    """Read artifacts/mcad/mass_properties.json and check freshness against spec/icd.yaml."""
    ctx = resolve_product(REPO_ROOT, product_id)
    mp_path = ctx.artifacts_dir / "mcad/mass_properties.json"
    current_sha = compute_sha256(ctx.icd_path)
    if not mp_path.is_file():
        return {
            "status": "not_generated_yet",
            "expected_icd_sha256": current_sha,
        }
    payload: dict[str, Any] = json.loads(mp_path.read_text(encoding="utf-8"))
    payload["is_fresh"] = payload.get("source_icd_sha256") == current_sha
    return payload


@mcp.tool()
def inspect_step_geometry(step_rel_path: str) -> dict[str, Any]:
    """Load a repo-scoped STEP/STL file and report validity, bbox (mm), area, and volume."""
    target = _safe_repo_path(step_rel_path)
    if not target.is_file():
        return {"error": f"CAD file not found: {step_rel_path}"}

    if target.suffix.lower() == ".stl" and importlib.util.find_spec("trimesh") is not None:
        import trimesh

        mesh: Any = trimesh.load_mesh(str(target))
        bb_min, bb_max = mesh.bounds
        sz = bb_max - bb_min
        com = mesh.center_mass
        return {
            "file": step_rel_path,
            "sha256": compute_file_sha256(target),
            "units": "mm",
            "is_valid_watertight": bool(mesh.is_watertight),
            "volume_mm3": round(float(abs(mesh.volume)), 4),
            "surface_area_mm2": round(float(mesh.area), 4),
            "bbox_size_mm": {
                "x": round(float(sz[0]), 4),
                "y": round(float(sz[1]), 4),
                "z": round(float(sz[2]), 4),
            },
            "center_of_mass_mm": [round(float(v), 4) for v in com],
        }

    try:
        import build123d as b3d
    except ImportError:
        return {
            "error": "build123d not installed in this Python environment",
            "hint": "Run with `uv sync --extra mcad --extra mcp` or inspect companion .stl",
        }

    shape = b3d.import_step(str(target))
    bb = shape.bounding_box()
    com = shape.center()
    return {
        "file": step_rel_path,
        "sha256": compute_file_sha256(target),
        "units": "mm",
        "is_valid_watertight": bool(shape.is_valid),
        "volume_mm3": round(float(shape.volume), 4),
        "surface_area_mm2": round(float(shape.area), 4),
        "bbox_size_mm": {
            "x": round(float(bb.size.X), 4),
            "y": round(float(bb.size.Y), 4),
            "z": round(float(bb.size.Z), 4),
        },
        "center_of_mass_mm": [
            round(float(com.X), 4),
            round(float(com.Y), 4),
            round(float(com.Z), 4),
        ],
    }


@mcp.tool()
def check_step_interference(step_a_rel_path: str, step_b_rel_path: str) -> dict[str, Any]:
    """Compute boolean solid intersection volume (mm^3) between two repo-scoped STEP files."""
    path_a = _safe_repo_path(step_a_rel_path)
    path_b = _safe_repo_path(step_b_rel_path)
    if not path_a.is_file() or not path_b.is_file():
        return {"error": "Both STEP files must exist inside the repository"}
    try:
        import build123d as b3d
    except ImportError:
        return {"error": "build123d not installed in this Python environment"}

    solid_a = b3d.import_step(str(path_a))
    solid_b = b3d.import_step(str(path_b))
    overlap = solid_a & solid_b
    overlap_vol = float(overlap.volume) if overlap is not None else 0.0
    return {
        "step_a": step_a_rel_path,
        "step_b": step_b_rel_path,
        "interference_detected": overlap_vol > 1e-6,
        "overlap_volume_mm3": round(overlap_vol, 6),
    }


@mcp.tool()
def inspect_brownfield_bindings(product_id: str | None = None) -> dict[str, Any]:
    """Inspect `spec/geometry_bindings.yaml` and verify SHA-256 locks on `mcad/imported/` files."""
    ctx = resolve_product(REPO_ROOT, product_id)
    bpath = ctx.geometry_bindings_path
    if not bpath.is_file():
        return {"product_id": ctx.product_id, "has_bindings": False}
    bindings = load_geometry_bindings(bpath)
    sources_status: list[dict[str, Any]] = []
    for src in bindings.upstream_sources:
        full = ctx.product_root / src.path
        exists = full.is_file()
        actual = compute_file_sha256(full) if exists else None
        sources_status.append(
            {
                "id": src.id,
                "path": src.path,
                "exists": exists,
                "sha_matches": actual == src.sha256,
                "integration_mode": src.integration_mode,
            }
        )
    return {
        "product_id": ctx.product_id,
        "has_bindings": True,
        "upstream_sources": sources_status,
        "anchor_ids": [a.id for a in bindings.anchors],
    }


@mcp.tool()
def discover_geometric_anchors(cad_rel_path: str) -> dict[str, Any]:
    """Discover candidate planar mounting faces and bounding cavity extents on a mesh/STEP."""
    target = _safe_repo_path(cad_rel_path)
    if not target.is_file():
        return {"error": f"CAD file not found: {cad_rel_path}"}
    if importlib.util.find_spec("trimesh") is None:
        return {"error": "trimesh not installed"}

    import numpy as np
    import trimesh

    mesh: Any = trimesh.load_mesh(str(target))
    bb_min, bb_max = mesh.bounds
    normals = np.asarray(mesh.face_normals, dtype=float)
    centers = np.asarray(mesh.triangles_center, dtype=float)
    up_mask = normals[:, 2] > 0.98
    up_z_levels = (
        sorted({round(float(z), 2) for z in centers[up_mask, 2]}) if np.any(up_mask) else []
    )
    return {
        "file": cad_rel_path,
        "units": "mm",
        "bbox_min_mm": [round(float(v), 3) for v in bb_min],
        "bbox_max_mm": [round(float(v), 3) for v in bb_max],
        "horizontal_upward_planes_z_mm": up_z_levels[:12],
    }


@mcp.tool()
def check_shell_wall_thickness_tool(
    mesh_rel_path: str, min_wall_mm: float = 1.6
) -> dict[str, Any]:
    """Run read-only ray-cast shell wall-thickness verification on a repo-scoped STL mesh."""
    target = _safe_repo_path(mesh_rel_path)
    if not target.is_file():
        return {"error": f"Mesh file not found: {mesh_rel_path}"}
    import trimesh

    mesh: Any = trimesh.load_mesh(str(target))
    return check_mesh_wall_thickness(mesh, min_wall_mm=min_wall_mm)


@mcp.tool()
def check_routing_spline_feasibility(
    waypoints_mm: list[list[float]], min_bend_radius_mm: float = 15.0
) -> dict[str, Any]:
    """Compute 3D arc length (mm) and verify minimum bend radius along LED/harness waypoints."""
    pts = [(float(p[0]), float(p[1]), float(p[2])) for p in waypoints_mm]
    return measure_routing_spline(pts, min_bend_radius_mm=min_bend_radius_mm)


@mcp.tool()
def verify_cavity_fit(
    mesh_rel_path: str,
    origin_mm: list[float],
    keep_in_size_mm: list[float],
) -> dict[str, Any]:
    """Verify a requested PCB/battery keep-in prism clears a brownfield shell solid."""
    target = _safe_repo_path(mesh_rel_path)
    if not target.is_file():
        return {"error": f"Mesh file not found: {mesh_rel_path}"}
    import trimesh

    mesh: Any = trimesh.load_mesh(str(target))
    return check_cavity_keep_in_box(
        mesh,
        (float(origin_mm[0]), float(origin_mm[1]), float(origin_mm[2])),
        (float(keep_in_size_mm[0]), float(keep_in_size_mm[1]), float(keep_in_size_mm[2])),
    )


if __name__ == "__main__":
    mcp.run(transport="stdio")
