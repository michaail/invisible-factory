"""Scoped Authoring Plane FastMCP server for build123d (stdio transport).

Guardrails (context/foundation/factory-spec.yaml):
  - Tool budget strictly <= 40 tools (6 focused tools mounted)
  - Canonical SI units only: mm, kg, deg
  - Read-only / non-destructive inspection of repo-scoped MCAD assets
"""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
from typing import Any

from mcp.server.mcpserver import MCPServer

from factory.icd.validator import compute_sha256, load_and_validate_icd
from factory.workspace import discover_products, resolve_product

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
MAX_TOOLS_CAP = 40

mcp = MCPServer("physical-factory-build123d")


def _safe_repo_path(rel_path: str) -> Path:
    candidate = (REPO_ROOT / rel_path).resolve()
    if not candidate.is_relative_to(REPO_ROOT):
        raise ValueError(f"Path escapes repository root: {rel_path}")
    return candidate


@mcp.tool()
def ping_build123d(product_id: str | None = None) -> dict[str, Any]:
    """Check build123d availability, canonical SI units, and active product ICD metadata."""
    ctx = resolve_product(REPO_ROOT, product_id)
    icd, _req, issues = load_and_validate_icd(ctx.icd_path, repo_root=ctx.product_root)
    b3d_spec = importlib.util.find_spec("build123d")
    return {
        "server": "physical-factory-build123d",
        "mode": "read_only_inspect",
        "build123d_installed": b3d_spec is not None,
        "available_products": discover_products(REPO_ROOT),
        "canonical_units": icd.canonical_units.model_dump(),
        "product_id": icd.product_metadata.id,
        "mcad_ownership_mode": icd.product_metadata.mcad_ownership_mode,
        "icd_sha256": compute_sha256(ctx.icd_path),
        "icd_issue_count": len(issues),
    }


@mcp.tool()
def list_mcad_modules(product_id: str | None = None) -> dict[str, list[str]]:
    """List parametric build123d scripts, COTS vendor STEP files, and MCAD exports."""
    ctx = resolve_product(REPO_ROOT, product_id)
    mcad_dir = ctx.mcad_dir
    artifacts_dir = ctx.artifacts_dir / "mcad"
    scripts = sorted(
        str(p.relative_to(REPO_ROOT)) for p in mcad_dir.rglob("*.py") if p.is_file()
    )
    vendor_steps = sorted(
        str(p.relative_to(REPO_ROOT))
        for p in (mcad_dir / "vendor").glob("*.st*p")
        if p.is_file()
    )
    exported = sorted(
        str(p.relative_to(REPO_ROOT))
        for p in artifacts_dir.glob("*")
        if p.is_file() and p.name != ".gitkeep"
    )
    return {
        "parametric_scripts": scripts,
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
    """Load a repo-scoped STEP file with build123d and report validity, bbox (mm), and volume."""
    target = _safe_repo_path(step_rel_path)
    if not target.is_file():
        return {"error": f"STEP file not found: {step_rel_path}"}
    try:
        import build123d as b3d
    except ImportError:
        return {
            "error": "build123d not installed in this Python environment",
            "hint": "Run with `uv sync --extra mcad --extra mcp` or inside Verification container",
        }

    shape = b3d.import_step(str(target))
    bb = shape.bounding_box()
    com = shape.center()
    return {
        "file": step_rel_path,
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


if __name__ == "__main__":
    mcp.run(transport="stdio")
