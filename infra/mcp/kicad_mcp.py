"""Scoped Authoring Plane FastMCP server for KiCad 9.x IPC API (stdio transport).

Guardrails (context/foundation/factory-spec.yaml):
  - Default mode: STRICT READ-ONLY (zero live schematic/PCB write tools mounted)
  - Tool budget strictly <= 40 tools (7 read-only tools mounted)
  - Canonical SI units only: mm (converted from KiCad internal nanometers), V, A, Hz
  - Live desktop mutations require explicit human approval (`governance.agent_autonomy`)
"""

from __future__ import annotations

import importlib.util
from pathlib import Path
from typing import Any

from mcp.server.mcpserver import MCPServer

from factory.icd.validator import load_and_validate_icd
from factory.workspace import resolve_product

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
MAX_TOOLS_CAP = 40
NM_TO_MM = 1e-6

mcp = MCPServer("physical-factory-kicad-readonly")


def _connect_kicad_readonly() -> tuple[Any | None, str | None]:
    """Attempt read-only connection to a live local KiCad 9.x IPC API server."""
    if importlib.util.find_spec("kipy") is None:
        return (
            None,
            "kicad-python (`kipy`) is not installed. Install with `uv sync --extra mcp`.",
        )
    try:
        from kipy import KiCad

        client = KiCad()
        return client, None
    except Exception as exc:  # noqa: BLE001
        return (
            None,
            (
                f"Could not connect to live KiCad IPC API ({exc}). "
                "Ensure KiCad 9.x is open and 'Preferences -> Plugins -> Enable KiCad API' "
                "is enabled."
            ),
        )


@mcp.tool()
def check_kicad_governance_mode() -> dict[str, Any]:
    """Confirm read-only governance mode and scoped tool budget (<= 40 tools)."""
    return {
        "server": "physical-factory-kicad-readonly",
        "mode": "read_only",
        "writes_enabled": False,
        "max_tools_cap": MAX_TOOLS_CAP,
        "requires_human_approval_for": [
            "write_mutations_to_live_fusion_or_kicad_session",
            "commit_pcb_layout_for_high_current_or_rf_nets",
            "waive_drc_erc_or_fea_warning",
            "release_manufacturing_package",
        ],
    }


@mcp.tool()
def ping_kicad_session() -> dict[str, Any]:
    """Verify read-only connectivity to a local desktop KiCad 9.x IPC session."""
    client, err = _connect_kicad_readonly()
    if err is not None or client is None:
        return {
            "connected": False,
            "mode": "read_only",
            "diagnostic": err,
        }
    try:
        version = str(client.get_version())
        return {
            "connected": True,
            "mode": "read_only",
            "kicad_version": version,
        }
    except Exception as exc:  # noqa: BLE001
        return {
            "connected": False,
            "mode": "read_only",
            "diagnostic": f"KiCad IPC ping failed: {exc}",
        }


@mcp.tool()
def list_ecad_assets(product_id: str | None = None) -> dict[str, list[str]]:
    """List KiCad project files, WireViz harness YAMLs, and exported ECAD artifacts."""
    ctx = resolve_product(REPO_ROOT, product_id)
    kicad_dir = ctx.kicad_dir
    harness_dir = ctx.harnesses_dir
    artifacts_dir = ctx.artifacts_dir / "ecad"
    return {
        "kicad_files": sorted(
            str(p.relative_to(REPO_ROOT))
            for p in kicad_dir.glob("*")
            if p.is_file() and p.name != ".gitkeep"
        ),
        "wireviz_harnesses": sorted(
            str(p.relative_to(REPO_ROOT))
            for p in harness_dir.glob("*.y*ml")
            if p.is_file()
        ),
        "exported_artifacts": sorted(
            str(p.relative_to(REPO_ROOT))
            for p in artifacts_dir.rglob("*")
            if p.is_file() and p.name != ".gitkeep"
        ),
    }


@mcp.tool()
def get_icd_electrical_contract(product_id: str | None = None) -> dict[str, Any]:
    """Return spec/icd.yaml electrical rails, buses, drivers, pins, and derating policy."""
    ctx = resolve_product(REPO_ROOT, product_id)
    icd, _req, issues = load_and_validate_icd(
        ctx.icd_path,
        ctx.requirements_path,
        repo_root=ctx.product_root,
    )
    return {
        "product_id": icd.product_metadata.id,
        "mcu": icd.electrical_architecture.pin_assignments.mcu,
        "power_budget_w": icd.electrical_architecture.power_budget_w,
        "derating_policy": icd.electrical_architecture.derating_policy.model_dump(),
        "power_rails": [r.model_dump() for r in icd.electrical_architecture.power_rails],
        "actuator_drivers": [d.model_dump() for d in icd.electrical_architecture.actuator_drivers],
        "pin_count": len(icd.electrical_architecture.pin_assignments.pins),
        "stage1_issue_count": len(issues),
    }


@mcp.tool()
def get_live_board_summary() -> dict[str, Any]:
    """Read-only summary of the active KiCad PCB (canonical mm units)."""
    client, err = _connect_kicad_readonly()
    if err is not None or client is None:
        return {"connected": False, "diagnostic": err}
    try:
        board = client.get_board()
        footprints = list(board.get_footprints())
        nets = list(board.get_nets())
        return {
            "connected": True,
            "units": "mm",
            "board_name": str(getattr(board, "name", "active_board")),
            "footprint_count": len(footprints),
            "net_count": len(nets),
        }
    except Exception as exc:  # noqa: BLE001
        return {"connected": True, "error": f"No open PCB or query failed: {exc}"}


@mcp.tool()
def list_live_footprints(limit: int = 50) -> dict[str, Any]:
    """List up to `limit` footprints from the active KiCad PCB (position normalized to mm)."""
    client, err = _connect_kicad_readonly()
    if err is not None or client is None:
        return {"connected": False, "diagnostic": err}
    try:
        board = client.get_board()
        items: list[dict[str, Any]] = []
        for fp in list(board.get_footprints())[: max(1, min(limit, 200))]:
            pos = getattr(fp, "position", None)
            x_mm = round(float(pos.x) * NM_TO_MM, 3) if pos is not None else None
            y_mm = round(float(pos.y) * NM_TO_MM, 3) if pos is not None else None
            items.append(
                {
                    "reference": str(getattr(fp, "reference_field", "")),
                    "value": str(getattr(fp, "value_field", "")),
                    "position_mm": [x_mm, y_mm],
                }
            )
        return {"connected": True, "units": "mm", "footprints": items}
    except Exception as exc:  # noqa: BLE001
        return {"connected": True, "error": f"Footprint query failed: {exc}"}


@mcp.tool()
def diff_live_nets_against_icd(product_id: str | None = None) -> dict[str, Any]:
    """Compare live KiCad PCB net names against canonical net names declared in spec/icd.yaml."""
    ctx = resolve_product(REPO_ROOT, product_id)
    icd, _req, _issues = load_and_validate_icd(ctx.icd_path, repo_root=ctx.product_root)
    expected_nets = {p.net_name for p in icd.electrical_architecture.pin_assignments.pins}

    client, err = _connect_kicad_readonly()
    if err is not None or client is None:
        return {
            "connected": False,
            "expected_icd_net_count": len(expected_nets),
            "diagnostic": err,
        }
    try:
        board = client.get_board()
        live_nets = {str(getattr(n, "name", "")) for n in board.get_nets()}
        missing = sorted(expected_nets - live_nets)
        matched = sorted(expected_nets & live_nets)
        return {
            "connected": True,
            "matched_count": len(matched),
            "missing_icd_nets": missing,
            "live_net_count": len(live_nets),
        }
    except Exception as exc:  # noqa: BLE001
        return {"connected": True, "error": f"Net query failed: {exc}"}


if __name__ == "__main__":
    mcp.run(transport="stdio")
