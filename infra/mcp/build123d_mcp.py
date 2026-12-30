"""Backwards-compatible stdio entrypoint delegating to `infra/mcp/geometry_mcp.py` (`P4-D06`).

Preserves existing `mcp.example.json` and `tests/test_mcp_servers.py` bindings while
exposing the unified 11-tool read-only greenfield + brownfield geometry MCP server (<= 40 cap).
"""

from __future__ import annotations

from infra.mcp.geometry_mcp import (
    MAX_TOOLS_CAP,
    REPO_ROOT,
    check_routing_spline_feasibility,
    check_shell_wall_thickness_tool,
    check_step_interference,
    discover_geometric_anchors,
    get_icd_mechanical_params,
    inspect_brownfield_bindings,
    inspect_mass_properties,
    inspect_step_geometry,
    list_mcad_modules,
    mcp,
    ping_build123d,
    verify_cavity_fit,
)

__all__ = [
    "MAX_TOOLS_CAP",
    "REPO_ROOT",
    "check_routing_spline_feasibility",
    "check_shell_wall_thickness_tool",
    "check_step_interference",
    "discover_geometric_anchors",
    "get_icd_mechanical_params",
    "inspect_brownfield_bindings",
    "inspect_mass_properties",
    "inspect_step_geometry",
    "list_mcad_modules",
    "mcp",
    "ping_build123d",
    "verify_cavity_fit",
]

if __name__ == "__main__":
    mcp.run(transport="stdio")
