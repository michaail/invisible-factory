"""Unit and governance tests for scoped Authoring Plane FastMCP servers (R-04, R-07)."""

from __future__ import annotations

import asyncio
import importlib.util
from pathlib import Path
from typing import Any

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent


def _load_module(rel_path: str, name: str) -> Any:
    spec = importlib.util.spec_from_file_location(name, REPO_ROOT / rel_path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_build123d_mcp_tool_cap_and_readonly_ping() -> None:
    if importlib.util.find_spec("mcp") is None:
        pytest.skip("mcp extra not installed")
    mod = _load_module("infra/mcp/build123d_mcp.py", "build123d_mcp")
    tools = asyncio.run(mod.mcp.list_tools())
    assert 1 <= len(tools) <= 40

    ping = mod.ping_build123d()
    assert ping["product_id"] == "pan_tilt_v01"
    assert ping["canonical_units"]["length"] == "mm"
    assert ping["icd_issue_count"] == 0

    params = mod.get_icd_mechanical_params()
    assert params["product_id"] == "pan_tilt_v01"
    assert params["envelope_mm"]["z"] == 200.0


def test_kicad_mcp_tool_cap_and_strict_readonly_governance() -> None:
    if importlib.util.find_spec("mcp") is None:
        pytest.skip("mcp extra not installed")
    mod = _load_module("infra/mcp/kicad_mcp.py", "kicad_mcp")
    tools = asyncio.run(mod.mcp.list_tools())
    assert 1 <= len(tools) <= 40

    # Ensure zero write/mutation tools are exposed by default
    tool_names = [t.name for t in tools]
    forbidden_verbs = ("write", "mutate", "delete", "move", "route", "place", "modify")
    for name in tool_names:
        assert not any(v in name for v in forbidden_verbs), f"Unexpected write tool: {name}"

    gov = mod.check_kicad_governance_mode()
    assert gov["mode"] == "read_only"
    assert gov["writes_enabled"] is False

    contract = mod.get_icd_electrical_contract()
    assert contract["product_id"] == "pan_tilt_v01"
    assert contract["mcu"] == "ESP32-S3-WROOM-1"
    assert contract["stage1_issue_count"] == 0

    # Ping should return structured response even when KiCad desktop is closed
    ping = mod.ping_kicad_session()
    assert ping["mode"] == "read_only"
    assert isinstance(ping["connected"], bool)
