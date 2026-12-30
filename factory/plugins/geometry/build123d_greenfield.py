"""Greenfield `build123d` GeometryProvider wrapping `<product>/mcad/**/assembly.py`."""

from __future__ import annotations

from pathlib import Path
from typing import Any

from factory.core.diagnostics import GateIssue
from factory.mcad_checks.verify import (
    build_product_mcad,
    compute_mcad_tree_sha256,
    find_mcad_assembly_script,
)
from factory.plugins.contracts import GeometryMode


class Build123dGreenfieldProvider:
    plugin_id = "build123d_greenfield"
    supported_modes: tuple[GeometryMode, ...] = ("greenfield_code",)

    def compute_source_fingerprint(self, product_root: Path) -> dict[str, str]:
        script_dir = find_mcad_assembly_script(product_root).parent
        return {"mcad_source_sha256": compute_mcad_tree_sha256(script_dir)}

    def build_or_ingest(
        self, product_root: Path, out_dir: Path | None = None
    ) -> tuple[dict[str, Any], list[GateIssue]]:
        manifest = build_product_mcad(product_root, out_dir=out_dir)
        issues: list[GateIssue] = []
        for ov in list(manifest.get("interferences", [])):
            issues.append(
                GateIssue(
                    stage=2,
                    plugin_id=self.plugin_id,
                    category="solid_interference",
                    message=(
                        f"Overlap between {ov['part_a']} and {ov['part_b']}: "
                        f"{ov['overlap_volume_mm3']} mm^3"
                    ),
                )
            )
        return manifest, issues
