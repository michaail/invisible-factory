"""HITL-gated manufacturing release packager (`factory ecad release`).

Strictly enforces `governance.agent_autonomy.requires_explicit_human_approval`:
`release_manufacturing_package` cannot run unless explicit human approval & approver
identity are supplied.
"""

from __future__ import annotations

import json
import shutil
import subprocess
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

from factory.ecad_checks.verify import verify_stage4_ecad
from factory.icd.validator import compute_sha256


class ApprovalRequiredError(PermissionError):
    """Raised when a HITL-gated manufacturing release is invoked without explicit approval."""


def export_manufacturing_release(
    repo_root: Path,
    *,
    human_approved: bool,
    approver: str,
    out_dir: Path | None = None,
) -> dict[str, Any]:
    """Export Gerbers, drill files, BOM, STEP, and harness BOM behind HITL approval."""
    if not human_approved or not approver.strip():
        raise ApprovalRequiredError(
            "Manufacturing release (`STEP`, Gerbers, BOM, Pick-and-Place) requires explicit "
            "human approval (`--human-approved --approver <name>` per factory-spec.yaml)."
        )

    summary, issues = verify_stage4_ecad(repo_root=repo_root, run_kicad_cli=True)
    if issues:
        raise RuntimeError(
            f"Cannot release manufacturing package — Stage 4 has {len(issues)} errors"
        )

    release_dir = out_dir if out_dir is not None else (repo_root / "artifacts/ecad/release")
    gerber_dir = release_dir / "gerbers"
    gerber_dir.mkdir(parents=True, exist_ok=True)

    exported_files: list[str] = []
    kicad_cli = shutil.which("kicad-cli")
    pcb_path = repo_root / "ecad/kicad/pan_tilt_controller.kicad_pcb"

    if kicad_cli is not None and pcb_path.is_file():
        subprocess.run(
            [kicad_cli, "pcb", "export", "gerbers", "-o", str(gerber_dir), str(pcb_path)],
            check=True,
            capture_output=True,
            text=True,
        )
        subprocess.run(
            [kicad_cli, "pcb", "export", "drill", "-o", str(gerber_dir), str(pcb_path)],
            check=True,
            capture_output=True,
            text=True,
        )
        exported_files.extend(
            sorted(str(p.relative_to(release_dir)) for p in gerber_dir.glob("*") if p.is_file())
        )

    for rel in (
        "artifacts/ecad/bom.csv",
        "artifacts/ecad/netlist.xml",
        "artifacts/ecad/pcb.step",
        "artifacts/ecad/harnesses/pan_tilt_harness.bom.tsv",
        "artifacts/mcad/pan_tilt_assembly.step",
    ):
        src = repo_root / rel
        if src.is_file():
            dst = release_dir / src.name
            shutil.copy2(src, dst)
            exported_files.append(dst.name)

    manifest: dict[str, Any] = {
        "schema_version": "cpf.manufacturing_release/v0.2",
        "product_id": summary["product_id"],
        "source_icd_sha256": compute_sha256(repo_root / "spec/icd.yaml"),
        "approved_by": approver.strip(),
        "approved_at_utc": datetime.now(UTC).isoformat(),
        "kicad_cli_used": kicad_cli is not None,
        "files": exported_files,
    }
    (release_dir / "release_manifest.json").write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    return manifest
