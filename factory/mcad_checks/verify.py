"""Stage 2 (`2_mcad_sync_and_geometry_check`) deterministic verification gate.

Enforces context/foundation/factory-spec.yaml & SC-01 / SC-02:
  - Watertight B-Rep solids on every custom part
  - Total dry mass <= spec/icd.yaml mass_budget_kg
  - Assembly bounding box fits within spec/icd.yaml envelope_mm
  - 0 pairwise solid interferences (plus base vs. artifacts/ecad/pcb.step if present)
  - Freshness SHA-256 match against spec/icd.yaml & mcad/pan_tilt/*.py
  - Optional fresh build123d rebuild check to guarantee zero drift in headless CI
"""

from __future__ import annotations

import hashlib
import importlib.util
import json
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from factory.icd.validator import compute_sha256, load_and_validate_icd


@dataclass(frozen=True)
class MCADCheckIssue:
    category: str
    message: str


def _compute_mcad_tree_sha256(mcad_dir: Path) -> str:
    h = hashlib.sha256()
    for py_file in sorted(mcad_dir.rglob("*.py")):
        h.update(py_file.relative_to(mcad_dir).as_posix().encode("utf-8"))
        h.update(py_file.read_bytes())
    return h.hexdigest()


def verify_stage2_mcad(
    repo_root: Path,
    rebuild_check: bool = True,
) -> tuple[dict[str, Any] | None, list[MCADCheckIssue]]:
    """Run Stage 2 blocking MCAD verification gate."""
    issues: list[MCADCheckIssue] = []
    icd_path = repo_root / "spec/icd.yaml"
    icd, _req, stage1_issues = load_and_validate_icd(icd_path, repo_root=repo_root)
    if stage1_issues:
        return None, [MCADCheckIssue("stage1_invalid", i.message) for i in stage1_issues]

    mcad_artifacts = repo_root / "artifacts/mcad"
    mp_path = mcad_artifacts / "mass_properties.json"
    if not mp_path.is_file():
        return None, [
            MCADCheckIssue(
                "missing_mcad_manifest",
                "artifacts/mcad/mass_properties.json missing; run `factory mcad build`.",
            )
        ]

    manifest: dict[str, Any] = json.loads(mp_path.read_text(encoding="utf-8"))

    # 1. Freshness & provenance hash checks (SC-01 / R-06)
    expected_icd_sha = compute_sha256(icd_path)
    if manifest.get("source_icd_sha256") != expected_icd_sha:
        issues.append(
            MCADCheckIssue(
                "stale_icd_hash",
                "mass_properties.json source_icd_sha256 does not match spec/icd.yaml",
            )
        )

    expected_mcad_sha = _compute_mcad_tree_sha256(repo_root / "mcad/pan_tilt")
    if manifest.get("mcad_source_sha256") != expected_mcad_sha:
        issues.append(
            MCADCheckIssue(
                "stale_mcad_source",
                "mass_properties.json mcad_source_sha256 drifted from mcad/pan_tilt/*.py",
            )
        )

    # 2. Required exported files exist
    asm_step = mcad_artifacts / str(manifest.get("assembly_step", "pan_tilt_assembly.step"))
    if not asm_step.is_file() or asm_step.stat().st_size == 0:
        issues.append(MCADCheckIssue("missing_step", f"Missing assembly STEP: {asm_step.name}"))

    for link_name, col_file in dict(manifest.get("collision_hulls", {})).items():
        col_path = mcad_artifacts / str(col_file)
        if not col_path.is_file() or col_path.stat().st_size == 0:
            issues.append(
                MCADCheckIssue(
                    "missing_collision_hull",
                    f"Missing collision hull for link '{link_name}': {col_file}",
                )
            )

    # 3. Joint frames present (`SC-02` / `R-08`)
    joint_frames = dict(manifest.get("joint_frames", {}))
    for joint in icd.kinematic_chain.joints:
        if joint.cad_frame not in joint_frames:
            issues.append(
                MCADCheckIssue(
                    "missing_joint_frame",
                    f"Required joint frame '{joint.cad_frame}' missing in mass_properties.json",
                )
            )

    # 4. Watertightness, mass budget, envelope, and interferences
    for part in list(manifest.get("parts", [])):
        if not part.get("is_valid_watertight", False):
            issues.append(
                MCADCheckIssue("invalid_brep", f"Part '{part.get('name')}' is not watertight")
            )
        if float(part.get("volume_mm3", 0.0)) <= 0.0:
            issues.append(
                MCADCheckIssue("zero_volume", f"Part '{part.get('name')}' has non-positive volume")
            )

    total_mass = float(manifest.get("total_dry_mass_kg", 0.0))
    budget_mass = icd.mechanical_interfaces.mass_budget_kg
    if total_mass > budget_mass + 1e-6:
        issues.append(
            MCADCheckIssue(
                "mass_budget_exceeded",
                f"Total dry mass {total_mass:.3f} kg exceeds ICD budget {budget_mass:.2f} kg",
            )
        )

    env = icd.mechanical_interfaces.envelope_mm
    size = dict(manifest.get("assembly_bbox_mm", {}).get("size", {}))
    for axis, limit in (("x", env.x), ("y", env.y), ("z", env.z)):
        actual = float(size.get(axis, 0.0))
        if actual > limit + 1e-3:
            issues.append(
                MCADCheckIssue(
                    "envelope_exceeded",
                    f"Assembly {axis.upper()} size {actual:.2f} mm exceeds envelope {limit:.2f} mm",
                )
            )

    for ov in list(manifest.get("interferences", [])):
        issues.append(
            MCADCheckIssue(
                "solid_interference",
                f"Overlap between {ov['part_a']} and {ov['part_b']}: "
                f"{ov['overlap_volume_mm3']} mm^3",
            )
        )

    # 5. Deterministic fresh rebuild drift check inside build123d-capable environments (R-02)
    if rebuild_check and importlib.util.find_spec("build123d") is not None:
        from mcad.pan_tilt.assembly import build_and_export

        with tempfile.TemporaryDirectory() as tmpdir:
            fresh = build_and_export(repo_root=repo_root, out_dir=Path(tmpdir))
            if abs(fresh["total_dry_mass_kg"] - total_mass) > 1e-4:
                issues.append(
                    MCADCheckIssue(
                        "mcad_rebuild_drift",
                        f"Fresh rebuild mass {fresh['total_dry_mass_kg']:.4f} kg != "
                        f"committed {total_mass:.4f} kg",
                    )
                )
            if fresh["interferences"]:
                issues.append(
                    MCADCheckIssue(
                        "mcad_rebuild_interference",
                        f"Fresh rebuild detected {len(fresh['interferences'])} interference(s)",
                    )
                )

            # Optional MCAD-ECAD enclosure clearance check if artifacts/ecad/pcb.step exists
            pcb_step = repo_root / "artifacts/ecad/pcb.step"
            if pcb_step.is_file():
                import build123d as b3d  # type: ignore[import-not-found]

                base_solid = b3d.import_step(str(Path(tmpdir) / "base_housing.step"))
                # Seat 70x70 mm PCB atop the 12.0 mm internal M3 standoffs inside base_housing
                pcb_solid = b3d.import_step(str(pcb_step)).moved(b3d.Location((0.0, 0.0, 12.2)))
                overlap = base_solid & pcb_solid
                ov_vol = float(overlap.volume) if overlap is not None else 0.0
                if ov_vol > 1e-3:
                    issues.append(
                        MCADCheckIssue(
                            "mcad_ecad_interference",
                            f"base_housing interferes with artifacts/ecad/pcb.step "
                            f"({ov_vol:.4f} mm^3)",
                        )
                    )

    return manifest, issues
