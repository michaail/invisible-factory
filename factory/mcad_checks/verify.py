"""Generic Stage 2 (`2_mcad_sync_and_geometry_check`) verification gate for any product.

Supports both:
  - Greenfield code-CAD (`build123d_master` via `mcad/**/assembly.py`)
  - Brownfield designer-first CAD (`brownfield_assisted` via `mcad/imported/*.step` +
    `spec/geometry_bindings.yaml` + optional `mcad/derived/*.py`)
And eliminates the `pan_tilt_v01`-specific `base_housing.step` hardcoding (`P4-R01`).
"""

from __future__ import annotations

import importlib.util
import json
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from factory.core.provenance import compute_file_sha256, compute_tree_sha256
from factory.icd.validator import compute_sha256, load_and_validate_icd


@dataclass(frozen=True)
class MCADCheckIssue:
    category: str
    message: str


def find_mcad_assembly_script(product_root: Path) -> Path:
    """Locate the product's parametric `build123d` assembly module under `<product_root>/mcad/`."""
    mcad_dir = product_root / "mcad"
    candidates = sorted(mcad_dir.rglob("assembly.py"))
    if not candidates:
        raise FileNotFoundError(f"No assembly.py found under {mcad_dir}")
    return candidates[0]


def load_mcad_module(product_root: Path) -> Any:
    script = find_mcad_assembly_script(product_root)
    mod_name = f"mcad_{product_root.name}_assembly"
    spec = importlib.util.spec_from_file_location(mod_name, script)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Could not load MCAD module: {script}")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[mod_name] = mod
    spec.loader.exec_module(mod)
    return mod


def compute_mcad_tree_sha256(mcad_dir: Path) -> str:
    return compute_tree_sha256(mcad_dir, pattern="*.py")


def build_product_mcad(product_root: Path, out_dir: Path | None = None) -> dict[str, Any]:
    """Execute the product's `build_and_export(product_root, out_dir)` entrypoint."""
    mod = load_mcad_module(product_root)
    result: dict[str, Any] = mod.build_and_export(product_root, out_dir=out_dir)
    return result


def check_enclosure_pcb_clearance(
    product_root: Path,
    manifest: dict[str, Any],
    icd: Any,
    *,
    step_dir: Path | None = None,
) -> list[MCADCheckIssue]:
    """Check 6-DOF PCB-to-enclosure clearance generically (`P4-R01`, no `base_housing` hardcode)."""
    issues: list[MCADCheckIssue] = []
    pcb_step = product_root / "artifacts/ecad/pcb.step"
    sem_frames = dict(manifest.get("semantic_frames", {}))
    pcb_frame = dict(sem_frames.get("MNT_controller_pcb", {}))

    # 1. Host-capable envelope keep-in check when MNT_controller_pcb specifies keep_in_envelope_mm
    keep_in = pcb_frame.get("keep_in_envelope_mm")
    if keep_in is not None and len(keep_in) == 3:
        pcb_dim = icd.mechanical_interfaces.link_parameters.pcb_outline_mm
        for axis_name, actual, limit in (
            ("X", float(pcb_dim.x), float(keep_in[0])),
            ("Y", float(pcb_dim.y), float(keep_in[1])),
            ("Z", float(pcb_dim.z), float(keep_in[2])),
        ):
            if actual > limit + 1e-3:
                issues.append(
                    MCADCheckIssue(
                        "mcad_ecad_cavity_overflow",
                        f"Controller PCB {axis_name}={actual:.2f} mm exceeds "
                        f"MNT_controller_pcb keep-in envelope {limit:.2f} mm",
                    )
                )

    # 2. Exact 3D B-Rep boolean clearance when build123d and STEP files are available
    if not pcb_step.is_file() or importlib.util.find_spec("build123d") is None:
        return issues

    enclosure_name = str(
        pcb_frame.get("enclosure_part")
        or manifest.get("enclosure_part")
        or ("base_housing" if (product_root / "artifacts/mcad/base_housing.step").is_file() else "")
    )
    if not enclosure_name:
        return issues

    search_dir = step_dir if step_dir is not None else (product_root / "artifacts/mcad")
    enc_step = search_dir / f"{enclosure_name}.step"
    if not enc_step.is_file():
        issues.append(
            MCADCheckIssue(
                "missing_enclosure_step",
                f"Declared enclosure part '{enclosure_name}.step' missing for PCB clearance check",
            )
        )
        return issues

    import build123d as b3d

    origin = pcb_frame.get("origin_mm", [0.0, 0.0, float(manifest.get("pcb_mount_z_mm", 12.2))])
    euler = pcb_frame.get("euler_deg", [0.0, 0.0, 0.0])
    loc = b3d.Location(
        (float(origin[0]), float(origin[1]), float(origin[2])),
        (float(euler[0]), float(euler[1]), float(euler[2])),
    )
    enc_solid = b3d.import_step(str(enc_step))
    pcb_solid = b3d.import_step(str(pcb_step)).moved(loc)
    overlap = enc_solid & pcb_solid
    ov_vol = float(overlap.volume) if overlap is not None else 0.0
    if ov_vol > 1e-3:
        issues.append(
            MCADCheckIssue(
                "mcad_ecad_interference",
                f"{enclosure_name} interferes with artifacts/ecad/pcb.step ({ov_vol:.4f} mm^3)",
            )
        )
    return issues


def verify_stage2_mcad(
    repo_root: Path,
    rebuild_check: bool = True,
) -> tuple[dict[str, Any] | None, list[MCADCheckIssue]]:
    """Run Stage 2 blocking MCAD verification gate on a greenfield or brownfield product."""
    product_root = repo_root
    issues: list[MCADCheckIssue] = []
    icd_path = product_root / "spec/icd.yaml"
    icd, _req, stage1_issues = load_and_validate_icd(icd_path, repo_root=product_root)
    if stage1_issues:
        return None, [MCADCheckIssue("stage1_invalid", i.message) for i in stage1_issues]

    mcad_artifacts = product_root / "artifacts/mcad"
    mp_path = mcad_artifacts / "mass_properties.json"
    if not mp_path.is_file():
        return None, [
            MCADCheckIssue(
                "missing_mcad_manifest",
                f"{mp_path.relative_to(product_root)} missing; run `factory mcad build`.",
            )
        ]

    manifest: dict[str, Any] = json.loads(mp_path.read_text(encoding="utf-8"))
    is_brownfield = (
        icd.product_metadata.mcad_ownership_mode == "brownfield_assisted"
        or manifest.get("geometry_mode") == "brownfield_assisted"
    )

    # 1. Freshness & provenance hash checks (SC-01 / R-06 / P4-D02)
    expected_icd_sha = compute_sha256(icd_path)
    if manifest.get("source_icd_sha256") != expected_icd_sha:
        issues.append(
            MCADCheckIssue(
                "stale_icd_hash",
                "mass_properties.json source_icd_sha256 does not match spec/icd.yaml",
            )
        )

    if is_brownfield:
        # Verify every locked upstream designer STEP/CAD file matches its pinned SHA-256
        upstream_inputs = list(manifest.get("upstream_inputs", []))
        if not upstream_inputs:
            issues.append(
                MCADCheckIssue(
                    "missing_upstream_inputs",
                    "Brownfield manifest must declare locked upstream_inputs with sha256",
                )
            )
        for src in upstream_inputs:
            rel_p = str(src.get("path", ""))
            expected_src_sha = str(src.get("sha256", ""))
            full_p = product_root / rel_p
            if not full_p.is_file():
                issues.append(
                    MCADCheckIssue(
                        "missing_upstream_cad",
                        f"Locked designer CAD input missing: {rel_p}",
                    )
                )
            elif compute_file_sha256(full_p) != expected_src_sha:
                issues.append(
                    MCADCheckIssue(
                        "upstream_cad_drift",
                        f"Locked designer CAD input '{rel_p}' SHA-256 drifted from manifest",
                    )
                )

        # Verify geometry_bindings.yaml hash if stamped
        bindings_path = product_root / "spec/geometry_bindings.yaml"
        if (
            bindings_path.is_file()
            and manifest.get("bindings_sha256")
            and compute_file_sha256(bindings_path) != manifest.get("bindings_sha256")
        ):
            issues.append(
                MCADCheckIssue(
                    "stale_geometry_bindings",
                    "mass_properties.json bindings_sha256 drifted from geometry_bindings.yaml",
                )
            )
    else:
        mcad_script_dir = find_mcad_assembly_script(product_root).parent
        expected_mcad_sha = compute_mcad_tree_sha256(mcad_script_dir)
        if manifest.get("mcad_source_sha256") != expected_mcad_sha:
            issues.append(
                MCADCheckIssue(
                    "stale_mcad_source",
                    "mass_properties.json mcad_source_sha256 drifted from mcad/**/*.py",
                )
            )

    # 2. Required exported files exist
    asm_step = mcad_artifacts / str(manifest.get("assembly_step", "assembly.step"))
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

    # 3. Joint frames present (`SC-02` / `R-08`) for every declared kinematic joint
    joint_frames = dict(manifest.get("joint_frames", {}))
    for joint in icd.kinematic_chain.joints:
        if joint.cad_frame not in joint_frames:
            issues.append(
                MCADCheckIssue(
                    "missing_joint_frame",
                    f"Required joint frame '{joint.cad_frame}' missing in mass_properties.json",
                )
            )

    # 4. Watertightness, mass budget, envelope, interferences & brownfield DFM checks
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

    # Brownfield DFM summary gate (Stage 2B)
    bf_dfm = manifest.get("brownfield_dfm")
    if isinstance(bf_dfm, dict):
        for check_name, check_rec in bf_dfm.items():
            if isinstance(check_rec, dict) and not check_rec.get("passed", True):
                fallback_msg = f"Brownfield DFM check '{check_name}' failed"
                issues.append(
                    MCADCheckIssue(
                        f"brownfield_{check_name}",
                        str(check_rec.get("message", fallback_msg)),
                    )
                )

    # 5. Generic 6-DOF PCB-to-enclosure clearance (`P4-R01`)
    issues.extend(check_enclosure_pcb_clearance(product_root, manifest, icd))

    # 6. Deterministic fresh rebuild drift check inside build123d-capable environments (R-02)
    if not is_brownfield and rebuild_check and importlib.util.find_spec("build123d") is not None:
        with tempfile.TemporaryDirectory() as tmpdir:
            fresh = build_product_mcad(product_root, out_dir=Path(tmpdir))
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
            issues.extend(
                check_enclosure_pcb_clearance(product_root, fresh, icd, step_dir=Path(tmpdir))
            )

    return manifest, issues
