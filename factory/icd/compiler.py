"""Stage 1 deterministic compiler: spec/icd.yaml -> headers, CAD params, JSON schema, Protobuf."""

from __future__ import annotations

import json
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from jinja2 import Environment, FileSystemLoader, StrictUndefined

from factory.icd.models import ICDDocument
from factory.icd.validator import (
    ConflictIssue,
    compute_sha256,
    export_icd_json_schema,
    load_and_validate_icd,
)
from factory.plugins.profiles import resolve_domain_profile
from factory.plugins.registry import get_default_registry

TEMPLATES_DIR = Path(__file__).parent / "templates"


@dataclass(frozen=True)
class Stage1CompileResult:
    icd: ICDDocument
    icd_sha256: str
    written_files: list[Path]
    drifted_files: list[Path]
    proto_compiled: bool
    proto_note: str | None


def build_cad_parameter_table(icd: ICDDocument, icd_sha256: str) -> dict[str, Any]:
    """Build canonical SI artifacts/params/icd_params.json consumed by build123d & MuJoCo."""
    return {
        "schema_version": "cpf.params/v0.1",
        "product_id": icd.product_metadata.id,
        "product_version": icd.product_metadata.version,
        "topology": icd.product_metadata.topology,
        "mcad_ownership_mode": icd.product_metadata.mcad_ownership_mode,
        "source_icd_sha256": icd_sha256,
        "canonical_units": icd.canonical_units.model_dump(),
        "envelope_mm": icd.mechanical_interfaces.envelope_mm.model_dump(),
        "mass_budget_kg": icd.mechanical_interfaces.mass_budget_kg,
        "link_parameters": icd.mechanical_interfaces.link_parameters.model_dump(),
        "mounting_patterns": [m.model_dump() for m in icd.mechanical_interfaces.mounting_patterns],
        "keep_out_zones": [k.model_dump() for k in icd.mechanical_interfaces.keep_out_zones],
        "joints": [
            {
                "id": j.id,
                "cad_frame": j.cad_frame,
                "type": j.type,
                "actuated": j.actuated,
                "parent_link": j.parent_link,
                "child_link": j.child_link,
                "axis": list(j.axis),
                "origin_mm": list(j.origin_mm),
                "limits": icd.kinematic_chain.motion_limits[j.id].model_dump(exclude_none=True),
                "joint_continuous_torque_nm": j.joint_continuous_torque_nm,
                "joint_peak_torque_nm": j.joint_peak_torque_nm,
                "joint_continuous_force_n": j.joint_continuous_force_n,
                "joint_peak_force_n": j.joint_peak_force_n,
            }
            for j in icd.kinematic_chain.joints
        ],
        "payload_profile": icd.kinematic_chain.payload_profile.model_dump(),
    }


def _render_template(template_name: str, context: dict[str, Any]) -> str:
    env = Environment(
        loader=FileSystemLoader(str(TEMPLATES_DIR)),
        undefined=StrictUndefined,
        keep_trailing_newline=True,
    )
    return env.get_template(template_name).render(**context)


def _write_or_check(path: Path, content: str, check_diff: bool, drifted: list[Path]) -> None:
    if check_diff:
        if not path.is_file() or path.read_text(encoding="utf-8") != content:
            drifted.append(path)
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(content, encoding="utf-8")


def _compile_protobuf(
    product_root: Path,
    proto_rel: str,
    cloud_out_dir: Path,
    check_diff: bool,
    drifted: list[Path],
) -> tuple[bool, str | None]:
    proto_path = product_root / proto_rel
    proto_dir = proto_path.parent
    expected_out = cloud_out_dir / f"{proto_path.stem}_pb2.py"

    cmd: list[str] | None = None
    try:
        import grpc_tools.protoc  # noqa: F401

        cmd = [
            sys.executable,
            "-m",
            "grpc_tools.protoc",
            f"-I{proto_dir}",
            f"--python_out={cloud_out_dir}",
            str(proto_path),
        ]
    except ImportError:
        protoc_bin = shutil.which("protoc")
        if protoc_bin:
            cmd = [
                protoc_bin,
                f"-I{proto_dir}",
                f"--python_out={cloud_out_dir}",
                str(proto_path),
            ]

    if cmd is None:
        return False, "protoc / grpcio-tools not installed; install `codegen` extra or protoc"

    if check_diff:
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp_out = Path(tmpdir)
            check_cmd = [
                c if not c.startswith("--python_out=") else f"--python_out={tmp_out}" for c in cmd
            ]
            subprocess.run(check_cmd, check=True, capture_output=True, text=True)
            generated_bytes = (tmp_out / expected_out.name).read_bytes()
            if not expected_out.is_file() or expected_out.read_bytes() != generated_bytes:
                drifted.append(expected_out)
        return True, None

    cloud_out_dir.mkdir(parents=True, exist_ok=True)
    (cloud_out_dir / "__init__.py").touch(exist_ok=True)
    subprocess.run(cmd, check=True, capture_output=True, text=True)
    return True, None


def compile_stage1(
    repo_root: Path,
    icd_rel: str = "spec/icd.yaml",
    requirements_rel: str = "spec/requirements.yaml",
    check_diff: bool = False,
    require_proto: bool = False,
) -> tuple[Stage1CompileResult | None, list[ConflictIssue]]:
    """Run Stage 1 (`1_spec_and_contract_compile`) for a single product root."""
    product_root = repo_root
    icd_path = product_root / icd_rel
    req_path = product_root / requirements_rel

    icd, _req, issues = load_and_validate_icd(
        icd_path=icd_path,
        requirements_path=req_path,
        repo_root=product_root,
    )
    if issues:
        return None, issues

    icd_sha256 = compute_sha256(icd_path)
    drifted: list[Path] = []
    written: list[Path] = []

    # 1. Export JSON Schema (`spec/schemas/icd.schema.json`)
    schema_path = product_root / "spec/schemas/icd.schema.json"
    schema_content = json.dumps(export_icd_json_schema(None), indent=2, sort_keys=True) + "\n"
    _write_or_check(schema_path, schema_content, check_diff, drifted)
    written.append(schema_path)

    # 2. Render embedded C headers & zero-heap proto3 wire codec (`firmware/generated/`)
    wire_channel_count = len(icd.kinematic_chain.joints)
    pf_actuator_dim = sum(1 for j in icd.kinematic_chain.joints if j.actuated)
    lighting_ext = icd.extensions.get("lighting", {})
    pf_pixel_bytes = 0
    if isinstance(lighting_ext, dict):
        for ch in lighting_ext.get("led_channels", []):
            if isinstance(ch, dict):
                pf_pixel_bytes += int(ch.get("pixel_count", 0)) * 4

    ctx = {
        "icd": icd,
        "icd_sha256": icd_sha256,
        "wire_channel_count": wire_channel_count,
        "pf_state_dim": wire_channel_count,
        "pf_actuator_dim": pf_actuator_dim,
        "pf_pixel_bytes": pf_pixel_bytes,
    }
    pins_h_path = product_root / "firmware/generated/icd_pins.h"
    limits_h_path = product_root / "firmware/generated/icd_limits.h"
    abi_h_path = product_root / "firmware/generated/pf_sil_abi.h"
    wire_h_path = product_root / "firmware/generated/telemetry_wire.h"
    wire_c_path = product_root / "firmware/generated/telemetry_wire.c"
    _write_or_check(pins_h_path, _render_template("icd_pins.h.j2", ctx), check_diff, drifted)
    _write_or_check(limits_h_path, _render_template("icd_limits.h.j2", ctx), check_diff, drifted)
    _write_or_check(abi_h_path, _render_template("pf_sil_abi.h.j2", ctx), check_diff, drifted)
    _write_or_check(wire_h_path, _render_template("telemetry_wire.h.j2", ctx), check_diff, drifted)
    _write_or_check(wire_c_path, _render_template("telemetry_wire.c.j2", ctx), check_diff, drifted)
    written.extend([pins_h_path, limits_h_path, abi_h_path, wire_h_path, wire_c_path])

    # 2b. Render domain-plugin Stage 1 artifacts (e.g. icd_led_map.h for smart-lighting)
    profile = resolve_domain_profile(icd)
    reg = get_default_registry()
    if profile.spec_plugin_id in reg.spec_plugins:
        spec_plugin = reg.get_spec(profile.spec_plugin_id)
        raw_ext = icd.extensions.get(spec_plugin.extension_key)
        ext_obj = (
            spec_plugin.schema_model.model_validate(raw_ext) if raw_ext is not None else None
        )
        for rel_out, rendered in sorted(
            spec_plugin.render_stage1_artifacts(icd, ext_obj, icd_sha256).items()
        ):
            out_file = product_root / rel_out
            _write_or_check(out_file, rendered, check_diff, drifted)
            written.append(out_file)

    # 3. Generate canonical CAD parameter table (`artifacts/params/icd_params.json`)
    params_path = product_root / "artifacts/params/icd_params.json"
    params_content = (
        json.dumps(build_cad_parameter_table(icd, icd_sha256), indent=2, sort_keys=True) + "\n"
    )
    _write_or_check(params_path, params_content, check_diff, drifted)
    written.append(params_path)

    # 4. Compile Protobuf cloud schema (`artifacts/cloud/<proto>_pb2.py`)
    proto_rel = icd.software_contracts.telemetry_schema_ref.split("#", 1)[0]
    cloud_out_dir = product_root / "artifacts/cloud"
    proto_ok, proto_note = _compile_protobuf(
        product_root=product_root,
        proto_rel=proto_rel,
        cloud_out_dir=cloud_out_dir,
        check_diff=check_diff,
        drifted=drifted,
    )
    if proto_ok:
        written.append(cloud_out_dir / f"{Path(proto_rel).stem}_pb2.py")
    elif require_proto:
        return None, [
            ConflictIssue(
                category="proto_codegen_unavailable",
                message=proto_note or "protoc failed",
            )
        ]

    return (
        Stage1CompileResult(
            icd=icd,
            icd_sha256=icd_sha256,
            written_files=written,
            drifted_files=drifted,
            proto_compiled=proto_ok,
            proto_note=proto_note,
        ),
        [],
    )
