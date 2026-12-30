"""Stage 5 software build, HAL isolation, and firmware-cloud Protobuf contract tests."""

from __future__ import annotations

from pathlib import Path

from factory.software_checks.verify import verify_stage5_software
from factory.workspace import resolve_product

REPO_ROOT = Path(__file__).resolve().parent.parent
PAN_TILT = resolve_product(REPO_ROOT, "pan_tilt_v01").product_root


def test_stage5_firmware_hal_and_cloud_contract_pass() -> None:
    summary, issues = verify_stage5_software(repo_root=PAN_TILT)
    assert issues == []
    assert summary["native_sil_lib"] is not None
    assert (PAN_TILT / summary["native_sil_lib"]).is_file()
