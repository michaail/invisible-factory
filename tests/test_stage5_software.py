"""Stage 5 software build, HAL isolation, and firmware-cloud Protobuf contract tests."""

from __future__ import annotations

from pathlib import Path

from factory.software_checks.verify import verify_stage5_software

REPO_ROOT = Path(__file__).resolve().parent.parent


def test_stage5_firmware_hal_and_cloud_contract_pass() -> None:
    summary, issues = verify_stage5_software(repo_root=REPO_ROOT)
    assert issues == []
    assert summary["native_sil_lib"] is not None
    assert (REPO_ROOT / summary["native_sil_lib"]).is_file()
