"""Phase 2 verification tests: Command API, MCAP logging, HITL gates, HIL dry-run, calibration."""

from __future__ import annotations

import importlib.util
from pathlib import Path
from typing import Any

import pytest

from cloud.twin.mcap_logger import PanTiltMcapRecorder, write_step_response_svg
from factory.ecad_checks.release import ApprovalRequiredError, export_manufacturing_release
from factory.hil.hil_runner import HilBenchConfig, HilSafetyApprovalError, run_hil_bench_suite
from factory.sim.calibrate import calibrate_joint_friction_damping
from factory.workspace import resolve_product

REPO_ROOT = Path(__file__).resolve().parent.parent
PAN_TILT = resolve_product(REPO_ROOT, "pan_tilt_v01").product_root


def test_hil_runner_blocks_live_motion_without_human_approval() -> None:
    cfg = HilBenchConfig(dry_run=False, human_approved_hil=False)
    with pytest.raises(HilSafetyApprovalError):
        run_hil_bench_suite(PAN_TILT, cfg)


def test_hil_runner_dry_run_mock_can_passes() -> None:
    cfg = HilBenchConfig(dry_run=True, human_approved_hil=False)
    report = run_hil_bench_suite(PAN_TILT, cfg)
    assert report["all_passed"] is True
    assert report["checks"]["hil_estop_gate"]["passed"] is True
    assert report["checks"]["hil_nominal_can_loopback"]["passed"] is True
    assert report["checks"]["hil_psu_brownout_trip"]["passed"] is True


def test_manufacturing_release_blocks_without_human_approval(tmp_path: Path) -> None:
    with pytest.raises(ApprovalRequiredError):
        export_manufacturing_release(
            PAN_TILT,
            human_approved=False,
            approver="",
            out_dir=tmp_path / "rel",
        )


def test_manufacturing_release_succeeds_when_human_approved(tmp_path: Path) -> None:
    manifest = export_manufacturing_release(
        PAN_TILT,
        human_approved=True,
        approver="Test Engineer",
        out_dir=tmp_path / "rel",
    )
    assert manifest["approved_by"] == "Test Engineer"
    assert (tmp_path / "rel/release_manifest.json").is_file()
    assert "bom.csv" in manifest["files"]


def test_sim_to_real_friction_damping_calibration_recovers_truth() -> None:
    true_damping = 0.022
    true_friction = 0.035
    speeds = [-2.5, -1.5, -0.8, -0.3, 0.3, 0.8, 1.5, 2.5]
    samples = [
        {
            "velocity_rad_s": v,
            "net_friction_torque_nm": true_damping * v + true_friction * (1.0 if v > 0 else -1.0),
        }
        for v in speeds
    ]
    res = calibrate_joint_friction_damping(samples, joint_id="tilt")
    assert abs(res.estimated_damping_nm_s_rad - true_damping) < 1e-4
    assert abs(res.estimated_friction_nm - true_friction) < 1e-4
    assert res.rmse_nm < 1e-5


def test_svg_step_response_plot_generated(tmp_path: Path) -> None:
    out_svg = tmp_path / "step.svg"
    write_step_response_svg(
        out_path=out_svg,
        times_ms=[0.0, 200.0, 600.0],
        pan_deg=[0.0, 88.0, 90.0],
        tilt_deg=[0.0, 42.0, 45.0],
        pan_target_deg=90.0,
        tilt_target_deg=45.0,
        pan_tau_nm=[1.0, 0.2, 0.0],
        tilt_tau_nm=[1.0, 0.3, 0.1],
    )
    text = out_svg.read_text(encoding="utf-8")
    assert "<svg" in text and "EVAL-NOM-01" in text


def test_mcap_protobuf_recorder_roundtrip(tmp_path: Path) -> None:
    if not PanTiltMcapRecorder.is_available():
        pytest.skip("mcap-protobuf-support not installed in this environment")
    from cloud.generated import telemetry_pb2

    pb: Any = telemetry_pb2
    mcap_file = tmp_path / "test_run.mcap"
    with PanTiltMcapRecorder(mcap_file) as rec:
        tf = pb.TelemetryFrame(timestamp_us=1000, sequence_id=1, bus_voltage_v=24.0)
        cmd = pb.CommandFrame(timestamp_us=1000, sequence_id=1, pan_target=30.0, tilt_target=15.0)
        rec.write_telemetry(tf, 1_000_000)
        rec.write_command(cmd, 1_000_000)
        assert rec.message_count == 2
    assert mcap_file.is_file() and mcap_file.stat().st_size > 100


def test_cloud_outbound_command_api(tmp_path: Path) -> None:
    if importlib.util.find_spec("fastapi") is None or importlib.util.find_spec("httpx") is None:
        pytest.skip("cloud extra not installed locally")
    from fastapi.testclient import TestClient  # type: ignore[import-not-found]

    from cloud.app.main import create_twin_app

    app = create_twin_app(database_url=f"sqlite:///{tmp_path}/twin.db")
    client = TestClient(app)
    resp = client.post(
        "/api/v1/command",
        json={"mode": "CONTROL_MODE_POSITION_DEG", "pan_target": 35.0, "tilt_target": -10.0},
    )
    assert resp.status_code == 200
    assert resp.json()["pan_target"] == 35.0
    latest = client.get("/api/v1/command/latest")
    assert latest.status_code == 200
    assert latest.json()["tilt_target"] == -10.0
