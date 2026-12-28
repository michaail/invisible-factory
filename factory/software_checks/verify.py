"""Stage 5 (`5_software_factory_build`) deterministic verification gate.

Enforces context/foundation/factory-spec.yaml:
  1. Strict HAL isolation (`hal_isolation: mandatory`, R-10): zero MCU headers in firmware/src/
  2. Native host C compilation (`libpan_tilt_core.so/.dylib`) with `-Wall -Wextra -Werror`
  3. Static analysis (`cppcheck`) when installed (Verification Plane Docker container)
  4. Firmware C header <-> Cloud Protobuf (`telemetry_pb2.py`) contract compatibility
  5. Optional FastAPI + SQLite round-trip smoke test when `cloud` extra is installed
"""

from __future__ import annotations

import importlib.util
import platform
import re
import shutil
import subprocess
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from factory.icd.validator import load_and_validate_icd

FORBIDDEN_SRC_INCLUDES = (
    "esp_",
    "freertos/",
    "driver/",
    "soc/",
    "hal/",
    "Arduino.h",
    "icd_pins.h",
)


@dataclass(frozen=True)
class SoftwareCheckIssue:
    category: str
    message: str


def native_lib_path(repo_root: Path) -> Path:
    ext = ".dylib" if platform.system() == "Darwin" else ".so"
    return repo_root / f"artifacts/firmware/libpan_tilt_core{ext}"


def check_hal_isolation(repo_root: Path) -> list[SoftwareCheckIssue]:
    """Ensure firmware/src/ never includes MCU-specific or ESP-IDF headers."""
    issues: list[SoftwareCheckIssue] = []
    src_dir = repo_root / "firmware/src"
    for path in sorted(src_dir.rglob("*")):
        if path.suffix not in {".c", ".h", ".cpp", ".hpp"}:
            continue
        text = path.read_text(encoding="utf-8")
        for line in text.splitlines():
            stripped = line.strip()
            if not stripped.startswith("#include"):
                continue
            for forbidden in FORBIDDEN_SRC_INCLUDES:
                if forbidden in stripped:
                    issues.append(
                        SoftwareCheckIssue(
                            "hal_isolation_violation",
                            f"{path.relative_to(repo_root)} includes MCU-bound header: {stripped}",
                        )
                    )
    return issues


def build_native_sil_library(repo_root: Path, out_path: Path | None = None) -> Path:
    """Compile firmware/src + host_mock HAL into a shared library for MuJoCo SiL."""
    cc = shutil.which("gcc") or shutil.which("cc") or shutil.which("clang")
    if cc is None:
        raise RuntimeError("No C compiler (gcc/cc/clang) found on PATH")

    target = out_path if out_path is not None else native_lib_path(repo_root)
    target.parent.mkdir(parents=True, exist_ok=True)

    sources = [
        str(repo_root / "firmware/src/pan_tilt_controller.c"),
        str(repo_root / "firmware/generated/telemetry_wire.c"),
        str(repo_root / "firmware/hal/host_mock/sil_bridge.c"),
    ]
    cmd = [
        cc,
        "-std=c11",
        "-O2",
        "-fPIC",
        "-shared",
        "-Wall",
        "-Wextra",
        "-Werror",
        f"-I{repo_root / 'firmware/generated'}",
        f"-I{repo_root / 'firmware/src'}",
        *sources,
        "-lm",
        "-o",
        str(target),
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f"Native firmware build failed:\n{proc.stderr}")

    # Also syntax-check ESP32-S3 HAL drivers + app_main against generated icd_pins.h & icd_limits.h
    with tempfile.TemporaryDirectory() as tmpdir:
        for src_rel in ("firmware/hal/esp32s3/hal_drivers.c", "firmware/hal/esp32s3/app_main.c"):
            obj_out = Path(tmpdir) / f"{Path(src_rel).stem}.o"
            esp_cmd = [
                cc,
                "-std=c11",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-c",
                f"-I{repo_root / 'firmware/generated'}",
                f"-I{repo_root / 'firmware/src'}",
                f"-I{repo_root / 'firmware/hal/esp32s3'}",
                str(repo_root / src_rel),
                "-o",
                str(obj_out),
            ]
            esp_proc = subprocess.run(esp_cmd, capture_output=True, text=True, check=False)
            if esp_proc.returncode != 0:
                raise RuntimeError(
                    f"ESP32-S3 HAL compile check failed ({src_rel}):\n{esp_proc.stderr}"
                )

    return target


def run_cppcheck(repo_root: Path) -> list[SoftwareCheckIssue]:
    """Run cppcheck static analysis on firmware/src and firmware/hal when installed."""
    cppcheck = shutil.which("cppcheck")
    if cppcheck is None:
        return []
    proc = subprocess.run(
        [
            cppcheck,
            "--error-exitcode=1",
            "--enable=warning,performance,portability",
            "--suppress=missingIncludeSystem",
            f"-I{repo_root / 'firmware/generated'}",
            f"-I{repo_root / 'firmware/src'}",
            str(repo_root / "firmware/src"),
            str(repo_root / "firmware/hal/host_mock"),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    if proc.returncode != 0:
        return [
            SoftwareCheckIssue(
                "cppcheck_finding",
                f"cppcheck reported static analysis errors:\n{proc.stderr.strip()}",
            )
        ]
    return []


def _verify_c_python_proto3_roundtrip(lib_path: Path, pb: Any) -> list[SoftwareCheckIssue]:
    """Verify bit-exact proto3 wire round-trip between C telemetry_wire.c and telemetry_pb2.py."""
    import ctypes

    class WireJoint(ctypes.Structure):
        _fields_ = [
            ("position_deg", ctypes.c_float),
            ("velocity_deg_s", ctypes.c_float),
            ("torque_nm", ctypes.c_float),
            ("phase_current_a", ctypes.c_float),
            ("encoder_raw_counts", ctypes.c_uint32),
        ]

    class WireTelemetry(ctypes.Structure):
        _fields_ = [
            ("timestamp_us", ctypes.c_uint64),
            ("sequence_id", ctypes.c_uint32),
            ("mode", ctypes.c_uint32),
            ("pan", WireJoint),
            ("tilt", WireJoint),
            ("bus_voltage_v", ctypes.c_float),
            ("bus_current_a", ctypes.c_float),
            ("pcb_temp_c", ctypes.c_float),
            ("active_fault", ctypes.c_uint32),
            ("safety_enabled", ctypes.c_bool),
        ]

    class WireCommand(ctypes.Structure):
        _fields_ = [
            ("timestamp_us", ctypes.c_uint64),
            ("sequence_id", ctypes.c_uint32),
            ("mode", ctypes.c_uint32),
            ("pan_target", ctypes.c_float),
            ("tilt_target", ctypes.c_float),
            ("max_torque_limit_nm", ctypes.c_float),
            ("clear_latched_faults", ctypes.c_bool),
            ("heartbeat_ack", ctypes.c_bool),
        ]

    issues: list[SoftwareCheckIssue] = []
    lib = ctypes.CDLL(str(lib_path))
    lib.sil_encode_telemetry.argtypes = [
        ctypes.POINTER(WireTelemetry),
        ctypes.POINTER(ctypes.c_uint8),
        ctypes.c_size_t,
    ]
    lib.sil_encode_telemetry.restype = ctypes.c_size_t
    lib.sil_decode_command.argtypes = [
        ctypes.POINTER(ctypes.c_uint8),
        ctypes.c_size_t,
        ctypes.POINTER(WireCommand),
    ]
    lib.sil_decode_command.restype = ctypes.c_bool

    # 1. C -> Python TelemetryFrame
    c_frame = WireTelemetry(
        timestamp_us=123456,
        sequence_id=77,
        mode=1,
        pan=WireJoint(45.5, 12.0, 0.35, 0.8, 8192),
        tilt=WireJoint(-15.25, -4.0, -0.22, 0.6, 4096),
        bus_voltage_v=24.1,
        bus_current_a=0.95,
        pcb_temp_c=34.5,
        active_fault=3,
        safety_enabled=True,
    )
    buf = (ctypes.c_uint8 * 128)()
    n_bytes = int(lib.sil_encode_telemetry(ctypes.byref(c_frame), buf, 128))
    if n_bytes == 0:
        return [SoftwareCheckIssue("c_proto3_encode_failed", "sil_encode_telemetry returned 0")]
    py_frame = pb.TelemetryFrame()
    py_frame.ParseFromString(bytes(buf[:n_bytes]))
    if (
        py_frame.sequence_id != 77
        or abs(py_frame.pan.position_deg - 45.5) > 1e-3
        or abs(py_frame.tilt.torque_nm - (-0.22)) > 1e-3
        or py_frame.active_fault != pb.FAULT_BUS_BROWNOUT
        or not py_frame.safety_enabled
    ):
        issues.append(
            SoftwareCheckIssue(
                "c_to_python_wire_mismatch",
                f"Decoded Python TelemetryFrame mismatch: {py_frame}",
            )
        )

    # 2. Python -> C CommandFrame
    py_cmd = pb.CommandFrame(
        timestamp_us=987654,
        sequence_id=9,
        mode=pb.CONTROL_MODE_POSITION_DEG,
        pan_target=88.5,
        tilt_target=-22.25,
        max_torque_limit_nm=1.04,
        clear_latched_faults=True,
        heartbeat_ack=True,
    )
    raw_cmd = py_cmd.SerializeToString()
    c_cmd_buf = (ctypes.c_uint8 * len(raw_cmd)).from_buffer_copy(raw_cmd)
    c_cmd = WireCommand()
    ok = bool(lib.sil_decode_command(c_cmd_buf, len(raw_cmd), ctypes.byref(c_cmd)))
    if (
        not ok
        or c_cmd.sequence_id != 9
        or abs(c_cmd.pan_target - 88.5) > 1e-3
        or abs(c_cmd.tilt_target - (-22.25)) > 1e-3
        or not c_cmd.clear_latched_faults
        or not c_cmd.heartbeat_ack
    ):
        issues.append(
            SoftwareCheckIssue(
                "python_to_c_wire_mismatch",
                f"C decoded CommandFrame mismatch (ok={ok}, seq={c_cmd.sequence_id})",
            )
        )
    return issues


def verify_firmware_cloud_contract(
    repo_root: Path,
    lib_path: Path | None = None,
) -> list[SoftwareCheckIssue]:
    """Verify icd_limits.h fault codes match cloud/generated/telemetry_pb2.py 1-to-1."""
    issues: list[SoftwareCheckIssue] = []
    limits_h = (repo_root / "firmware/generated/icd_limits.h").read_text(encoding="utf-8")
    c_faults: dict[str, int] = {}
    for m in re.finditer(r"ICD_(FAULT_[A-Z0-9_]+)\s*=\s*(\d+)", limits_h):
        c_faults[m.group(1)] = int(m.group(2))

    from cloud.generated import telemetry_pb2

    pb: Any = telemetry_pb2
    pb_faults = {k: int(v) for k, v in pb.FaultCode.items()}
    if c_faults != pb_faults:
        issues.append(
            SoftwareCheckIssue(
                "firmware_cloud_enum_drift",
                f"icd_limits.h faults ({c_faults}) != telemetry_pb2.FaultCode ({pb_faults})",
            )
        )

    if lib_path is not None and lib_path.is_file():
        issues.extend(_verify_c_python_proto3_roundtrip(lib_path, pb))

    # Round-trip a real TelemetryFrame through FastAPI + SQLite if cloud extra is installed
    has_cloud = (
        importlib.util.find_spec("fastapi") is not None
        and importlib.util.find_spec("httpx") is not None
    )
    if has_cloud:
        from fastapi.testclient import TestClient  # type: ignore[import-not-found]

        from cloud.app.main import create_twin_app

        with tempfile.TemporaryDirectory() as tmpdir:
            app = create_twin_app(database_url=f"sqlite:///{tmpdir}/test_twin.db")
            client = TestClient(app)
            frame = pb.TelemetryFrame(
                timestamp_us=1000,
                sequence_id=42,
                mode=pb.CONTROL_MODE_POSITION_DEG,
                bus_voltage_v=24.0,
                bus_current_a=0.45,
                pcb_temp_c=31.5,
                active_fault=pb.FAULT_NONE,
                safety_enabled=True,
            )
            frame.pan.position_deg = 25.0
            frame.tilt.position_deg = 15.0
            resp = client.post(
                "/api/v1/telemetry/protobuf",
                content=frame.SerializeToString(),
                headers={"Content-Type": "application/x-protobuf"},
            )
            if resp.status_code != 200 or resp.json().get("sequence_id") != 42:
                issues.append(
                    SoftwareCheckIssue(
                        "cloud_ingest_failed",
                        f"FastAPI Protobuf ingest failed: {resp.status_code} {resp.text}",
                    )
                )
            latest = client.get("/api/v1/telemetry/latest")
            if latest.status_code != 200 or latest.json().get("active_fault") != "FAULT_NONE":
                issues.append(
                    SoftwareCheckIssue(
                        "cloud_query_failed",
                        f"FastAPI latest query failed: {latest.status_code} {latest.text}",
                    )
                )
            cmd_resp = client.post(
                "/api/v1/command",
                json={"mode": "CONTROL_MODE_POSITION_DEG", "pan_target": 45.0, "tilt_target": 20.0},
            )
            if cmd_resp.status_code != 200 or cmd_resp.json().get("pan_target") != 45.0:
                issues.append(
                    SoftwareCheckIssue(
                        "cloud_command_failed",
                        f"FastAPI command endpoint failed: {cmd_resp.status_code} {cmd_resp.text}",
                    )
                )

    return issues


def verify_stage5_software(repo_root: Path) -> tuple[dict[str, Any], list[SoftwareCheckIssue]]:
    """Run complete Stage 5 blocking verification gate."""
    icd, _req, s1_issues = load_and_validate_icd(repo_root / "spec/icd.yaml", repo_root=repo_root)
    if s1_issues:
        return {}, [SoftwareCheckIssue("stage1_invalid", i.message) for i in s1_issues]

    issues: list[SoftwareCheckIssue] = []
    issues.extend(check_hal_isolation(repo_root))

    lib_path: Path | None = None
    try:
        lib_path = build_native_sil_library(repo_root)
    except Exception as exc:  # noqa: BLE001
        issues.append(SoftwareCheckIssue("firmware_compile_failed", str(exc)))

    issues.extend(run_cppcheck(repo_root))
    issues.extend(verify_firmware_cloud_contract(repo_root, lib_path=lib_path))

    summary = {
        "product_id": icd.product_metadata.id,
        "native_sil_lib": str(lib_path.relative_to(repo_root)) if lib_path else None,
        "cppcheck_available": shutil.which("cppcheck") is not None,
        "cloud_tested": importlib.util.find_spec("fastapi") is not None,
        "issue_count": len(issues),
    }
    return summary, issues
