"""Generic Stage 5 (`5_software_factory_build`) verification gate for any product workspace."""

from __future__ import annotations

import ctypes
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


def native_lib_path(product_root: Path) -> Path:
    ext = ".dylib" if platform.system() == "Darwin" else ".so"
    icd, _, _ = load_and_validate_icd(product_root / "spec/icd.yaml", repo_root=product_root)
    return product_root / f"artifacts/firmware/lib{icd.product_metadata.id}_core{ext}"


_PB2_CACHE: dict[Path, Any] = {}


def load_product_pb2(product_root: Path) -> Any:
    """Dynamically import `<product_root>/artifacts/cloud/*_pb2.py` with isolated DescriptorPool."""
    candidates = sorted((product_root / "artifacts/cloud").glob("*_pb2.py"))
    if not candidates:
        raise FileNotFoundError(f"No *_pb2.py found under {product_root / 'artifacts/cloud'}")
    pb_file = candidates[0].resolve()
    if pb_file in _PB2_CACHE:
        return _PB2_CACHE[pb_file]

    from google.protobuf import descriptor_pool

    mod_name = f"pb2_{product_root.name}_{pb_file.stem}"
    spec = importlib.util.spec_from_file_location(mod_name, pb_file)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Could not load Protobuf module: {pb_file}")
    mod = importlib.util.module_from_spec(spec)

    # Isolate each product's proto descriptors so multi-product `telemetry.proto` never collide
    isolated_pool = descriptor_pool.DescriptorPool()
    orig_default = descriptor_pool.Default
    descriptor_pool.Default = lambda: isolated_pool  # type: ignore[assignment]
    try:
        spec.loader.exec_module(mod)
    finally:
        descriptor_pool.Default = orig_default

    _PB2_CACHE[pb_file] = mod
    return mod


def check_hal_isolation(product_root: Path) -> list[SoftwareCheckIssue]:
    """Ensure firmware/src/ never includes MCU-specific or ESP-IDF headers."""
    issues: list[SoftwareCheckIssue] = []
    src_dir = product_root / "firmware/src"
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
                            f"{path.relative_to(product_root)} includes MCU-bound header: "
                            f"{stripped}",
                        )
                    )
    return issues


def build_native_sil_library(product_root: Path, out_path: Path | None = None) -> Path:
    """Compile firmware/src/*.c + telemetry_wire.c + host_mock HAL into a shared library."""
    cc = shutil.which("gcc") or shutil.which("cc") or shutil.which("clang")
    if cc is None:
        raise RuntimeError("No C compiler (gcc/cc/clang) found on PATH")

    target = out_path if out_path is not None else native_lib_path(product_root)
    target.parent.mkdir(parents=True, exist_ok=True)

    src_c = [str(p) for p in sorted((product_root / "firmware/src").glob("*.c"))]
    host_c = [str(p) for p in sorted((product_root / "firmware/hal/host_mock").glob("*.c"))]
    wire_c = product_root / "firmware/generated/telemetry_wire.c"
    sources = [*src_c, *host_c]
    if wire_c.is_file():
        sources.append(str(wire_c))

    fw_common_dir = Path(__file__).resolve().parent.parent / "plugins/firmware_common"
    cmd = [
        cc,
        "-std=c11",
        "-O2",
        "-fPIC",
        "-shared",
        "-Wall",
        "-Wextra",
        "-Werror",
        f"-I{product_root / 'firmware/generated'}",
        f"-I{product_root / 'firmware/src'}",
        f"-I{fw_common_dir}",
        *sources,
        "-lm",
        "-o",
        str(target),
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f"Native firmware build failed:\n{proc.stderr}")

    esp_dir = product_root / "firmware/hal/esp32s3"
    if esp_dir.is_dir():
        with tempfile.TemporaryDirectory() as tmpdir:
            for src_file in sorted(esp_dir.glob("*.c")):
                obj_out = Path(tmpdir) / f"{src_file.stem}.o"
                esp_cmd = [
                    cc,
                    "-std=c11",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-c",
                    f"-I{product_root / 'firmware/generated'}",
                    f"-I{product_root / 'firmware/src'}",
                    f"-I{fw_common_dir}",
                    f"-I{esp_dir}",
                    str(src_file),
                    "-o",
                    str(obj_out),
                ]
                esp_proc = subprocess.run(esp_cmd, capture_output=True, text=True, check=False)
                if esp_proc.returncode != 0:
                    raise RuntimeError(
                        f"ESP32-S3 HAL compile check failed ({src_file.name}):\n{esp_proc.stderr}"
                    )

    return target


def run_cppcheck(product_root: Path) -> list[SoftwareCheckIssue]:
    cppcheck = shutil.which("cppcheck")
    if cppcheck is None:
        return []
    fw_common_dir = Path(__file__).resolve().parent.parent / "plugins/firmware_common"
    proc = subprocess.run(
        [
            cppcheck,
            "--error-exitcode=1",
            "--enable=warning,performance,portability",
            "--suppress=missingIncludeSystem",
            f"-I{product_root / 'firmware/generated'}",
            f"-I{product_root / 'firmware/src'}",
            f"-I{fw_common_dir}",
            str(product_root / "firmware/src"),
            str(product_root / "firmware/hal/host_mock"),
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


def _verify_c_python_proto3_roundtrip(
    lib_path: Path, pb: Any, channel_count: int
) -> list[SoftwareCheckIssue]:
    arr_len = max(1, channel_count)

    class WireChannel(ctypes.Structure):
        _fields_ = [
            ("position", ctypes.c_float),
            ("velocity", ctypes.c_float),
            ("effort", ctypes.c_float),
            ("phase_current_a", ctypes.c_float),
            ("encoder_raw_counts", ctypes.c_uint32),
        ]

    class WireTelemetry(ctypes.Structure):
        _fields_ = [
            ("timestamp_us", ctypes.c_uint64),
            ("sequence_id", ctypes.c_uint32),
            ("mode", ctypes.c_uint32),
            ("channels", WireChannel * arr_len),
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
            ("targets", ctypes.c_float * arr_len),
            ("max_effort_limit", ctypes.c_float),
            ("clear_latched_faults", ctypes.c_bool),
            ("heartbeat_ack", ctypes.c_bool),
        ]

    issues: list[SoftwareCheckIssue] = []
    lib = ctypes.CDLL(str(lib_path))
    if not hasattr(lib, "sil_encode_telemetry") or not hasattr(lib, "sil_decode_command"):
        return issues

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

    c_frame = WireTelemetry(
        timestamp_us=123456,
        sequence_id=77,
        mode=1,
        bus_voltage_v=24.1,
        bus_current_a=0.95,
        pcb_temp_c=34.5,
        active_fault=3,
        safety_enabled=True,
    )
    if channel_count >= 1:
        c_frame.channels[0] = WireChannel(45.5, 12.0, 0.35, 0.8, 8192)
    if channel_count >= 2:
        c_frame.channels[1] = WireChannel(-15.25, -4.0, -0.22, 0.6, 4096)

    buf = (ctypes.c_uint8 * 256)()
    n_bytes = int(lib.sil_encode_telemetry(ctypes.byref(c_frame), buf, 256))
    if n_bytes == 0:
        return [SoftwareCheckIssue("c_proto3_encode_failed", "sil_encode_telemetry returned 0")]
    py_frame = pb.TelemetryFrame()
    py_frame.ParseFromString(bytes(buf[:n_bytes]))
    if (
        py_frame.sequence_id != 77
        or abs(py_frame.bus_voltage_v - 24.1) > 1e-2
        or py_frame.active_fault != 3
        or not py_frame.safety_enabled
    ):
        issues.append(
            SoftwareCheckIssue(
                "c_to_python_wire_mismatch",
                f"Decoded Python TelemetryFrame mismatch: {py_frame}",
            )
        )

    py_cmd = pb.CommandFrame(
        timestamp_us=987654,
        sequence_id=9,
        mode=1,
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
    product_root: Path,
    lib_path: Path | None = None,
    channel_count: int = 2,
) -> list[SoftwareCheckIssue]:
    """Verify icd_limits.h fault codes match product telemetry_pb2.py 1-to-1 and test cloud API."""
    issues: list[SoftwareCheckIssue] = []
    limits_h = (product_root / "firmware/generated/icd_limits.h").read_text(encoding="utf-8")
    c_faults: dict[str, int] = {}
    for m in re.finditer(r"ICD_(FAULT_[A-Z0-9_]+)\s*=\s*(\d+)", limits_h):
        c_faults[m.group(1)] = int(m.group(2))

    pb = load_product_pb2(product_root)
    pb_faults = {k: int(v) for k, v in pb.FaultCode.items()}
    if c_faults != pb_faults:
        issues.append(
            SoftwareCheckIssue(
                "firmware_cloud_enum_drift",
                f"icd_limits.h faults ({c_faults}) != telemetry_pb2.FaultCode ({pb_faults})",
            )
        )

    if lib_path is not None and lib_path.is_file():
        issues.extend(_verify_c_python_proto3_roundtrip(lib_path, pb, channel_count=channel_count))

    # Test shared multi-product FastAPI cloud app on EVERY product (`P4-R02`)
    has_cloud = (
        importlib.util.find_spec("fastapi") is not None
        and importlib.util.find_spec("httpx") is not None
    )
    if has_cloud:
        from fastapi.testclient import TestClient

        from cloud.app.main import create_twin_app

        with tempfile.TemporaryDirectory() as tmpdir:
            app = create_twin_app(
                database_url=f"sqlite:///{tmpdir}/test_twin.db",
                product_root=product_root,
            )
            client = TestClient(app)
            frame = pb.TelemetryFrame(
                timestamp_us=1000,
                sequence_id=42,
                mode=1,
                bus_voltage_v=24.0,
                bus_current_a=0.45,
                pcb_temp_c=31.5,
                active_fault=0,
                safety_enabled=True,
            )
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

            mode_names = [k for k, v in pb.ControlMode.items() if v != 0]
            cmd_mode = mode_names[0] if mode_names else "CONTROL_MODE_DISABLED"
            float_fields = [
                f.name
                for f in pb.CommandFrame.DESCRIPTOR.fields
                if f.type == f.TYPE_FLOAT and "limit" not in f.name
            ]
            targets_payload = {fname: 12.5 for fname in float_fields[:2]}
            cmd_resp = client.post(
                "/api/v1/command",
                json={"mode": cmd_mode, "targets": targets_payload},
            )
            if cmd_resp.status_code != 200 or cmd_resp.json().get("mode") != cmd_mode:
                issues.append(
                    SoftwareCheckIssue(
                        "cloud_command_failed",
                        f"FastAPI command endpoint failed: {cmd_resp.status_code} {cmd_resp.text}",
                    )
                )

    return issues


def verify_stage5_software(repo_root: Path) -> tuple[dict[str, Any], list[SoftwareCheckIssue]]:
    """Run complete Stage 5 blocking verification gate on a product workspace."""
    product_root = repo_root
    icd, _req, s1_issues = load_and_validate_icd(
        product_root / "spec/icd.yaml", repo_root=product_root
    )
    if s1_issues:
        return {}, [SoftwareCheckIssue("stage1_invalid", i.message) for i in s1_issues]

    issues: list[SoftwareCheckIssue] = []
    issues.extend(check_hal_isolation(product_root))

    lib_path: Path | None = None
    try:
        lib_path = build_native_sil_library(product_root)
    except Exception as exc:  # noqa: BLE001
        issues.append(SoftwareCheckIssue("firmware_compile_failed", str(exc)))

    issues.extend(run_cppcheck(product_root))
    issues.extend(
        verify_firmware_cloud_contract(
            product_root,
            lib_path=lib_path,
            channel_count=len(icd.kinematic_chain.joints),
        )
    )

    summary = {
        "product_id": icd.product_metadata.id,
        "native_sil_lib": str(lib_path.relative_to(product_root)) if lib_path else None,
        "cppcheck_available": shutil.which("cppcheck") is not None,
        "cloud_tested": importlib.util.find_spec("fastapi") is not None,
        "issue_count": len(issues),
    }
    return summary, issues
