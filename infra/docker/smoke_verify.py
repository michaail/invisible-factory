"""Phase 0 Exit Criterion #4 hello-world smoke test for the Verification Plane container.

Verifies every required headless verification tool in one deterministic pass:
  - Stage 1 `factory` ICD validator & generated-diff check
  - `build123d` parametric solid build, watertightness check, and STEP export (mm)
  - `kicad-cli` version check (headless KiCad 9.x)
  - `wireviz` harness YAML -> SVG & BOM TSV compilation
  - `mujoco` 2-DOF pan-tilt MJCF compilation & forward dynamics stepping
  - `ccx` (CalculiX) & `gmsh` headless linear static FEA toolchain check
  - `pio` (PlatformIO), `gcc`, `cmake`, and `cppcheck` firmware toolchain check
  - `pytest` unit test suite execution
"""

from __future__ import annotations

import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent.parent


def _run(cmd: list[str], *, cwd: Path | None = None, allow_rc: tuple[int, ...] = (0,)) -> str:
    proc = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, check=False)
    if proc.returncode not in allow_rc:
        raise RuntimeError(
            f"Command failed (rc={proc.returncode}): {' '.join(cmd)}\n"
            f"STDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
        )
    return (proc.stdout + proc.stderr).strip()


def check_stage1_and_pytest() -> None:
    _run(["factory", "verify", "--all", "--stage", "1"], cwd=REPO_ROOT)
    _run(["pytest", "tests/test_stage1_icd.py"], cwd=REPO_ROOT)
    print("[PASS] Stage 1 multi-product ICD check & pytest suite")


def check_build123d() -> None:
    import build123d as b3d

    box = b3d.Box(10.0, 20.0, 30.0)
    assert box.is_valid, "build123d solid is not valid/watertight"
    assert abs(box.volume - 6000.0) < 1e-3, f"Unexpected volume: {box.volume}"
    with tempfile.TemporaryDirectory() as tmpdir:
        step_path = Path(tmpdir) / "smoke_box.step"
        b3d.export_step(box, str(step_path))
        assert step_path.is_file() and step_path.stat().st_size > 0
    print(f"[PASS] build123d (valid solid volume={box.volume:.1f} mm^3, STEP exported)")


def check_mujoco() -> None:
    import mujoco

    mjcf = """
    <mujoco model="pan_tilt_smoke">
      <worldbody>
        <body name="pan_yoke" pos="0 0 0.065">
          <joint name="JNT_pan_z" type="hinge" axis="0 0 1" range="-2.967 2.967"/>
          <geom type="box" size="0.03 0.03 0.025" mass="0.35"/>
          <body name="tilt_bracket" pos="0 0 0.050">
            <joint name="JNT_tilt_y" type="hinge" axis="0 1 0" range="-0.785 1.571"/>
            <geom type="box" size="0.025 0.025 0.02" mass="0.50"/>
          </body>
        </body>
      </worldbody>
      <actuator>
        <motor name="pan_motor" joint="JNT_pan_z"/>
        <motor name="tilt_motor" joint="JNT_tilt_y"/>
      </actuator>
    </mujoco>
    """
    model = mujoco.MjModel.from_xml_string(mjcf)
    data = mujoco.MjData(model)
    for _ in range(100):
        mujoco.mj_step(model, data)
    assert model.nq == 2 and model.nu == 2
    print(f"[PASS] MuJoCo {mujoco.__version__} (2-DOF pan-tilt MJCF stepped 100 frames)")


def check_kicad_cli() -> None:
    kicad_bin = shutil.which("kicad-cli")
    assert kicad_bin is not None, "kicad-cli not found on PATH"
    ver = _run([kicad_bin, "--version"])
    print(f"[PASS] kicad-cli ({ver})")


def check_wireviz() -> None:
    wv_bin = shutil.which("wireviz")
    assert wv_bin is not None, "wireviz not found on PATH"
    harness_yaml = """
connectors:
  J_CTRL:
    type: Molex Micro-Fit 3.0
    pincount: 4
    pinlabels: [V3V3, GND, SPI_SCK, SPI_MISO]
  J_ENC_PAN:
    type: JST-GH 4-pin
    pincount: 4
    pinlabels: [V3V3, GND, SPI_SCK, SPI_MISO]
cables:
  W_PAN_ENC:
    gauge: 26 AWG
    length: 0.25
    wirecount: 4
    colors: [RD, BK, YL, GN]
connections:
  -
    - J_CTRL: [1-4]
    - W_PAN_ENC: [1-4]
    - J_ENC_PAN: [1-4]
"""
    with tempfile.TemporaryDirectory() as tmpdir:
        yml = Path(tmpdir) / "smoke_harness.yml"
        yml.write_text(harness_yaml.strip() + "\n", encoding="utf-8")
        _run([wv_bin, str(yml)], cwd=Path(tmpdir))
        svg = Path(tmpdir) / "smoke_harness.svg"
        bom = Path(tmpdir) / "smoke_harness.bom.tsv"
        assert svg.is_file() and svg.stat().st_size > 0, "WireViz SVG missing"
        assert bom.is_file() and bom.stat().st_size > 0, "WireViz BOM TSV missing"
    print("[PASS] WireViz + Graphviz (harness YAML -> SVG & BOM TSV)")


def check_fea_tools() -> None:
    ccx = shutil.which("ccx")
    gmsh = shutil.which("gmsh")
    assert ccx is not None, "CalculiX (ccx) not found on PATH"
    assert gmsh is not None, "gmsh not found on PATH"
    ccx_out = _run([ccx, "-v"], allow_rc=(0, 1, 201)).splitlines()[0]
    assert "Version" in ccx_out, f"Unexpected CalculiX output: {ccx_out}"
    gmsh_out = _run([gmsh, "--version"]).splitlines()[0]
    print(f"[PASS] Linear FEA toolchain ({ccx_out} | gmsh {gmsh_out})")


def check_firmware_tools() -> None:
    pio = shutil.which("pio")
    gcc = shutil.which("gcc")
    cmake = shutil.which("cmake")
    cppcheck = shutil.which("cppcheck")
    assert pio is not None, "PlatformIO (pio) not found on PATH"
    assert gcc is not None and cmake is not None and cppcheck is not None
    pio_ver = _run([pio, "--version"])
    gcc_ver = _run([gcc, "--version"]).splitlines()[0]
    print(f"[PASS] Firmware toolchain ({pio_ver} | {gcc_ver})")


def main() -> int:
    checks = [
        check_stage1_and_pytest,
        check_build123d,
        check_mujoco,
        check_kicad_cli,
        check_wireviz,
        check_fea_tools,
        check_firmware_tools,
    ]
    for fn in checks:
        fn()
    print("\nALL VERIFICATION PLANE SMOKE CHECKS PASSED.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
