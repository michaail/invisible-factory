<div align="center">

# Invisible Factory — Cyber-Physical Product Factory

**Compile and deterministically verify Mechanical CAD, Rigid-Body Dynamics & FEA, KiCad 9 Electronics & Harnesses, HAL-Isolated C11 Firmware, and Live 3D Digital Twins from a single canonical specification (`spec/icd.yaml`).**

[![Spec Version](https://img.shields.io/badge/spec-cpf.factory%2Fv0.1-38bdf8)](context/foundation/factory-spec.yaml)
[![Release](https://img.shields.io/badge/release-v0.3-22c55e)](context/phase3/phase_3_multi_product_iteration_plan.md)
[![Python](https://img.shields.io/badge/python-3.12-3b82f6)](pyproject.toml)
[![Firmware](https://img.shields.io/badge/firmware-C11%20%7C%20ESP32--S3-f59e0b)](products/pan_tilt_v01/firmware/src/pan_tilt_controller.c)
[![Physics & FEA](https://img.shields.io/badge/sim-MuJoCo%204.2%20%2B%20CalculiX%202.21-10b981)](factory/sim/dynamics_and_fea.py)
[![ECAD](https://img.shields.io/badge/ecad-KiCad%209%20%2B%20WireViz-ef4444)](factory/ecad_checks/verify.py)

[**End-to-End `pan_tilt_v01` Walkthrough**](#end-to-end-process-visualization--pan_tilt_v01) · [**Quick Start (~5 min)**](#quick-start-local-host--5-minutes) · [**Docker CI Parity**](#full-headless-verification-plane-docker--zero-local-cadecad-installs) · [**Interactive Workflows**](#interactive-workflows-you-can-run-locally) · [**Architecture & Governance**](#architecture--repository-layout)

---

<img src="docs/assets/pan_tilt_digital_twin.gif" alt="pan_tilt_v01 Live Digital Twin Closed-Loop Simulation" width="100%" />

<sub><b>Live `pan_tilt_v01` Digital Twin Closed-Loop Simulation</b> — Real portable C11 firmware (<code>libpan_tilt_v01_core</code> @ <code>1000 Hz</code>) driving the CAD-compiled MuJoCo 4.2 RK4 plant while streaming native <code>proto3</code> <code>.mcap</code> telemetry: <b>(1)</b> <code>EVAL-NOM-01</code> <code>0° → +90° / +45°</code> step response → <b>(2)</b> <code>EVAL-NOM-02</code> coupled Figure-8 tracking → <b>(3)</b> <code>Stage 6</code> overcurrent/jam fault injection (<code>&lt;1 ms</code> PWM High-Z latch &amp; physical gravity droop) → <b>(4)</b> fault clear &amp; torque-clamped homing recovery. Launch interactively in your browser via <code>uv run factory twin run -p pan_tilt_v01</code>.</sub>

</div>

---

## Why Invisible Factory?

Hardware + firmware + simulation projects routinely drift apart across disconnected CAD assemblies, schematic spreadsheets, hand-copied C `#define` headers, and ad-hoc test scripts. **Invisible Factory** treats an electro-mechanical product like a deterministic compiler target:

1. **One Canonical SSOT (`products/<id>/spec/icd.yaml`):** Dimensions, joint frames, payload inertia, `24 V / 5 V / 3.3 V` rails, MCU pinouts, `proto3` wire schemas, safety interlock deadlines, and KPI targets live in one SI-normalized (`mm, kg, deg, Nm, N, V, A, Hz`) specification stamped by `SHA-256` across every downstream artifact.
2. **Six Blocking Verification Gates:** Every change must pass schema & pin-conflict compilation (**Stage 1**), watertight B-Rep & interference checks (**Stage 2**), workspace collision, inverse-dynamics actuator sizing & CalculiX stall-torque FEA (**Stage 3**), headless `kicad-cli` ERC, 100% netlist-to-ICD pin matching & component `V/I/P` derating (**Stage 4**), `gcc -Werror` / `cppcheck` HAL isolation & C↔Python `proto3` wire parity (**Stage 5**), and closed-loop MuJoCo SiL nominal + fault-injection evaluations (**Stage 6**).
3. **Two Execution Planes + Human-in-the-Loop (HITL) Governance:** AI agents and desktop GUI sessions (`build123d_mcp`, `kicad_mcp`, `<= 40` read-only tools) stay strictly in the **Authoring Plane**, while headless CI (**Verification Plane**) validates exclusively Git/Git-LFS neutral artifacts and blocks high-risk physical actions (power/RF copper commits, waivers, live HIL motor motion, fab releases) until explicit human sign-off.

---

## End-to-End Process Visualization — `pan_tilt_v01`

Below is the complete Stage 1 → Stage 6 compilation and verification trace for **`pan_tilt_v01`** (*Desktop 2-DOF Motorized Camera/Sensor Pan-Tilt Gimbal*, carrying a `0.50 kg` optical payload across `±170°` pan yaw and `-45°..+90°` tilt pitch).

<p align="center">
  <img src="docs/assets/pan_tilt_e2e_pipeline.svg" alt="pan_tilt_v01 6-Stage End-to-End Factory Pipeline" width="100%" />
</p>

### Stage 1 · Canonical ICD Specification & Cross-Domain Codegen

Editing [`products/pan_tilt_v01/spec/icd.yaml`](products/pan_tilt_v01/spec/icd.yaml) and running `uv run factory compile -p pan_tilt_v01` validates canonical SI units, scans all `29` `ESP32-S3-WROOM-1` pins and I2C/CAN/SPI buses against reserved boot/flash straps, and deterministically generates code contracts for CAD, firmware, and cloud:

| SSOT Source (`spec/icd.yaml` & `telemetry.proto`) | Generated Downstream Artifact | Consumer Stage |
| :--- | :--- | :--- |
| `mechanical_interfaces` + `kinematic_chain` | [`artifacts/params/icd_params.json`](products/pan_tilt_v01/artifacts/params/icd_params.json) | Stage 2 `build123d` & Stage 3 `MJCF` |
| `electrical_architecture.pin_assignments` (`29` pins) | [`firmware/generated/icd_pins.h`](products/pan_tilt_v01/firmware/generated/icd_pins.h) | Stage 5 `ESP32-S3` HAL |
| `motion_limits`, `power_rails`, `fault_codes` | [`firmware/generated/icd_limits.h`](products/pan_tilt_v01/firmware/generated/icd_limits.h) | Stage 5 C11 Controller |
| [`spec/contracts/telemetry.proto`](products/pan_tilt_v01/spec/contracts/telemetry.proto) | [`firmware/generated/telemetry_wire.c/.h`](products/pan_tilt_v01/firmware/generated/telemetry_wire.h) & [`telemetry_pb2.py`](products/pan_tilt_v01/artifacts/cloud/telemetry_pb2.py) | Stage 5 Zero-Heap C11 ↔ FastAPI / `.mcap` |

---

### Stages 2 & 3 · Parametric 3D MCAD (`build123d`), MuJoCo Dynamics & `CalculiX` Linear FEA

[`mcad/pan_tilt/assembly.py`](products/pan_tilt_v01/mcad/pan_tilt/assembly.py) builds **6 watertight B-Rep solids** directly from `icd_params.json`—including an RF-transparent `PETG-GF` base enclosure (housing the `70 × 70 × 1.6 mm` controller `pcb.step` and protecting the `2.4 GHz` antenna keep-out window), a `Ø24 mm` hollow pan cable bore, `6061-T6` aluminum load-bearing brackets, convex `COL_*.stl` collision hulls, and SHA-256 stamped [`mass_properties.json`](products/pan_tilt_v01/artifacts/mcad/mass_properties.json) with `JNT_pan_z` (`Z = 65 mm`) and `JNT_tilt_y` (`Z = 115 mm`) datum frames.

Stage 3 auto-compiles [`artifacts/sim/robot.mjcf`](products/pan_tilt_v01/artifacts/sim/robot.mjcf), sweeps a `121`-point workspace grid for self-collisions, computes inverse-dynamics torque/power envelopes ([`actuator_sizing.json`](products/pan_tilt_v01/artifacts/sim/actuator_sizing.json)), and meshes + solves worst-case `1.53 Nm` (`34.0 N`) stall-torque linear static FEA in **Gmsh + CalculiX 2.21** ([`fea_summary.json`](products/pan_tilt_v01/artifacts/fea/fea_summary.json)):

<p align="center">
  <img src="docs/assets/pan_tilt_mcad_and_fea.png" alt="pan_tilt_v01 Stage 2 build123d CAD and Stage 3 CalculiX FEA" width="100%" />
</p>

| Verification Metric | Contract Target (`icd.yaml`) | Verified `pan_tilt_v01` Value | Gate |
| :--- | :--- | :--- | :---: |
| **Watertight B-Rep & Pairwise Clashes** | `100%` watertight, `0` clashes (incl. `pcb.step`) | `6/6` solids watertight · `0` interferences | `PASS` |
| **Total Dry Mechanism Mass** | `<= 1.200 kg` (excl. `0.500 kg` payload) | **`0.735 kg`** (`116 × 132.5 × 135 mm` envelope) | `PASS` |
| **Workspace Reachability & Collision Sweep** | `100%` across `[-165°..+165°] × [-40°..+85°]` | **`121 / 121` points (`100.0%`)**, `0` self-collisions | `PASS` |
| **Duty-Cycle Actuator Sizing** | `<= 70.0%` of `0.765 Nm` cont. / `1.53 Nm` peak | **`21.53%` max RMS util** (`0.270 Nm` peak tilt, `5.00 W` peak) | `PASS` |
| **CalculiX Stall-Torque FEA (`pan_yoke`)** | `SF >= 2.0` (`Al 6061-T6`, $\sigma_y = 276\text{ MPa}$) | $\sigma_{\text{vm,max}} = 2.32\text{ MPa}$, $u_{\max} = 3.82\ \mu\text{m}$, **`SF = 119.14`** | `PASS` |
| **CalculiX Stall-Torque FEA (`tilt_bracket`)** | `SF >= 2.0` (`Al 6061-T6`, $\sigma_y = 276\text{ MPa}$) | $\sigma_{\text{vm,max}} = 1.40\text{ MPa}$, $u_{\max} = 0.13\ \mu\text{m}$, **`SF = 197.45`** | `PASS` |

---

### Stage 4 · Semantic `KiCad 9` ECAD, Derating Gate, `WireViz` Harness & Bench Viewer

Standard schematic ERC alone passes even when MCU pins are swapped or a `24 V` rail component is under-rated (*Risk `R-03`*). Stage 4 runs headless `kicad-cli sch erc` (`0` violations) on [`pan_tilt_controller.kicad_sch`](products/pan_tilt_v01/ecad/kicad/pan_tilt_controller.kicad_sch) **and** diffs the exported [`netlist.xml`](products/pan_tilt_v01/artifacts/ecad/netlist.xml) + [`bom.csv`](products/pan_tilt_v01/artifacts/ecad/bom.csv) directly against `spec/icd.yaml` (`29/29` pins matched; $\ge 30\%$ voltage and $\ge 25\%$ current/power derating enforced), compiles 5-loom system harnesses in **WireViz**, and generates an offline interactive **`ESP32-S3-DevKitC-1` Breadboard Wiring Guide** (`breadboard_viewer.html`) for rapid bench bring-up prior to custom PCB fabrication:

<p align="center">
  <img src="docs/assets/pan_tilt_ecad_architecture.svg" alt="pan_tilt_v01 Stage 4 ECAD Architecture and 29-Pin Allocation" width="100%" />
</p>

<details>
<summary><b>View Compiled Stage 4 WireViz 5-Loom System Harness Diagram (<code>pan_tilt_harness.svg</code>)</b></summary>
<br />
<p align="center">
  <img src="products/pan_tilt_v01/artifacts/ecad/harnesses/pan_tilt_harness.svg" alt="pan_tilt_v01 WireViz Compiled System Harness" width="100%" />
</p>
<sub>Compiled from <a href="products/pan_tilt_v01/ecad/harnesses/pan_tilt_harness.yml"><code>pan_tilt_harness.yml</code></a> and verified in Stage 4 for wire gauge ampacity (<code>18 AWG</code> 14 A umbilical vs. <code>4.0 A</code> max bus; <code>20 AWG</code> silicone BLDC motor looms; <code>26 AWG</code> shielded <code>JST-GH</code> SPI encoder looms routed through the <code>Ø24 mm</code> pan hollow shaft).</sub>
</details>

---

### Stages 5 & 6 · HAL-Isolated C11 Firmware, Cloud Proto3 Wire Parity & Closed-Loop MuJoCo SiL

In **Stage 5**, the portable C11 control & safety core ([`pan_tilt_controller.c`](products/pan_tilt_v01/firmware/src/pan_tilt_controller.c)) compiles cleanly with zero leaked vendor headers outside `firmware/hal/`—targeting both `ESP32-S3` peripherals (`MCPWM`, `SPI2`, `I2C0`, `TWAI0`, `GPIO`) and a native host shared library (`libpan_tilt_v01_core`), while proving bit-exact round-trip serialization between zero-heap C `telemetry_wire.c` and Python `telemetry_pb2.py` (`FastAPI` + `.mcap`).

In **Stage 6**, `libpan_tilt_v01_core` closes a `1000 Hz` feedback loop around `robot.mjcf` across **3 nominal motion profiles** and **5 hardware fault-injection scenarios** ([`traceability_report.json`](products/pan_tilt_v01/artifacts/sim/traceability_report.json)):

<p align="center">
  <img src="products/pan_tilt_v01/artifacts/sim/sil_step_response.svg" alt="pan_tilt_v01 Stage 6 Closed-Loop Step Response" width="92%" />
</p>

| Scenario ID | Stage 6 Closed-Loop Test Case | Requirement / Deadline | Measured Result | Gate |
| :--- | :--- | :--- | :--- | :---: |
| **`EVAL-NOM-01`** | Simultaneous `0° → +90°` Pan & `0° → +45°` Tilt Step (`0.50 kg`) | Settle `<= 600 ms`, Overshoot `<= 5%`, SSE `<= 0.25°` | Pan **`206 ms`** (`0.82%`, `0.12°`) · Tilt **`407 ms`** (`1.73%`, `0.10°`) | `PASS` |
| **`EVAL-NOM-02`** | Coupled Figure-8 Continuous Tracking Trajectory | `0` fault ticks, Torque util `<= 70%` | `0` faults · **`68.0%`** peak ceiling enforced | `PASS` |
| **`EVAL-NOM-03`** | Full-Workspace Boundary & Soft-Limit Homing Sweep | `0` self-collisions, soft-limit clamp active | `±165.7°` pan / `+85.8°` tilt · **`0` collisions**, soft-clamped | `PASS` |
| **`EVAL-FLT-01`** | Mechanical Joint Jam / Overcurrent Stall Mid-Slew | Trip `FAULT_JOINT_JAM_OVERCURRENT` `<= 20 ms` | Latched & zeroed torque in **`< 1.0 ms`** (`0.0 ms` tick) | `PASS` |
| **`EVAL-FLT-02`** | `AS5048A` SPI Encoder CRC Dropout / Frozen Angle | Trip `FAULT_ENCODER_DROPOUT` `<= 10 ms` | Latched PWM High-Z in **`< 1.0 ms`** (`0.0 ms` tick) | `PASS` |
| **`EVAL-FLT-03`** | `24 V` Bus Brownout Sag (`19.5 V < 21.6 V` UVLO) | Trip `FAULT_BUS_BROWNOUT` `<= 15 ms` | Controlled torque zero in **`2.0 ms`** | `PASS` |
| **`EVAL-FLT-04`** | External CAN 2.0B Command Heartbeat Loss | Trip `FAULT_CAN_HEARTBEAT_TIMEOUT` `<= 260 ms` | Watchdog safe-hold triggered at **`250.0 ms`** | `PASS` |
| **`EVAL-FLT-05`** | `+20%` Payload Overload (`0.60 kg`) + `+20%` Friction/Damping | Stable settle `<= 600 ms`, `0` false fault trips | Settled in **`168.0 ms`** (`2.13%` overshoot, `0` false trips) | `PASS` |

---

## Multi-Product Factory & Specification Iteration Loop

The factory engine (`factory/`, `cloud/`, `infra/`) is completely topology-agnostic—proven across **two fundamentally different physical mechanisms** under `products/<product_id>/`, plus `factory init` scaffolding and `factory iterate` automated change cascading:

| Product ID | Topology & Control Law | Verified Stages 1–6 Snapshot |
| :--- | :--- | :--- |
| **[`pan_tilt_v01`](products/pan_tilt_v01/spec/icd.yaml)** | **2-DOF fully actuated serial revolute gimbal** (`JNT_pan_z` yaw + `JNT_tilt_y` pitch), PID + gravity compensation | 6 watertight `build123d` parts (`0.735 kg`), dual-part CalculiX FEA (`SF = 119.14`), KiCad 9 schematic (`29/29` pins, `0` ERC), WireViz 5-loom harness, `8/8` MuJoCo SiL |
| **[`cart_pole_v01`](products/cart_pole_v01/spec/icd.yaml)** | **Underactuated inverted pendulum on motorized linear rail** (`JNT_cart_x` actuated prismatic + `JNT_pendulum_y` passive revolute), 4-state Riccati LQR | 4 watertight `build123d` parts (`1.607 kg`), CalculiX carriage FEA (`SF = 3431.87`), KiCad 9 schematic (`24/24` pins, `0` ERC), WireViz harness, `8/8` balancing & impulse-recovery SiL |

```mermaid
flowchart LR
    Edit["1. Human / Agent Edits<br/>products/&lt;id&gt;/spec/icd.yaml"] --> Diff["2. factory diff -p &lt;id&gt;<br/>Semantic Diff + Impacted Stages"]
    Diff --> Gate{"3. HITL Gate<br/>Triggered?"}
    Gate -- "High-Current / RF / Pin Change" --> Approve["Require Explicit Sign-Off<br/>--approve-gate &lt;gate_id&gt;"]
    Approve --> Cascade
    Gate -- "Mechanical / Control Param" --> Cascade["4. factory iterate -p &lt;id&gt;<br/>Re-run Impacted Stages 1–6"]
    Cascade --> Ledger["5. Before/After KPI Deltas<br/>Appended to spec/iterations.yaml"]
```

---

## Prerequisites

You can run the factory in **two ways** on your own machine (macOS, Linux, or Windows via WSL2):
- **Local Host Mode (fast, zero CAD/KiCad install):** validates Stages 1–6 against committed Git-LFS neutral artifacts, compiles & runs real native C11 firmware + MuJoCo SiL, runs the iteration engine, and launches the live **Viser 3D Digital Twin**.
- **Full Docker Verification Plane (1-to-1 CI parity):** runs every heavyweight headless tool (`build123d`, `MuJoCo`, `Gmsh` + `CalculiX`, `kicad-cli 9.x`, `WireViz`, `PlatformIO`, `cppcheck`) inside one reproducible `linux/amd64` container.

| Tool | Needed For | Install Guide |
| :--- | :--- | :--- |
| **Git + Git-LFS** | Required (`.step`, `.stl`, `.glb` CAD meshes are stored via Git-LFS) | `brew install git-lfs` (macOS) · `sudo apt install git-lfs` (Ubuntu/Debian) · [git-lfs.com](https://git-lfs.com) |
| **`uv`** (`>= 0.6`) | Required for local Python 3.12 workspace (`uv` downloads Python 3.12 automatically) | `curl -LsSf https://astral.sh/uv/install.sh \| sh` · [docs.astral.sh/uv](https://docs.astral.sh/uv/) |
| **C11 Compiler** (`clang` or `gcc`) | Required locally for Stage 5/6 native C firmware & Viser SiL | macOS: `xcode-select --install` · Ubuntu/Debian: `sudo apt install build-essential` |
| **Docker Desktop / Docker Engine** | Required for full local MCAD rebuilds, CalculiX FEA, `kicad-cli` ERC/DRC, and WireViz | [docs.docker.com/get-docker](https://docs.docker.com/get-docker/) *(Apple Silicon: enable Rosetta 2 for `linux/amd64` in Docker Desktop settings)* |
| **KiCad 9.x** *(optional)* | Interactive PCB layout & local read-only `kicad-python` IPC MCP | [kicad.org/download](https://www.kicad.org/download/) |
| **Lichtblick / Foxglove Studio** *(optional)* | Inspecting recorded `.mcap` Protobuf telemetry sessions | [lichtblicksuite.github.io](https://lichtblicksuite.github.io/) |

---

## Quick Start (Local Host — ~5 Minutes)

### 1. Clone the repository and pull Git-LFS CAD assets

```bash
git clone https://github.com/michaail/invisible-factory.git
cd invisible-factory
git lfs install
git lfs pull
```

> **Important:** Do not skip `git lfs pull`. Without LFS binary blobs, `.stl`/`.step` files remain small text pointers and MuJoCo/Viser will fail to load meshes.

### 2. Sync the Python 3.12 environment with `uv`

Pick the install profile matching what you want to run locally:

```bash
# Recommended: Stages 1–6 local verification, MuJoCo SiL, live Viser 3D twin,
# MCAP recording, FastAPI cloud backend, MCP servers, and dev test/lint tools
uv sync --extra codegen --extra cloud --extra sim --extra twin --extra mcp --group dev
```

<details>
<summary>Alternative lighter or specialized install profiles</summary>

```bash
# Lightweight (Stage 1 compile/validate, Stage 5/6 C11 + MuJoCo SiL, FastAPI, pytest)
uv sync --extra codegen --extra cloud --extra sim --group dev

# Optional native host extras (if you don't want to use Docker for these):
#   --extra mcad : build123d (OpenCASCADE) — best supported on Linux x86_64 or via Docker
#   --extra ecad : WireViz (requires system `graphviz` installed on PATH)
#   --extra hil  : python-can, pyserial, esptool (for physical USB-CAN / ESP32-S3 bench)
```

</details>

### 3. Verify both products and run the test suite

```bash
# List discovered products under products/<product_id>/
uv run factory products

# Run Stages 1–6 verification gates across ALL products
uv run factory verify --all

# Run the full pytest suite (Stages 1–6, R-03 negative ECAD gates, iteration engine, Viser smoke)
uv run pytest -v

# Static quality checks
uv run ruff check factory cloud infra products tests scripts
uv run mypy factory tests
```

---

## Full Headless Verification Plane (Docker — Zero Local CAD/ECAD Installs)

To rebuild parametric `build123d` STEP/STL/GLB geometry, run `Gmsh` + `CalculiX` linear static FEA, execute real `kicad-cli 9.x` schematic ERC/DRC/BOM/STEP exports, compile `WireViz` harnesses, and run `cppcheck` with **1-to-1 parity with GitHub Actions**, use the `linux/amd64` Verification Plane container:

### 1. Build the verification image (first build takes ~5–10 minutes and caches cleanly)

```bash
docker compose -f infra/docker/docker-compose.verify.yml build
```

*(To pre-warm the Espressif `espressif32` PlatformIO toolchain inside the image for offline ESP32-S3 cross-compilation, build with `docker compose -f infra/docker/docker-compose.verify.yml build --build-arg PREWARM_ESP32=true`.)*

### 2. Run the toolchain smoke test

```bash
docker compose -f infra/docker/docker-compose.verify.yml run --rm verify
```

### 3. Run full Stages 1–6 verification across every product

```bash
docker compose -f infra/docker/docker-compose.verify.yml run --rm verify \
  bash -c "factory verify --all && pytest -v tests/"
```

### 4. Rebuild CAD, Simulation, FEA, and Harnesses for a specific product

Replace `pan_tilt_v01` with `cart_pole_v01` (or your own product ID):

```bash
docker compose -f infra/docker/docker-compose.verify.yml run --rm verify bash -c "
  set -e
  factory compile -p pan_tilt_v01
  factory mcad build -p pan_tilt_v01
  factory sim run -p pan_tilt_v01
  factory ecad build-sch -p pan_tilt_v01
  wireviz products/pan_tilt_v01/ecad/harnesses/pan_tilt_harness.yml \
    -o products/pan_tilt_v01/artifacts/ecad/harnesses
  factory verify -p pan_tilt_v01
"
```

> **Windows users:** Run Docker commands from **WSL2 (Ubuntu)** with Docker Desktop's WSL2 integration enabled so volume mounts and file permissions match Linux CI.

---

## Interactive Workflows You Can Run Locally

### 1. Launch the Live Interactive 3D Digital Twin (`Viser`)

Runs the real compiled C11 controller (`lib<product>_core`) closed-loop against the real MuJoCo physics plant and streams the articulated 3D CAD assembly directly to your browser:

```bash
# 2-DOF pan-tilt gimbal (optionally record native Protobuf telemetry for Lichtblick/Foxglove)
uv run factory twin run -p pan_tilt_v01 --record-mcap /tmp/pan_tilt_session.mcap

# Self-balancing inverted pendulum (drag the Cart Target slider & click "Apply Pendulum Push")
uv run factory twin run -p cart_pole_v01
```

Open **http://127.0.0.1:8080** in any browser (pass `--port 8081` if `8080` is busy). Use the right-hand sidebar to command setpoints, toggle **Run Auto Demo Trajectory**, and inject Stage 6 hardware faults (E-Stop, overcurrent jam, encoder SPI dropout, `24 V` brownout, CAN heartbeat loss).

*(To regenerate the README Digital Twin recording and SVG/FEA visuals from live simulation data, run `uv run python scripts/generate_readme_media.py`.)*

### 2. Iterate on Specifications & Human Input (`factory diff` / `factory iterate`)

Edit any parameter in `products/<product_id>/spec/icd.yaml` (for example, changing `payload_profile.nominal_mass_kg` or power rail limits), then preview impact and cascade changes automatically:

```bash
# Preview changed ICD fields, impacted stages (1–6), and triggered HITL governance gates
uv run factory diff -p pan_tilt_v01

# Cascade impacted stages, display Before/After KPI deltas, and append to spec/iterations.yaml
uv run factory iterate -p pan_tilt_v01 \
  --author "Your Name" \
  --note "Evaluate 0.55 kg thermal camera payload update"
```

If an edit modifies high-current power rails, drivers, or pin assignments, `factory iterate` automatically blocks until explicit human sign-off is provided via `--approve-gate commit_pcb_layout_for_high_current_or_rf_nets`.

### 3. Scaffold a Brand-New Product Workspace

```bash
uv run factory init my_gimbal_v01 --topology revolute_2dof
# Or 1-DOF prismatic starter:
uv run factory init my_slider_v01 --topology prismatic_1dof
```

This creates a Stage-1-valid workspace under `products/<new_id>/` with canonical SI units, `spec/icd.yaml`, `spec/requirements.yaml`, `spec/contracts/telemetry.proto`, `spec/iterations.yaml`, and compiled C headers & CAD parameters.

### 4. Run the Cloud Telemetry & Command API (`FastAPI` + SQLite/Postgres)

```bash
# Defaults to sqlite:///./cloud_twin.db; override with FACTORY_CLOUD_DB_URL for Postgres/TimescaleDB
uv run uvicorn cloud.app.main:app --host 127.0.0.1 --port 8000 --reload
```

Interactive OpenAPI docs are available at **http://127.0.0.1:8000/docs** (`/api/v1/telemetry/protobuf`, `/api/v1/command`, `/ws/telemetry`, `/ws/control`).

### 5. Generate Breadboard & Bench Prototyping Wiring Guides (No Custom PCB Required)

To test electronics on a solderless breadboard + off-the-shelf breakout modules before fabricating a custom PCB, generate the ICD-synced Markdown wiring guide and interactive offline browser viewer:

```bash
uv run factory ecad build-breadboard -p pan_tilt_v01 --open
uv run factory ecad build-breadboard -p cart_pole_v01 --open
```

Outputs per product:
- `products/<id>/artifacts/ecad/breadboard_viewer.html` — interactive offline browser guide with a physical `ESP32-S3-DevKitC-1` Left/Right pinout diagram, step-by-step subsystem tabs, hover-to-highlight pin spotlight, and checkable wire list.
- `products/<id>/artifacts/ecad/breadboard_guide.md` — step-by-step Markdown guide grouped by subsystem with exact physical DevKit header pin locations, COTS breakout BOM, and 5-step smoke-test checklist.
- `products/<id>/ecad/harnesses/<id>_breadboard.yml` — machine-verifiable WireViz YAML checked for AWG ampacity in Stage 4.

### 6. Local HIL Dry-Run & HITL-Gated Manufacturing Release

```bash
# Deterministic mock-CAN HIL safety check (no bench hardware required)
uv run factory eval hil -p pan_tilt_v01 --dry-run
uv run factory eval hil -p cart_pole_v01 --dry-run

# Live bench HIL motion is blocked unless explicitly signed off:
# uv run factory eval hil -p pan_tilt_v01 --can-channel can0 --human-approved-hil

# Manufacturing release package export (HITL-gated)
uv run factory ecad release -p pan_tilt_v01 --human-approved --approver "Your Name"
```

### 7. Connect Scoped Authoring Plane MCP Servers (Optional, for AI Coding Agents)

The repository provides two read-only-by-default stdio MCP servers (`<= 40` tools per role) in `infra/mcp/`:
- [`infra/mcp/build123d_mcp.py`](infra/mcp/build123d_mcp.py) — inspect ICD parameters, `mass_properties.json`, STEP validity/bounding boxes, and pairwise interferences.
- [`infra/mcp/kicad_mcp.py`](infra/mcp/kicad_mcp.py) — strictly read-only inspection of electrical contracts and live KiCad 9 IPC sessions.

Copy [`infra/mcp/mcp.example.json`](infra/mcp/mcp.example.json) into your AI client's MCP configuration and replace `/ABS/PATH/TO/invisible-factory` with the absolute path to your local clone.

---

## Architecture & Repository Layout

```text
.
├── factory/                    # Reusable multi-product factory engine & CLI (`factory`)
│   ├── cli.py                  # Typer CLI: products, info, validate, compile, diff, iterate, init, verify, twin, eval
│   ├── workspace.py            # Product discovery & isolated workspace resolver
│   ├── scaffold.py             # `factory init` product scaffolder
│   ├── icd/                    # Stage 1 Pydantic v2 models, conflict validator, Jinja2 & protoc compiler
│   ├── mcad_checks/            # Stage 2 watertightness, mass budget, interference & drift verifier
│   ├── sim/                    # Stage 3 generic N-DOF CAD->MJCF compiler, inverse dynamics, CalculiX FEA, calibration
│   ├── ecad_checks/            # Stage 4 KiCad 9 sch generator, semantic netlist/derating checks, WireViz, release gate
│   ├── software_checks/        # Stage 5 HAL isolation, native C11 build, cppcheck, C<->Python proto3 roundtrip
│   ├── hil/                    # Stage 6 HITL-gated local HIL bench runner
│   └── iterate/                # Spec diff, HITL trigger detector, Stage 1–6 cascade & ledger engine
├── products/
│   ├── pan_tilt_v01/           # 2-DOF pan-tilt gimbal workspace (spec/, mcad/, ecad/, firmware/, evals/, artifacts/)
│   └── cart_pole_v01/          # Inverted pendulum on linear slider workspace
├── cloud/
│   ├── app/                    # FastAPI + SQLAlchemy telemetry ingestion & outbound CommandFrame API
│   └── twin/                   # Generic Viser 3D digital twin & Lichtblick/Foxglove `.mcap` recorder
├── infra/
│   ├── docker/                 # `Dockerfile.verify`, `docker-compose.verify.yml`, `smoke_verify.py`
│   └── mcp/                    # Scoped Authoring Plane FastMCP servers (`build123d_mcp.py`, `kicad_mcp.py`)
├── scripts/
│   └── generate_readme_media.py# Deterministic recorder for README Digital Twin GIF, FEA & pipeline visuals
├── docs/
│   ├── assets/                 # Visual pipeline diagrams, CalculiX FEA render & closed-loop Digital Twin GIF
│   └── learning/               # Deep-dive engineering curriculum (Polish) for Principal Hardware/Systems review
├── tests/                      # Multi-product verification, negative fault-injection (R-03), MCP, and iteration tests
└── context/                    # Authoritative `factory-spec.yaml` and Phase 0–3 decision checkpoints
```

### Core Invariants & Governance Guardrails

- **Single Source of Truth:** `products/<id>/spec/icd.yaml` drives all downstream CAD, ECAD, simulation, firmware, and cloud contracts with SHA-256 drift detection.
- **Canonical SI Units:** `mm`, `kg`, `deg`, `Nm`, `N`, `V`, `A`, `Hz` (normalized at every adapter boundary).
- **Two Execution Planes:** Desktop authoring tools remain in the **Authoring Plane**; the headless **Verification Plane** validates exclusively Git/Git-LFS neutral artifacts (`STEP`, `STL`, `mass_properties.json`, `.kicad_sch`/`.kicad_pcb`, `netlist.xml`, `MJCF`).
- **One-Way MCAD Ownership:** Parametric `build123d` Python scripts are master; GUI edits are never round-tripped back into code.
- **Explicit Human Approval (HITL) Required For:** live CAD/ECAD mutations, high-current/RF PCB layout commits, waiving ERC/DRC/FEA warnings, physical HIL motion on unverified firmware, and manufacturing releases.

---

## Troubleshooting

| Symptom | Cause & Fix |
| :--- | :--- |
| `ValueError` / `trimesh` or `MuJoCo` cannot read `.stl` files | Git-LFS blobs were not downloaded. Run `git lfs install && git lfs pull`. |
| `No C compiler (gcc/cc/clang) found on PATH` | Install Xcode Command Line Tools (`xcode-select --install` on macOS) or `build-essential` on Linux. |
| `build123d` or `kicad-cli` or `ccx` missing on host | Normal for lightweight host setups — run those stages inside the Docker container (`docker compose -f infra/docker/docker-compose.verify.yml run --rm verify ...`). |
| Slow or failing `linux/amd64` container on Apple Silicon | In Docker Desktop → Settings → General, enable **Use Virtualization framework** and **Use Rosetta for x86_64/amd64 emulation**. |
| `Address already in use` on port `8080` (`factory twin run`) | Pass another port: `uv run factory twin run -p pan_tilt_v01 --port 8081`. |
| `uv run` tries to access PyPI when offline | Pass `uv run --offline --no-sync ...` once dependencies have been synced. |

---

## Key Documents

- [Factory Specification](context/foundation/factory-spec.yaml) — Authoritative baseline specification (`ProductFactorySpec`).
- [Phase 0 Triage & Architecture Readiness](context/phase0/phase_0_triage_architecture_readiness.md) — Locked `D-01`–`D-06` and risk register (`R-01`–`R-10`).
- [Phase 0 Infrastructure & Tech Stack](context/phase0/phase_0_infrastructure_tech_stack.md) — Locked `INF-01`–`INF-08`, Docker CI blueprint, and MCP contracts.
- [Phase 1 Vertical Slice Plan](context/phase1/phase_1_vertical_slice_plan.md) — `pan_tilt_v01` Stages 1–6 completion record.
- [Phase 2 Hardware Bring-Up & Twin Plan](context/phase2/phase_2_hardware_bringup_plan.md) — `Viser` + `Lichtblick` `.mcap`, real `kicad-cli` ERC, C↔Python proto3, HIL & calibration.
- [Phase 3 Multi-Product & Iteration Plan](context/phase3/phase_3_multi_product_iteration_plan.md) — `products/<id>/` layout, `cart_pole_v01`, `factory iterate`, and `factory init`.
- [Agent Governance Rules](GEMINI.md) — Local repository context hierarchy and HITL guardrails.
- [Engineering Learning Guide](docs/learning/README.md) — End-to-end technical deep dive into the codebase (PL).
