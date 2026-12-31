# Invisible Factory — Cyber-Physical Product Factory

A multi-product **Cyber-Physical Product Factory** (`cpf.factory/v0.1` · current release `v0.3`) that compiles and verifies **mechanical CAD, rigid-body simulation & FEA, KiCad 9 electronics & WireViz harnesses, HAL-isolated C11 firmware, FastAPI cloud telemetry, and interactive 3D digital twins** from a single canonical Interface Control Document (`products/<product_id>/spec/icd.yaml`).

## Included Reference Products

| Product ID | Topology & Control | Verified Artifacts (Stages 1–6) |
| :--- | :--- | :--- |
| **`pan_tilt_v01`** | 2-DOF fully actuated revolute camera/sensor gimbal (`JNT_pan_z`, `JNT_tilt_y`), PID + gravity compensation | 6 watertight `build123d` parts (`0.735 kg`), dual-part CalculiX FEA (`SF = 119.14`), KiCad 9 schematic (`29/29` ICD pins, `0` ERC errors), WireViz harness, 8/8 closed-loop MuJoCo SiL |
| **`cart_pole_v01`** | Self-balancing inverted pendulum on a motorized linear slider (`JNT_cart_x` actuated prismatic + `JNT_pendulum_y` passive revolute), Riccati 4-state LQR | 4 watertight `build123d` parts (`1.607 kg`), CalculiX cart carriage FEA (`SF = 3431.87`), KiCad 9 schematic (`24/24` ICD pins, `0` ERC errors), WireViz harness, 8/8 closed-loop MuJoCo balancing & impulse-recovery SiL |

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

# Run the full pytest suite (31 tests: Stages 1–6, HITL gates, iteration engine, Viser smoke)
uv run pytest -v

# Static quality checks
uv run ruff check factory cloud infra products tests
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

Replace `cart_pole_v01` with `pan_tilt_v01` (or your own product ID):

```bash
docker compose -f infra/docker/docker-compose.verify.yml run --rm verify bash -c "
  set -e
  factory compile -p cart_pole_v01
  factory mcad build -p cart_pole_v01
  factory sim run -p cart_pole_v01
  factory ecad build-sch -p cart_pole_v01
  wireviz products/cart_pole_v01/ecad/harnesses/cart_pole_harness.yml \
    -o products/cart_pole_v01/artifacts/ecad/harnesses
  factory verify -p cart_pole_v01
"
```

> **Windows users:** Run Docker commands from **WSL2 (Ubuntu)** with Docker Desktop's WSL2 integration enabled so volume mounts and file permissions match Linux CI.

---

## Interactive Workflows You Can Run Locally

### 1. Launch the Live Interactive 3D Digital Twin (`Viser`)

Runs the real compiled C11 controller (`lib<product>_core`) closed-loop against the real MuJoCo physics plant and streams the articulated 3D CAD assembly directly to your browser:

```bash
# Self-balancing inverted pendulum (try dragging the Cart Target slider & clicking "Apply Pendulum Push")
uv run factory twin run -p cart_pole_v01

# 2-DOF pan-tilt gimbal (optionally record native Protobuf telemetry for Lichtblick/Foxglove)
uv run factory twin run -p pan_tilt_v01 --record-mcap /tmp/pan_tilt_session.mcap
```

Open **http://127.0.0.1:8080** in any browser (pass `--port 8081` if `8080` is busy). Use the right-hand sidebar to command setpoints, run automated trajectories, and inject Stage 6 hardware faults (E-Stop, overcurrent jam, encoder SPI dropout, 24 V brownout, CAN heartbeat loss).

### 2. Iterate on Specifications & Human Input (`factory diff` / `factory iterate`)

Edit any parameter in `products/<product_id>/spec/icd.yaml` (for example, changing `payload_profile.nominal_mass_kg` or power rail limits), then preview impact and cascade changes automatically:

```bash
# Preview changed ICD fields, impacted stages (1–6), and triggered HITL governance gates
uv run factory diff -p cart_pole_v01

# Cascade impacted stages, display Before/After KPI deltas, and append to spec/iterations.yaml
uv run factory iterate -p cart_pole_v01 \
  --author "Your Name" \
  --note "Increase tip payload mass to 0.22 kg per sensor upgrade"
```

If an edit modifies high-current power rails, drivers, or pin assignments, `factory iterate` automatically blocks until explicit human sign-off is provided via `--approve-gate commit_pcb_layout_for_high_current_or_rf_nets`.

### 3. Scaffold a Brand-New Product Workspace

```bash
uv run factory init my_slider_v01 --topology prismatic_1dof
# Or 2-DOF revolute starter:
uv run factory init my_gimbal_v01 --topology revolute_2dof
```

This creates a Stage-1-valid workspace under `products/<new_id>/` with canonical SI units, `spec/icd.yaml`, `spec/requirements.yaml`, `spec/contracts/telemetry.proto`, `spec/iterations.yaml`, and compiled C headers & CAD parameters.

### 4. Run the Cloud Telemetry & Command API (`FastAPI` + SQLite/Postgres)

```bash
# Defaults to sqlite:///./cloud_twin.db; override with FACTORY_CLOUD_DB_URL for Postgres/TimescaleDB
uv run uvicorn cloud.app.main:app --host 127.0.0.1 --port 8000 --reload
```

Interactive OpenAPI docs are available at **http://127.0.0.1:8000/docs** (`/api/v1/telemetry/protobuf`, `/api/v1/command`, `/ws/telemetry`, `/ws/control`).

### 5. Generate Breadboard & Bench Prototyping Wiring Guides (No Custom PCB Required)

To test electronics on a solderless breadboard + off-the-shelf breakout modules before fabricating a custom PCB, generate the ICD-synced Markdown wiring guide and visual WireViz breakout diagram:

```bash
uv run factory ecad build-breadboard -p cart_pole_v01 --open
uv run factory ecad build-breadboard -p pan_tilt_v01 --open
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
- `infra/mcp/build123d_mcp.py` — inspect ICD parameters, `mass_properties.json`, STEP validity/bounding boxes, and pairwise interferences.
- `infra/mcp/kicad_mcp.py` — strictly read-only inspection of electrical contracts and live KiCad 9 IPC sessions.

Copy [infra/mcp/mcp.example.json](infra/mcp/mcp.example.json) into your AI client's MCP configuration and replace `/ABS/PATH/TO/invisible-factory` with the absolute path to your local clone.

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
│   ├── pan_tilt_v01/           # Self-contained product workspace (spec/, mcad/, ecad/, firmware/, evals/, artifacts/)
│   └── cart_pole_v01/          # Second pilot product workspace (inverted pendulum on linear slider)
├── cloud/
│   ├── app/                    # FastAPI + SQLAlchemy telemetry ingestion & outbound CommandFrame API
│   └── twin/                   # Generic Viser 3D digital twin & Lichtblick/Foxglove `.mcap` recorder
├── infra/
│   ├── docker/                 # `Dockerfile.verify`, `docker-compose.verify.yml`, `smoke_verify.py`
│   └── mcp/                    # Scoped Authoring Plane FastMCP servers (`build123d_mcp.py`, `kicad_mcp.py`)
├── tests/                      # Multi-product verification, negative fault-injection (R-03), MCP, and iteration tests
├── context/                    # Authoritative `factory-spec.yaml` and Phase 0–3 decision checkpoints
└── docs/learning/              # Deep-dive engineering curriculum (Polish) for Principal Hardware/Systems review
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
| `Address already in use` on port `8080` (`factory twin run`) | Pass another port: `uv run factory twin run -p cart_pole_v01 --port 8081`. |
| `uv run` tries to access PyPI when offline | Pass `uv run --offline --no-sync ...` once dependencies have been synced. |

---

## Key Documents

- [Factory Specification](context/foundation/factory-spec.yaml) — Authoritative baseline specification (`ProductFactorySpec`).
- [Phase 0 Triage & Architecture Readiness](context/phase0/phase_0_triage_architecture_readiness.md) — Locked `D-01`–`D-06` and risk register (`R-01`–`R-10`).
- [Phase 0 Infrastructure & Tech Stack](context/phase0/phase_0_infrastructure_tech_stack.md) — Locked `INF-01`–`INF-08`, Docker CI blueprint, and MCP contracts.
- [Phase 1 Vertical Slice Plan](context/phase1/phase_1_vertical_slice_plan.md) — `pan_tilt_v01` Stages 1–6 completion record.
- [Phase 2 Hardware Bring-Up & Twin Plan](context/phase2/phase_2_hardware_bringup_plan.md) — `Viser` + `Lichtblick` `.mcap`, real `kicad-cli` ERC, C↔Python proto3, HIL & calibration.
- [Phase 3 Multi-Product & Iteration Plan](context/phase3/phase_3_multi_product_iteration_plan.md) — `products/<id>/` layout, `cart_pole_v01`, `factory iterate`, and `factory init`.
- [Phase 4 Refactor & Architecture Refinement Plan](context/phase4/phase_4_refactor_and_architecture_refinement_plan.md) — Plugin seams (`P4-D01`–`P4-D06`), brownfield CAD ingestion, and `halo_lamp_v01`.
- [Modular Plugin & Brownfield CAD RFC](docs/architecture/phase3-plugin-assessment.md) — Phase 3 coupling audit, plugin triage, and brownfield architecture design.
- [New Product Onboarding Flow](docs/architecture/new-product-flow.md) — End-to-end visual flow for Greenfield and Brownfield products (`v0.4`).
- [Agent Governance Rules](GEMINI.md) — Local repository context hierarchy and HITL guardrails.
- [Engineering Learning Guide](docs/learning/README.md) — End-to-end technical deep dive into the codebase (PL).
