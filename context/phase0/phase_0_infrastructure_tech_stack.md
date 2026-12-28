# Phase 0 Infrastructure & Tech Stack Blueprint

**Document Purpose:** Lock the concrete repository architecture, Python/C++ toolchain, Verification Plane headless CI container design, Authoring Plane MCP stack, and local workstation setup needed to satisfy Phase 0 Exit Criteria #3–#5 and support the `v0.1` vertical slice (`pan_tilt_v01`).  
**Companion Checkpoint:** [phase_0_triage_architecture_readiness.md](./phase_0_triage_architecture_readiness.md) (locked `D-01`–`D-06`, `R-01`–`R-10`, `pan_tilt_v01` pilot baseline, `SC-01`–`SC-04`).  
**Authoritative Spec Reference:** `context/foundation/factory-spec.yaml` (`apiVersion: cpf.factory/v0.1`).  
**Explicitly Out of Scope (v0.1):** Multi-repo federation, self-hosted HIL CI runners (deferred per `D-06`), cloud Kubernetes/managed DB orchestration, custom CAD kernels, CFD, and nonlinear/fatigue FEA.  
**Checkpoint Status:** Decisions `INF-01`–`INF-08` **Locked** (2026-12-28). Ready for scaffolding and Exit Criteria #3–#5 bring-up.

---

## 1. Infrastructure & Tech Stack Decision Log

All eight infrastructure and tech-stack decisions are locked and traced to `context/foundation/factory-spec.yaml`.

| ID | Decision Area | Options | Recommendation for v0.1 | Status | Owner / Decision |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **INF-01** | **Monorepo Layout & Python Packaging**<br>*(Ref: `invariants.source_control`, `pipeline[1..6]`)* | A) Single `uv` monorepo (`Python 3.12`, single `uv.lock`)<br>B) Per-domain Python venvs<br>C) Multi-repo split | **Option A** for unified dependency resolution across `factory/`, `mcad/`, `cloud/`, and `evals/`. | `[x] Locked` | **User — Option A:** Single `uv` workspace monorepo (`Python 3.12`, single `uv.lock`) using `factory-spec.yaml` top-level directory contracts. |
| **INF-02** | **ICD Compiler, Contracts & CLI Stack**<br>*(Ref: `icd_contract`, `pipeline[1_spec_and_contract_compile]`)* | A) `Pydantic v2` + `Jinja2` + `Protobuf/nanopb` + `Typer`<br>B) `Pydantic v2` + `Jinja2` + JSON/CBOR<br>C) Raw JSON Schema + `Click` + `Protobuf/nanopb` | **Option A** to enforce strict schema validation and zero-heap wire compatibility (`telemetry_pb2.py` <-> `ESP32-S3`). | `[x] Locked` | **User — Option A:** `Pydantic v2` (ICD validation + JSON Schema export), `Jinja2` (C headers `icd_pins.h`/`icd_limits.h`), `Protobuf` + `nanopb` (`spec/contracts/*.proto` -> C & `telemetry_pb2.py`), and `Typer` (`factory` CLI). |
| **INF-03** | **Firmware Build & Native SiL Bridge**<br>*(Ref: `adapters.software_and_eval`, `D-04`, `D-05`)* | A) `PlatformIO` (`env:esp32s3` ESP-IDF + `env:native` shared lib for `MuJoCo`)<br>B) Pure ESP-IDF CMake + separate CMake host build<br>C) `PlatformIO` Arduino/SimpleFOC + separate CMake host | **Option A** for single-file cross/native build management and clean HAL isolation. | `[x] Locked` | **User — Option A:** `PlatformIO` (`platformio.ini`) with `env:esp32s3` (ESP-IDF framework) for Stage 5 cross-compile and `env:native` compiling `firmware/src` + mock HAL into a host shared library loaded by `MuJoCo`/`pytest` via `ctypes`/`cffi`. |
| **INF-04** | **Git Host & Verification CI Platform**<br>*(Ref: `invariants.execution_planes.verification_plane`)* | A) GitHub + GitHub Actions (Git-LFS + Linux runners + local Docker parity)<br>B) Local-first Docker CI only<br>C) GitLab + GitLab CI | **Option A** for native Git-LFS, GHCR container caching, and standard PR merge gates. | `[x] Locked` | **User — Option A:** GitHub + GitHub Actions with Git-LFS and GHCR-cached Verification Plane Docker images, mirrored 1-to-1 by local Docker runs. |
| **INF-05** | **Verification Plane Container Architecture**<br>*(Ref: `invariants.execution_planes`, `R-01`, Exit Criterion #4)* | A) Single multi-stage `Dockerfile.verify` (`linux/amd64` GHCR-cached, named targets + `verify-all`)<br>B) Split per-domain Dockerfiles<br>C) Native multi-arch (`arm64` + `amd64`) from day one | **Option A** for bit-identical parity between Apple Silicon local Docker (Rosetta 2) and GitHub Actions `ubuntu-latest`. | `[x] Locked` | **User — Option A:** Single multi-stage `infra/docker/Dockerfile.verify` (`linux/amd64`, GHCR-cached) with composable targets (`base`, `mcad-sim`, `ecad`, `firmware`, `verify-all`). |
| **INF-06** | **Authoring Plane MCP Stack**<br>*(Ref: `adapters.mcad[build123d]`, `adapters.ecad[kicad]`, `R-04`, `R-07`)* | A) Repo-owned thin Python `FastMCP` servers (`build123d_mcp.py`, `kicad_mcp.py` via `kipy`)<br>B) Hybrid repo-owned `build123d` + community KiCad MCP<br>C) Third-party MCPs for both | **Option A** for strict `<= 40` tool scoping, read-only default enforcement, and guaranteed SI unit normalization. | `[x] Locked` | **User — Option A:** Repo-owned thin `FastMCP` (`stdio`) servers under `infra/mcp/` (`build123d_mcp.py` + `kicad_mcp.py` wrapping official `kicad-python`/`kipy`), read-only by default and strictly `<= 40` tools per role. |
| **INF-07** | **Cloud Digital-Twin Storage & Transport**<br>*(Ref: `D-04b`, `pipeline[5_software_factory_build]`)* | A) `FastAPI` + HTTP/WebSocket Protobuf ingest + `SQLite` (`SQLAlchemy` Postgres/TimescaleDB-ready)<br>B) `FastAPI` + Mosquitto MQTT + Postgres/TimescaleDB<br>C) Stateless `FastAPI` + JSONL/Parquet logs | **Option A** to keep CI zero-external-service while preserving clean migration to TimescaleDB. | `[x] Locked` | **User — Option A:** `FastAPI` + HTTP/WebSocket Protobuf ingestion (`telemetry_pb2.py`) backed by `SQLite` in local/CI via `SQLAlchemy` models structured for future Postgres/TimescaleDB deployment. |
| **INF-08** | **Local Workstation Prerequisites (macOS `arm64`)**<br>*(Ref: `invariants.execution_planes.authoring_plane`, Exit Criterion #3)* | A) Install `git-lfs` + `KiCad 9.x` on macOS; run Verification tools via Docker + `uv`<br>B) Minimal macOS (`git-lfs` + `uv` + Docker only)<br>C) Full native macOS toolchain | **Option A** to enable local KiCad IPC MCP smoke tests without bloating macOS with Linux CI binaries. | `[x] Locked` | **User — Option A:** Install `git-lfs` and `KiCad 9.x` natively on macOS (alongside existing `Docker.app`, `uv 0.13.9`, `git`, `Node v26`); execute headless Verification Plane gates via Docker + `uv`. |

---

## 2. Locked Technology Stack Matrix

| Layer / Pipeline Stage | Plane(s) | Locked Tools & Libraries | Primary Outputs / Contracts |
| :--- | :--- | :--- | :--- |
| **Workspace & CLI** | Both | `uv` (`Python 3.12`), `Typer`, `Rich`, `Ruff`, `mypy` | `pyproject.toml`, `uv.lock`, `factory` CLI |
| **Stage 1: Spec & Contract Compile** | Both | `Pydantic v2`, `PyYAML`, `jsonschema`, `Jinja2`, `protobuf`, `nanopb` | `firmware/generated/icd_pins.h`, `icd_limits.h`, `cloud/generated/telemetry_pb2.py`, `artifacts/params/icd_params.json` |
| **Stage 2: MCAD Sync & Geometry** | Both | `build123d` (`cadquery-ocp`), `trimesh`, `numpy`, `git-lfs` | `artifacts/mcad/*.step`, `COL_*.stl`, `mass_properties.json` (with `JNT_*` frames & SHA-256 stamps) |
| **Stage 3: Kinematics, Dynamics & FEA** | Verification | `mujoco` (`OSMesa`/`EGL`), `scipy`, `gmsh`, `calculix-ccx` | `artifacts/sim/robot.mjcf`, `artifacts/sim/actuator_sizing.json`, `artifacts/fea/*.inp` & stress report |
| **Stage 4: ECAD & Harnesses** | Authoring (`KiCad.app` + `kipy`) / Verification (`kicad-cli`) | `KiCad 9.x` (`kicad-cli`, `kicad-python`), `WireViz`, `Graphviz`, Python semantic verifier | `artifacts/ecad/netlist.xml`, `bom.csv`, `pcb.step`, `artifacts/ecad/harnesses/*.svg` & `*_bom.tsv` |
| **Stage 5: Software Factory Build** | Verification | `PlatformIO` (`env:esp32s3` ESP-IDF + `env:native` `gcc`/`g++`), `cppcheck`, `FastAPI`, `SQLAlchemy`, `SQLite` | `artifacts/firmware/app.elf`, `libpan_tilt_core.so`, cloud container/service & contract tests |
| **Stage 6: SiL & HIL Eval Suite** | Verification (SiL) / Local Lab Bench (HIL) | `pytest`, `ctypes`/`cffi` HAL bridge, `MuJoCo`, `python-can`, `pyserial`, `esptool` | Nominal/fault SiL reports, HIL release-tag bench logs, requirements traceability matrix |
| **Authoring MCP Layer** | Authoring | `mcp` (`FastMCP`, `stdio` transport) in `infra/mcp/` | `build123d_mcp.py` (`<= 12` tools), `kicad_mcp.py` (`<= 15` tools, read-only default) |
| **CI / Container Infrastructure** | Verification | `Docker` (`infra/docker/Dockerfile.verify`, `linux/amd64`), `GitHub Actions`, `GHCR` | Deterministic headless verification image + `.github/workflows/verify.yml` |

---

## 3. Canonical Monorepo Directory Blueprint & Git-LFS Policy

Directory paths map directly to `context/foundation/factory-spec.yaml` inputs and outputs:

```text
physical-factory/
├── .gitattributes                   # Git-LFS rules for *.step, *.stl, *.glb, *.bin
├── .github/workflows/
│   ├── verify.yml                   # Stages 1-6 deterministic headless verification gates
│   └── build-verify-image.yml       # Builds & caches infra/docker/Dockerfile.verify to GHCR
├── pyproject.toml                   # Single uv Python 3.12 workspace + `factory` CLI entrypoint
├── uv.lock                          # Locked deterministic Python graph
├── context/                         # Authoritative factory-spec.yaml & phase<N>/ checkpoints
├── spec/
│   ├── icd.yaml                     # Canonical product SSOT (pan_tilt_v01)
│   ├── requirements.yaml            # Verification KPIs & traceability targets
│   ├── contracts/
│   │   └── telemetry.proto          # Wire contract for ESP32-S3 (nanopb) <-> FastAPI (pb2)
│   └── schemas/
│       └── icd.schema.json          # Exported JSON Schema from Pydantic v2 ICD model
├── factory/                         # Orchestrator CLI & Stage 1-6 deterministic tooling
│   ├── cli.py                       # `factory compile|verify|mcad|sim|ecad|eval`
│   ├── icd/                         # Pydantic v2 models, pin/bus conflict checker, codegen
│   ├── mcad_checks/                 # Watertightness, inertia/JNT_* export, drift check
│   ├── sim/                         # CAD-to-MJCF compiler, inverse dynamics, CalculiX runner
│   └── ecad_checks/                 # Netlist-to-ICD diff & V/I/P BOM derating checker
├── mcad/
│   ├── pan_tilt/                    # Parametric build123d parts & assembly scripts (master)
│   └── vendor/                      # Read-only COTS STEP files (BLDC motors, bearings, fasteners)
├── ecad/
│   ├── kicad/                       # KiCad 9.x project (.kicad_pro, .kicad_sch, .kicad_pcb)
│   └── harnesses/                   # WireViz YAML definitions (pan/tilt encoder & motor looms)
├── firmware/
│   ├── platformio.ini               # env:esp32s3 (ESP-IDF) + env:native (host shared lib)
│   ├── src/                         # Portable C/C++ FOC/PID, safety interlocks, nanopb codec
│   ├── hal/                         # Strict HAL boundary (esp32s3/ vs. host_mock/)
│   └── generated/                   # Stage 1 outputs: icd_pins.h, icd_limits.h, telemetry.pb.h
├── cloud/
│   ├── app/                         # FastAPI HTTP/WebSocket Protobuf ingestion + SQLite twin
│   └── generated/                   # Stage 1 outputs: telemetry_pb2.py
├── evals/
│   ├── sil/                         # MuJoCo + native HAL pytest nominal & fault-injection suites
│   └── hil/                         # Local bench pytest suite (`factory eval --hil`)
├── artifacts/                       # Neutral CI-verified interchange bundles (Git-LFS for binaries)
│   ├── params/                      # icd_params.json
│   ├── mcad/                        # *.step, COL_*.stl, mass_properties.json
│   ├── ecad/                        # netlist.xml, bom.csv, pcb.step, harnesses/*.svg
│   ├── sim/                         # robot.mjcf, actuator_sizing.json
│   ├── fea/                         # *.inp, stress_summary.json
│   └── firmware/                    # app.elf (CI artifact)
└── infra/
    ├── docker/
    │   ├── Dockerfile.verify        # Multi-stage headless Verification Plane image
    │   └── docker-compose.verify.yml
    └── mcp/
        ├── build123d_mcp.py         # Scoped stdio FastMCP server (<= 12 tools, SI units)
        ├── kicad_mcp.py             # Scoped stdio FastMCP server via kipy (read-only default)
        └── mcp.example.json         # Client registration snippet for Antigravity / MCP hosts
```

### Git-LFS Tracking Rules (`.gitattributes`)
- Track binary geometry and large snapshots in Git-LFS: `artifacts/mcad/*.step`, `artifacts/mcad/*.stl`, `artifacts/ecad/*.step`, `mcad/vendor/*.step`, `*.glb`, `*.bin`.
- Keep all text-diffable SSOT and neutral metadata in standard Git: `spec/**/*.yaml`, `*.proto`, `*.json`, `*.kicad_sch`, `*.kicad_pcb`, `netlist.xml`, `bom.csv`, `*.mjcf`, `*.yml`.

---

## 4. Verification Container & Authoring MCP Design Contracts

### A. Multi-Stage Headless Container (`infra/docker/Dockerfile.verify`, `linux/amd64`)
1. **`base`**: Ubuntu 24.04 (or Debian Bookworm) + `uv` + `Python 3.12` + `git` + `git-lfs` + `graphviz` + `protoc` + `build-essential` + `cmake` + `cppcheck`.
2. **`ecad`**: Adds headless `kicad-cli` (`9.x`) + `WireViz` (zero desktop display server; runs `sch erc`, `pcb drc`, netlist/BOM/STEP exports).
3. **`mcad-sim`**: Adds `build123d` (`cadquery-ocp`), `mujoco` (+ `libosmesa6` / `libgl1` for headless rendering), `gmsh`, `calculix-ccx`, `pytest`, and workspace Python dependencies via `uv sync --frozen`.
4. **`firmware`**: Adds `PlatformIO` CLI with pre-cached `espressif32` platform & `xtensa-esp-elf` toolchain layers so Stage 5 runs offline and deterministically in CI.
5. **`verify-all`** *(default Phase 0 Exit Criterion #4 target)*: Unified image combining `ecad` + `mcad-sim` + `firmware` + `factory` CLI for a single-command hello-world smoke test and full local/CI pipeline parity.

### B. Scoped Authoring Plane MCP Servers (`infra/mcp/`, `R-04` / `R-07`)
- **`build123d_mcp.py` (`stdio`, target ~8–10 tools, `<= 40` cap):**
  - Read/inspect/build tools operating strictly on `mcad/` and `artifacts/mcad/` in canonical `mm`, `kg`, `deg`: `list_mcad_modules`, `build_and_export_assembly`, `inspect_mass_properties`, `list_joint_frames`, `check_solid_interference`, `measure_clearance`, `render_orthographic_views`, `verify_watertightness`.
- **`kicad_mcp.py` (`stdio`, target ~10–12 tools, `<= 40` cap, `default_mode: read_only`):**
  - Connects over official KiCad 9+ IPC socket (`kicad-python` / `kipy`) on the local workstation: `ping_kicad_session`, `get_board_metadata`, `list_footprints`, `list_nets`, `inspect_symbol_ratings`, `get_board_outline_mm`, `check_keepout_zones`, `diff_netlist_against_icd`, `check_bom_derating`.
  - Write/mutation tools are **unmounted by default** (`KICAD_MCP_ALLOW_WRITES=false`) and require explicit human approval per `governance.agent_autonomy.requires_explicit_human_approval`.

---

## 5. Infrastructure Risks & Safeguards

- [x] **INF-R01: Apple Silicon (`arm64`) Local Host vs. `linux/amd64` CI Parity**
  - **Symptom:** Native `arm64` Linux builds can diverge on `KiCad 9` packages, `cadquery-ocp` wheels, or `xtensa-esp-elf` binaries compared to GitHub Actions `ubuntu-latest` (`amd64`).
  - **Mitigation:** Standardize `Dockerfile.verify` on `linux/amd64`, run locally via `Docker.app` Rosetta 2 emulation, and cache layers in GHCR so local runs avoid slow rebuilds.
  - **Verification:** Confirm `docker build --platform linux/amd64` and `factory verify --hello-world` pass on macOS `arm64` and GitHub Actions.

- [x] **INF-R02: KiCad 9.x IPC API Socket Readiness on macOS**
  - **Symptom:** `kicad_mcp.py` cannot connect unless `KiCad 9.x` is installed, running, and IPC API server is enabled in KiCad Preferences.
  - **Mitigation:** Provide an explicit `ping_kicad_session` healthcheck tool with actionable setup diagnostics; keep Verification Plane (`kicad-cli` in Docker) completely decoupled from desktop KiCad.
  - **Verification:** Phase 0 Exit Criterion #3 read-only smoke test against local `KiCad 9.x`.

- [x] **INF-R03: Flaky Network Toolchain Downloads in Stage 5 CI**
  - **Symptom:** `PlatformIO` downloading `espressif32` SDK/compilers on every CI run causes multi-minute latency and intermittent timeouts.
  - **Mitigation:** Pre-warm `PlatformIO` `espressif32` packages during Docker `firmware` stage build (`PLATFORMIO_CORE_DIR=/opt/platformio`).
  - **Verification:** Run `pio run -e esp32s3` inside the container with `--network=none` during smoke verification.

---

## 6. Phase 0 Implementation Checklist (Closing Exit Criteria #3–#5)

1. `[x]` **Initialize Monorepo & Git-LFS:** Add `.gitignore`, `.gitattributes` (Git-LFS), `pyproject.toml` (`uv` Python 3.12 workspace), directory skeleton, and `factory` CLI scaffold (`INF-01`, `INF-02`).
2. `[x]` **Author `spec/icd.yaml` v0.1 & Schema Compiler (Exit Criterion #5):** Commit `pan_tilt_v01` `spec/icd.yaml` (all 6 `icd_contract.required_sections`), `spec/requirements.yaml`, `spec/contracts/telemetry.proto`, Pydantic v2 validator, and Stage 1 smoke check.
3. `[x]` **Build & Smoke-Test Headless Verification Container (Exit Criterion #4):** `infra/docker/Dockerfile.verify` (`verify-all`, `linux/amd64`) built cleanly and passed all 7 checks in `infra/docker/smoke_verify.py` (`Stage 1/pytest`, `build123d`, `MuJoCo 4.2.0`, `kicad-cli 9.0.9`, `WireViz+Graphviz`, `CalculiX 2.21 + Gmsh 5.0.0`, `PlatformIO 6.2.0 + gcc 13.3`).
4. `[ ]` **Install Local Workstation Prerequisites & Smoke-Test Authoring MCPs (Exit Criterion #3):** Scoped read-only `infra/mcp/build123d_mcp.py` (6 tools) and `infra/mcp/kicad_mcp.py` (7 tools) plus `infra/mcp/mcp.example.json` are implemented and pass `pytest` governance tests (`<= 40` tools, zero write tools); live desktop smoke test pending installing `git-lfs` and `KiCad 9.x` on macOS.
5. `[x]` **Wire GitHub Actions Skeleton (`INF-04`):** Added `.github/workflows/verify.yml` and `.github/workflows/build-verify-image.yml` mirroring local Docker verification.
