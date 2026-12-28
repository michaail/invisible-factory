# Invisible Factory

A **Cyber-Physical Product Factory** (`cpf.factory/v0.1`) that drives mechanical CAD, electronics/harnesses, rigid-body simulation/FEA, embedded firmware, cloud telemetry, and SiL/HIL verification from a single Interface Control Document (`spec/icd.yaml`).

## Status

Currently in **Phase 0 (Architecture & Infrastructure Readiness)**:
- Core architectural decisions (`D-01`–`D-06`), risk mitigations (`R-01`–`R-10`), and the `v0.1` pilot product baseline (**`pan_tilt_v01`** — a 2-DOF motorized desktop camera/sensor pan-tilt gimbal) are locked.
- Infrastructure and tech stack decisions (`INF-01`–`INF-08`) are locked; monorepo scaffolding, headless verification container, authoring MCP smoke tests, and `spec/icd.yaml` v0.1 are next.

## Core Principles

- **Single Source of Truth:** `spec/icd.yaml` drives codegen, CAD parameters, ECAD pinout/derating checks, simulation models, and firmware/cloud contracts.
- **Canonical SI Units:** `mm`, `kg`, `deg`, `Nm`, `N`, `V`, `A`, `Hz`.
- **Two Execution Planes:**
  - **Authoring Plane:** Local workstation with scoped, read-only-by-default MCP tools (`build123d`, `KiCad 9.x` IPC).
  - **Verification Plane:** Deterministic, headless Linux CI container validating Git/Git-LFS neutral artifacts across a 6-stage pipeline.
- **Human-in-the-Loop Governance:** Explicit human sign-off is required for live CAD/ECAD mutations, high-current/RF PCB layout, waiving ERC/DRC/FEA warnings, unverified HIL motion, and manufacturing releases.

## v0.1 Tech Stack

- **Workspace & CLI:** `uv` (`Python 3.12`), `Typer`, `Pydantic v2`, `Jinja2`, `Protobuf` / `nanopb`
- **MCAD:** `build123d` (master code-CAD; `STEP`/`STL` via Git-LFS)
- **Simulation & FEA:** `MuJoCo` (MJCF kinematics/dynamics & SiL), `Gmsh` + `CalculiX` (linear static FEA)
- **ECAD & Harnesses:** `KiCad 9.x` (`kicad-cli` in CI, `kipy` IPC locally), `WireViz`
- **Firmware & Cloud:** `ESP32-S3` (`PlatformIO` ESP-IDF + native host HAL build), `FastAPI` + `SQLite`
- **Eval & CI:** `pytest` (SiL + local HIL bench CLI), Docker (`linux/amd64`), GitHub Actions

## Key Documents

- [Factory Specification](context/foundation/factory-spec.yaml) — Authoritative baseline specification (`ProductFactorySpec`).
- [Phase 0 Triage & Architecture Readiness](context/phase0/phase_0_triage_architecture_readiness.md) — Locked `D-01`–`D-06`, risk register (`R-01`–`R-10`), and `pan_tilt_v01` pilot baseline.
- [Phase 0 Infrastructure & Tech Stack](context/phase0/phase_0_infrastructure_tech_stack.md) — Locked `INF-01`–`INF-08`, monorepo layout, Docker CI blueprint, and MCP contracts.
- [Agent Rules](GEMINI.md) — Local repository context hierarchy and governance guardrails.
