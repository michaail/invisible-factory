# Phase 1 Plan: `pan_tilt_v01` Vertical Slice (`v0.1`)

**Document Purpose:** Execute the complete end-to-end `v0.1` vertical slice for the `pan_tilt_v01` 2-DOF motorized desktop camera/sensor pan-tilt gimbal across Stages 2–6 of `context/foundation/factory-spec.yaml`.  
**Predecessor Checkpoint:** [context/phase0/phase_0_triage_architecture_readiness.md](../phase0/phase_0_triage_architecture_readiness.md) & [context/phase0/phase_0_infrastructure_tech_stack.md](../phase0/phase_0_infrastructure_tech_stack.md) (Phase 0 Go/No-Go satisfied; live desktop `KiCad 9.x` IPC smoke test deferred to Stage 4 ECAD authoring).  
**Target Scope:** `Stage 2 MCAD (build123d)` + `Stage 3 Kinematics/Dynamics (MuJoCo) & Linear FEA (Gmsh/CalculiX)` + `Stage 4 Harnesses (WireViz) & KiCad/Semantic Derating` + `Stage 5 Firmware (ESP32-S3/Native HAL) & Cloud (FastAPI)` + `Stage 6 Closed-Loop SiL Evals & CI`.  
**Explicitly Out of Scope (Phase 1 — Deferred to Phase 2+):** Physical bench PCB fabrication & HIL execution (`D-06`), instruction-level Xtensa/Renode MCU emulation (`R-10`), HIL-driven sim-to-real friction calibration (`R-09`), and TimescaleDB cloud deployment.

---

## 1. Phase 1 Workstream Tracker

| Workstream | Pipeline Stage (`factory-spec.yaml`) | Deliverables | Status |
| :--- | :--- | :--- | :--- |
| **WS-1: Parametric 3D MCAD & Drift Gate** | `2_mcad_sync_and_geometry_check` | `mcad/pan_tilt/` (`base_housing`, `pan_yoke`, `tilt_bracket`, `payload_plate` driven by `icd_params.json`), Git-LFS `artifacts/mcad/*.step` & `COL_*.stl`, SHA-stamped `mass_properties.json` (`JNT_pan_z`, `JNT_tilt_y`), `factory verify --stage 2`, CAD Viewport visual inspection | `[x] Complete` |
| **WS-2: Kinematics, Dynamics & Linear FEA** | `3_kinematics_dynamics_and_fea` | `factory/sim/` (`CAD -> MJCF` compiler → `artifacts/sim/robot.mjcf`), 121-point reachability & self-collision check, inverse dynamics → `artifacts/sim/actuator_sizing.json`, `Gmsh` + `CalculiX` stall-torque bracket FEA (`SF >= 2.0`), `factory verify --stage 3` | `[x] Complete` |
| **WS-3: WireViz Harnesses & Semantic ECAD** | `4_ecad_and_harness_verification` | `ecad/harnesses/*.yml` → `artifacts/ecad/harnesses/*.svg` & `*_bom.tsv`, `factory/ecad_checks/` (`kicad-cli` DRC + `pcb.step` export + 29/29 netlist-to-ICD diff + BOM `V/I/P` derating + `R-03` negative tests), `ecad/kicad/` mechanical outline *(human-led power/RF PCB layout preserved per `R-07`)* | `[x] Complete` |
| **WS-4: Firmware Core & Cloud Twin** | `5_software_factory_build` | HAL-isolated `firmware/src/` + `hal/host_mock/` + `hal/esp32s3/` (`gcc -Werror`, `cppcheck`, `libpan_tilt_core.so`), `cloud/app/` (`FastAPI` + `SQLite` Protobuf ingest), firmware ↔ cloud contract tests, `factory verify --stage 5` | `[x] Complete` |
| **WS-5: Closed-Loop MuJoCo SiL & CI** | `6_sil_and_hil_eval_suite` | `evals/sil/` (`ctypes` native C HAL linked to `robot.mjcf`), 3 nominal + 5 fault-injection tests (`+20%` payload & `+20%` friction/damping randomization), `artifacts/sim/traceability_report.json`, Stages 1–6 wired in `.github/workflows/verify.yml` | `[x] Complete` |

---

## 2. Active Phase 1 Engineering Decisions & Guardrails

- **P1-01 (Structural Material Baseline for Mass & Linear FEA):** Structural parts (`base_housing`, `pan_yoke`, `tilt_bracket`, `payload_plate`) use **6061-T6 Aluminum** ($\rho = 2700\text{ kg/m}^3$, $E = 68.9\text{ GPa}$, $\nu = 0.33$, $\sigma_y = 276\text{ MPa}$) for load-bearing yoke/tilt brackets and **PETG / Glass-Filled Nylon** ($\rho = 1270\text{ kg/m}^3$) for the RF-transparent `base_housing` (protecting the `ESP32-S3` 2.4 GHz antenna keep-out zone `pcb_rf_antenna_keepout` in `spec/icd.yaml`), keeping dry unit mass well under `1.20 kg` while ensuring bracket FEA safety factor `>= 2.0`.
- **P1-02 (Physical Completeness):** Every `build123d` part models real wall thicknesses (`4.0 mm` base, `5.0 mm` yoke, `4.0 mm` tilt bracket from `icd_params.json`), M4/M3 fastener holes, internal controller PCB standoffs (`70x70 mm` bay), pan hollow-shaft harness routing channel (`24x24 mm` clearance), motor mounting bosses, and non-overlapping static clearances verified in Stage 2.
- **P1-03 (HITL & Governance):** No live KiCad writes, power/RF PCB layout commits, FEA/ERC/DRC waivers, or physical HIL motion occur without explicit human sign-off (`context/foundation/factory-spec.yaml`).

---

## 3. Phase 1 Exit Criteria (Go / No-Go Gate)

Phase 1 (`v0.1`) is complete when:
1. `[x]` `factory verify` passes Stages 1–6 deterministically inside `infra/docker/Dockerfile.verify` and GitHub Actions.
2. `[x]` `pan_tilt_v01` 3D assembly (`artifacts/mcad/pan_tilt_assembly.step`) is watertight, total dry mass `0.735 kg <= 1.20 kg`, 0 static interferences (including `artifacts/ecad/pcb.step` inside `base_housing`), visually inspected in the CAD Viewport & MuJoCo render, and passes CalculiX linear static FEA (`SF = 197.45 >= 2.0`).
3. `[x]` Stage 4 semantic ECAD checks pass on `pan_tilt_v01` (29/29 ICD pins, 0 derating violations, WireViz ampacity OK, `kicad-cli` DRC 0 errors) and are proven in `tests/test_stage4_ecad.py` to fail on an intentionally swapped pin or under-rated `24 V` component (`R-03`).
4. `[x]` Stage 6 closed-loop MuJoCo SiL passes all 3 nominal trajectories (`<= 600 ms` settling, `<= 5%` overshoot, `<= 0.25 deg` steady-state error) and all 5 fault-injection interlocks within contracted response deadlines (`artifacts/sim/traceability_report.json`).
