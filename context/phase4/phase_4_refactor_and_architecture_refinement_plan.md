# Phase 4 Plan: Refactor & Architecture Refinement (`v0.4`)

**Document Purpose:** Record the architectural decisions, discovered P0/P1 technical risk register, `context/foundation/factory-spec.yaml` reconciliation items, workstream milestones, and Go/No-Go exit criteria for **Phase 4 ("Refactor & Architecture Refinement")**—decoupling the factory into minimal domain plugins (`mechatronics-motion`, `smart-lighting`, `aero-rc`) and enabling designer-first **brownfield CAD ingestion** without breaking `products/pan_tilt_v01/` or `products/cart_pole_v01/`.  
**Predecessor Checkpoint:** [`context/phase3/phase_3_multi_product_iteration_plan.md`](../phase3/phase_3_multi_product_iteration_plan.md) (`v0.3` complete & verified across `pan_tilt_v01` and `cart_pole_v01`).  
**Companion Architectural RFC:** [`docs/architecture/phase3-plugin-assessment.md`](../../docs/architecture/phase3-plugin-assessment.md) (full line-level coupling audit, plugin triage, brownfield workflow design, typed interface stubs, and PR sequence).  
**Authoritative Spec Reference:** [`context/foundation/factory-spec.yaml`](../foundation/factory-spec.yaml) (`apiVersion: cpf.factory/v0.1`).  
**Explicitly Out of Scope (Phase 4):** Custom CAD kernel development, 3D Navier-Stokes CFD / multiphase fluid simulation, nonlinear fatigue/impact FEA (`metadata.scope.excluded`), commercial EDA tool adapters (`Altium`/`Allegro`), instruction-level Xtensa/Renode co-simulation (`R-10`), and dynamic runtime MCP tool routers.  
**Checkpoint Status:** **GO — Phase 4 (`v0.4`) Complete & Verified** (2026-12-30). Decisions `P4-D01`–`P4-D06`, `factory-spec.yaml` reconciliations `P4-SC01`–`P4-SC04`, workstreams `WS-0`–`WS-5` (`PR-4.1`–`PR-4.5`), and all 3 reference products (`pan_tilt_v01`, `cart_pole_v01`, brownfield `halo_lamp_v01`) pass Stages 1–6, `41/41` pytest, `ruff`, and `mypy --strict` (60 source files).

---

## 1. Phase 4 Decision Log

*(Decisions `P4-D01`–`P4-D06` locked by user approval on 2026-12-30.)*

| ID | Decision Area | Options | Recommendation | Status | Owner / Decision |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **P4-D01** | **ICD Domain Profile & Extension Architecture**<br>*(Ref: `icd_contract.required_sections`, `pipeline[1]`)* | A) Core SI ICD envelope + typed `extensions.<domain>` validated by `DomainSpecPlugin` (allowing `degrees_of_freedom: 0` for static domains)<br>B) One monolithic union `ICDDocument` with all domain fields optional<br>C) Separate unrelated YAML schemas per domain | **Option A** — preserves `spec/icd.yaml` SSOT, SI invariants, and pin/derating checks across all domains without forcing 0-DOF lighting products to fake joints/motors. | `[x] Locked` | **User — Option A:** Core SI ICD envelope + `extensions.<domain>` validated by `DomainSpecPlugin`. |
| **P4-D02** | **Brownfield CAD Ingestion & Ownership Contract**<br>*(Ref: `adapters.mcad`, `pipeline[2].ownership_rule`, `D-01`)* | A) Quarantine designer CAD in `mcad/imported/*.step` (SHA-256 locked, read-only) + `spec/geometry_bindings.yaml` + non-destructive `mcad/derived/*.py` (`internal_insert` default; opt-in `derived_shell_modifier` with exterior Class-A zero-bleedthrough gate)<br>B) Mutate imported STEP files directly in place<br>C) Manual GUI-only packaging with no headless CI rebuild | **Option A** — extends `D-01` one-way ownership cleanly to brownfield CAD while preserving 100% headless Verification Plane determinism (`R-01`) and protecting industrial-design Class-A surfaces. | `[x] Locked` | **User — Option A:** `brownfield_assisted` immutable shell + `geometry_bindings.yaml` + non-destructive derived inserts/cutouts. |
| **P4-D03** | **Plugin Runtime & Composition Mechanism**<br>*(Ref: `INF-01`, `pipeline[1..6]`)* | A) Lightweight typed Python `Protocol` contracts (`DomainSpecPlugin`, `GeometryProvider`, `ElectricalRulePlugin`, `PhysicsBackendPlugin`, `EvalRunnerPlugin`) composed via static `DomainProfile` registry<br>B) Heavy external plugin framework (`pluggy` / dynamic metaclass loader) across all 6 stages | **Option A** — satisfies `mypy --strict`, keeps dependencies lazy per domain extra, and avoids overengineering stable core stages (`CLI`, `kicad-cli`, `WireViz`, C11 HAL compiler). | `[x] Locked` | **User — Option A:** Typed Python `Protocol` seams + declarative `DomainProfile` registry (zero external runtime). |
| **P4-D04** | **ECAD Schematic Ownership & Domain Electrical Rules**<br>*(Ref: `pipeline[4]`, `R-03`, `R-07`)* | A) Keep `kicad-cli` + `WireViz` + netlist/BOM derating in core; add `ecad_ownership_mode: generated \| human_authored` guard in `factory iterate`; extract domain calculators (`foc_actuator_power`, `led_vdrop_and_injection`, `aero_esc_bec_budget`) as `ElectricalRulePlugin`<br>B) Full abstract EDA tool plugin (`Altium`/`Allegro`/`atopile`) now | **Option A** — fixes the `factory iterate` `.kicad_sch` overwrite hazard and adds missing DC voltage-drop ($\Delta V$) checks without premature multi-EDA abstraction. | `[x] Locked` | **User — Option A:** Core `kicad-cli`/`WireViz` spine + `ecad_ownership_mode` guard + `ElectricalRulePlugin` seam. |
| **P4-D05** | **Firmware Wire Codec & SiL Plant C-ABI**<br>*(Ref: `pipeline[1]`, `pipeline[5]`, `pipeline[6]`, `P2-D02`)* | A) Replace hardcoded `pan`/`tilt` C structs with schema-driven N-channel `telemetry_wire.{h,c}` + unified vectorized C-ABI (`pf_sil_abi.h`) + shared `factory/evals/sil_harness.py`<br>B) Keep bespoke per-product ctypes structs and 630-line `sil_runner.py` scripts | **Option A** — eliminates the `pan`/`tilt` leak into `cart_pole_v01` and `cloud/app/main.py`, enables Stage 5 cloud contract tests for every product, and removes ~480 lines of duplicated SiL harness code. | `[x] Locked` | **User — Option A:** Generic N-channel wire codec + `pf_sil_abi.h` + shared `sil_harness.py`. |
| **P4-D06** | **Authoring MCP Scoping for Brownfield CAD**<br>*(Ref: `adapters.mcad`, `INF-06`, `R-04`)* | A) Extend `infra/mcp/build123d_mcp.py` -> `geometry_mcp.py` (~11 read-only tools `<= 40` cap, keeping backwards-compatible `build123d_mcp.py` entrypoint) with XCAF tree, bore/plane anchor discovery, cavity fit & wall-thickness tools<br>B) Build a dynamic MCP multiplexer server | **Option A** — directly supports interactive Tier-2 brownfield intent-to-geometry binding well within the `<= 40` read-only tool budget. | `[x] Locked` | **User — Option A:** Read-only `geometry_mcp.py` (`<= 12` tools `<= 40` cap) with `build123d_mcp.py` shim. |

---

## 2. Technical Risk & Pain-Point Triage (Discovered in Phase 3 Audit)

### P0 — Blocking Correctness & Silent-Pass Risks

- [x] **P4-R01: Silent Skip of Stage 2 MCAD–ECAD Enclosure Clearance on Non-`pan_tilt` Products** *(Ref: `pipeline[2]`)*
  - **Symptom:** `factory/mcad_checks/verify.py` checks `if pcb_step.is_file() and (Path(tmpdir) / "base_housing.step").is_file():` at fixed `(0, 0, 12.2)`. Because `cart_pole_v01` names its base `rail_base.step`, Stage 2 silently skips PCB-to-enclosure interference checking on `cart_pole_v01` (and any brownfield housing).
  - **Mitigation:** Declare `enclosure_part` and 6-DOF `MNT_controller_pcb` frame in `mass_properties.json` (`v0.2`), check `keep_in_envelope_mm` on host, and evaluate 3D boolean overlap at the resolved 6-DOF transform when `build123d` is available.
  - **Verification:** `tests/test_phase4_plugins_and_brownfield.py::test_p4_r01_pcb_cavity_overflow_caught_generically` verifies `mcad_ecad_cavity_overflow` failure on oversized PCB. *(Note: `cart_pole_v01`'s committed 70×70 mm `pcb.step` vs 52 mm rail bay should be resized in a Docker `kicad-cli` pass before enabling `enclosure_part: rail_base` on `cart_pole_v01`.)*

- [x] **P4-R02: Hardcoded `pan`/`tilt` Wire Codec & Silent Cloud Contract Test Skip** *(Ref: `pipeline[1]`, `pipeline[5]`)*
  - **Symptom:** `telemetry_wire.{h,c}.j2` hardcodes `pan` and `tilt` struct members; `factory/software_checks/verify.py` checks `hasattr(pb.TelemetryFrame, "pan")` (skipping FastAPI contract tests on `cart_pole_v01`); `cloud/app/main.py` hardcodes `pan_position_deg`/`tilt_position_deg` SQL columns.
  - **Mitigation:** Generated N-channel `wire_channel_state_t channels[]` wire structs from `spec/icd.yaml`, generalized `cloud/app/main.py` to persist `product_id` + `channels_json` + `raw_protobuf`, and enabled Stage 5 FastAPI cloud contract tests across every product.
  - **Verification:** `factory verify --all` passes Stage 5 C↔Python proto3 + FastAPI cloud contract tests on `pan_tilt_v01`, `cart_pole_v01`, and `halo_lamp_v01`.

- [x] **P4-R03: Unconditional `.kicad_sch` Overwrite During `factory iterate`** *(Ref: `pipeline[4]`, `P3-D03`)*
  - **Symptom:** `factory/iterate/engine.py` unconditionally calls `build_kicad_schematic()` on Stage 4 cascades, overwriting any human-edited or custom domain KiCad schematic with a `DRV8316` net-label stub.
  - **Mitigation:** Added `ecad_ownership_mode: "generated" | "human_authored"` to `ProductMetadata` and gated `build_kicad_schematic()` strictly on `"generated"`.
  - **Verification:** `tests/test_phase4_plugins_and_brownfield.py::test_p4_r03_human_authored_ecad_protected_during_iterate` verifies `.kicad_sch` remains untouched during Stage 4 `factory iterate`.

- [x] **P4-R04: Convex-Hull Collision Brick Trap on Hollow Brownfield Enclosures** *(Ref: `pipeline[2]`, `pipeline[3]`, `R-08`)*
  - **Symptom:** `_export_convex_collision_mesh` computes `combined.convex_hull`. On a hollow designer shell containing internal moving links, `.convex_hull` seals the cavity into a solid block and causes false self-collisions in MuJoCo.
  - **Mitigation:** Added `collision_strategy: "convex_hull" | "concave_decomposition"` in `factory/mcad_checks/brep_bundle.py` and `BrownfieldStepProvider`, defaulting hollow brownfield enclosures to `concave_decomposition`.
  - **Verification:** `halo_lamp_v01` exports concavity-preserving `COL_base.stl` for its hollow shade shell.

---

### P1 — High-Friction Engineering Fidelity & Brownfield Risks

- [x] **P4-R05: Coarse `C3D4` FEA Shear Locking, Hardcoded `Al_6061_T6` & `if tilt_bracket.step:` Branching** *(Ref: `pipeline[3]`)*
  - **Symptom:** `factory/sim/dynamics_and_fea.py` branches on `tilt_bracket.step`, falls back to `_generic_z_end_bcs` (`SF = 3431.87` on `cart_pole_v01`), uses 1st-order `C3D4` tetrahedra, and applies `Al_6061_T6` properties regardless of actual part material.
  - **Mitigation:** Replaced hardcoded `run_tilt_bracket_linear_fea` with `run_linear_static_fea` + `CalculixLinearFeaPlugin` reading per-part material modulus/yield (`MATERIAL_PROPERTIES_MPA`) and declarative `fea_targets` from `mass_properties.json`, with quadratic `C3D10` (`element_order=2`) Gmsh/CalculiX meshing.
  - **Verification:** Stage 3 dispatches cleanly via `DomainProfile.physics_backend_ids` on all 3 products (`mypy --strict` & `factory verify --all` PASS).

- [x] **P4-R06: Substring WireViz Current Heuristics & Missing DC Voltage-Drop ($\Delta V$) Gate** *(Ref: `pipeline[4]`)*
  - **Symptom:** `factory/ecad_checks/verify.py` guesses cable current from `"UMBILICAL"`/`"PWR"`/`"MOT"` substrings (defaulting all other cables to `0.20 A`) and ignores resistive voltage drop ($\Delta V = 2 I L R_{\text{AWG/m}}$), risking brownouts on `5 V` addressable LED strips and long servo leads.
  - **Mitigation:** Added explicit `rail`, `max_current_a`, `max_voltage_drop_pct`, and BOM `Path_Role` support in `factory/ecad_checks/verify.py` plus `LedVdropAndInjectionPlugin` verifying strip arc length against brownfield `CHN_*` anchors and distributed LED strip $\Delta V$.
  - **Verification:** `tests/test_phase4_plugins_and_brownfield.py::test_p4_r06_voltage_drop_and_strip_length_negative_gates` proves Stage 4 fails on high-drop cables, under-injected LED strips, and over-length strips.

- [x] **P4-R07: Fragile Topological Face IDs & Enclosed Thermal Softening in Brownfield Shells** *(Ref: `pipeline[2]`, `pipeline[3]`)*
  - **Symptom:** Raw STEP B-Rep face indices renumber on minor CAD edits, and high-wattage LEDs/regulators inside unvented 3D-printed `PLA`/`PETG` designer shells can soften/warp the housing even when electrical derating passes.
  - **Mitigation:** Implemented `spec/geometry_bindings.yaml` 3-tier anchor bindings, pure-NumPy Moller-Trumbore Stage 2B DFM gates (`brownfield_dfm.py`), exterior Class-A preservation check, and `EnclosedThermalBudgetPlugin` (`0.80 * T_service_max` polymer ceiling).
  - **Verification:** `test_p4_brownfield_stage2b_dfm_negative_gates` and `test_p4_enclosed_thermal_overheat_negative_gate` verify every negative rejection gate.

---

### P2 — Downstream Production & Hardware Bring-Up Fidelity (Carried Forward from Phase 3)

- [ ] **P4-R08: Physical `CAN 2.0B` 8-Byte MTU vs. Protobuf Framing & FreeRTOS Tick Timing** *(Ref: `docs/learning/06_anty_vibecoding_audyt_i_droga_do_produkcji.md`)*
  - **Symptom:** `TelemetryFrame` (~45–60 bytes) exceeds single-frame classic `CAN 2.0B` (`8-byte` DLC) on `ESP32-S3` `TWAI`, and `vTaskDelay(pdMS_TO_TICKS(1))` evaluates to `0` ticks at default `100 Hz` FreeRTOS tick rate.
  - **Mitigation:** Track for EVT firmware bring-up alongside Phase 4 `telemetry_wire` refactor: keep full Protobuf over `USB-CDC`/Wi-Fi WebSocket and use compact 8-byte PDO frames (or ISO-TP fragmentation) on `CAN 2.0B`, driven by hardware `esp_timer` 1 kHz interrupts.
  - **Verification:** Host unit test verifying CAN PDO pack/unpack fits `<= 8` bytes and matches SI scaling.

---

## 3. Specification Clarifications & `factory-spec.yaml` Reconciliation Checklist

Before editing `context/foundation/factory-spec.yaml`, explicit user approval is required for these additive updates:

- [x] **P4-SC01 (`icd_contract.required_sections` — Domain-Conditional Kinematics):** Retain all 6 canonical sections for `mechatronics-motion`, while allowing `kinematic_chain` (`degrees_of_freedom: 0`, `joints: []`) and `actuator_drivers: []` when `product_metadata.domain_profile` is a static 0-DOF profile (e.g., `smart-lighting`), validated by that profile's `DomainSpecPlugin`.
- [x] **P4-SC02 (`pipeline[2].ownership_rule` — Brownfield Immutable-Shell Contract):** Document `brownfield_assisted` alongside `skeleton_or_master_one_way`: upstream designer CAD in `mcad/imported/*.step` is read-only and SHA-256 pinned; factory scripts in `mcad/derived/` emit internal carrier inserts (or opt-in derived shell cutouts verified for zero outer Class-A bleedthrough) into neutral `artifacts/mcad/`.
- [x] **P4-SC03 (`metadata.scope.excluded` — Low-Order Aero vs. Excluded CFD):** Clarify that `aero-rc` physics plugins are strictly restricted to algebraic / strip-theory / BEM / precomputed 2D airfoil polar lookups; 3D Navier-Stokes CFD and multiphase fluid simulation remain excluded.
- [x] **P4-SC04 (Carry-Forward `SC-04` from Phase 2/3):** Include `products/<product_id>/` multi-product workspace note, `usb_jtag_esptool` HIL interface, and `viser` + `mcap` twin notes from [`context/phase2/phase_2_emulation_and_spec_review.md`](../phase2/phase_2_emulation_and_spec_review.md) when updating `factory-spec.yaml`.

---

## 4. Phase 4 Workstream Tracker (`PR-4.1` – `PR-4.5`)

| Workstream / Milestone | Pipeline Stage(s) | Deliverables | Status |
| :--- | :--- | :--- | :--- |
| **WS-0: Architectural Audit & Phase 4 RFC** | All (`1–6`, MCP, CI) | [`docs/architecture/phase3-plugin-assessment.md`](../../docs/architecture/phase3-plugin-assessment.md) + this Phase 4 checkpoint record (strictly read-only assessment) | `[x] Complete` |
| **WS-1 (`PR-4.1`): P0 Leak/Skip Fixes & Core Deduplication** | `1`, `2`, `4`, `5`, `6` | Fix PCB clearance skip (`P4-R01`), generalize `telemetry_wire` & FastAPI cloud store (`P4-R02`), add `ecad_ownership_mode` (`P4-R03`), extract `brep_bundle.py` & `sil_harness.py` (`P4-R07`) | `[x] Complete` |
| **WS-2 (`PR-4.2`): Core Diagnostics, `DomainProfile` & `DomainSpecPlugin`** | `1`, Iterate, CLI | `factory/core/diagnostics.py`, `factory/plugins/{contracts,profiles,registry}.py`, `mechatronics_spec` & `aero_rc_spec`, profile-driven `factory verify` & `factory iterate` | `[x] Complete` |
| **WS-3 (`PR-4.3`): `GeometryProvider`, Brownfield STEP Ingestor & `geometry_mcp.py`** | `2`, Authoring MCP | `build123d_greenfield` & `brownfield_step` providers, `spec/geometry_bindings.yaml` 3-tier anchor resolver, concavity-preserving hulls (`P4-R04`), Stage 2B DFM & Class-A protection gates, 11-tool read-only `geometry_mcp.py` | `[x] Complete` |
| **WS-4 (`PR-4.4`): `PhysicsBackendPlugin`, `ElectricalRulePlugin` & Unified SiL C-ABI** | `3`, `4`, `5`, `6` | `mujoco_kinematics` & `calculix_linear_fea` (`C3D10` + material/BC targets, `P4-R05`), prismatic `calibrate.py`, DC voltage-drop & explicit cable-current checks (`P4-R06`), `pf_sil_abi.h` + `pf_safety_core.h` | `[x] Complete` |
| **WS-5 (`PR-4.5`): Brownfield Multi-Domain Proof (`smart-lighting` Slice)** | `1–6`, Viser Twin | `products/halo_lamp_v01/` + `smart-lighting` plugins (`lighting_spec`, `enclosed_thermal_budget`, `led_vdrop_and_injection`, `lighting_pixel_sil` + Viser 3D spline RGBW twin) verified end-to-end | `[x] Complete` |

---

## 5. Phase 4 Exit Criteria (Go / No-Go Gate)

Phase 4 (`v0.4`) is complete when:
1. `[x]` Decisions `P4-D01`–`P4-D06` and `factory-spec.yaml` reconciliations `P4-SC01`–`P4-SC04` are explicitly reviewed and locked by the user.
2. `[x]` Both existing Phase 3 products (`products/pan_tilt_v01` and `products/cart_pole_v01`) pass `factory verify --all`, `pytest -v`, `ruff check`, and `mypy --strict` locally with zero regressions, including Stage 5 FastAPI cloud contract verification on every product and declarative `C3D10` FEA support.
3. `[x]` Hardcoded `pan_tilt` wire/cloud/FEA leaks eliminated from `factory/` and `cloud/` (`telemetry_wire.{h,c}.j2`, `cloud/app/main.py`, `factory/software_checks/verify.py`, `factory/mcad_checks/verify.py`, `factory/sim/dynamics_and_fea.py`, `cloud/twin/viser_twin.py`), retaining only backwards-compatible wrapper aliases (`PanTiltMcapRecorder`, `write_step_response_svg`) for Phase 2 tests.
4. `[x]` Brownfield designer CAD workflow (`products/halo_lamp_v01/` with SHA-locked `mcad/imported/halo_lamp_shade.stl` + `spec/geometry_bindings.yaml` + non-destructive `mcad/derived/inserts.py`) passes all Stage 2/2B gates and fails all negative fault-injection tests (`tests/test_phase4_plugins_and_brownfield.py`).
5. `[x]` Non-mechatronic 0-DOF `smart-lighting` profile (`products/halo_lamp_v01/`) passes Stages 1–6 (thermal `31.3 C <= 44.0 C`, 22-pixel strip fits `377.8 mm` spline, 5/5 ABL & safety interlock SiL) and renders in headless `Viser` with `.mcap` recording without requiring `MuJoCo` or `CalculiX`.

---

## 6. Phase 4 (`v0.4`) Breakpoint & Handoff Snapshot (2026-12-30)

- **Checkpoint Status:** **GO — Phase 4 (`v0.4`) Complete & Verified.**
- **Verified Gate Snapshot:**
  - `factory products`: 3 products discovered (`cart_pole_v01`, `halo_lamp_v01`, `pan_tilt_v01`).
  - `factory verify --all`: **Stages 1–6 PASS** on all 3 products.
  - `factory eval hil --dry-run`: **PASS** (3/3 checks) on `pan_tilt_v01` and `cart_pole_v01`.
  - `pytest -v`: **41 passed** (32 existing Phase 1–3 tests + 9 new Phase 4 plugin, brownfield DFM, thermal, voltage-drop, MCP, and 0-DOF Viser twin tests).
  - Static checks: `ruff check factory cloud infra products tests` (**0 errors**), `mypy factory tests` (**0 issues across 60 source files**).
- **Recommended Docker Verification Follow-Up:** When running in `infra/docker/Dockerfile.verify`, rebuild `cart_pole_v01` (`pcb_outline_mm` 70×48 mm to fit `rail_base` 52 mm bay) and re-run `factory sim run` to refresh committed `C3D10` FEA meshes on `pan_tilt_v01` and `cart_pole_v01`.
