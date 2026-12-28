# Phase 0 Triage: Cyber-Physical Product Factory

**Document Purpose:** Lock down core architectural decisions, triage technical risks, record specification clarifications against `context/foundation/factory-spec.yaml`, and define clear exit criteria before building `v0.1` of the product factory.  
**Companion Checkpoint:** [phase_0_infrastructure_tech_stack.md](./phase_0_infrastructure_tech_stack.md) (locked `INF-01`–`INF-08` monorepo, CI container, and MCP stack).  
**Target Scope:** `ICD (spec/icd.yaml)` + `Parametric Code-CAD (build123d MCP)` + `MJCF Kinematics/Dynamics & CalculiX FEA` + `ECAD (KiCad/WireViz)` + `ESP32-S3 Firmware / Python Cloud / MuJoCo SiL & pytest HIL`.  
**Explicitly Out of Scope (v0.1):** Custom CAD kernel development, CFD/multiphase fluid simulation, nonlinear/fatigue/impact FEA (`metadata.scope.excluded` in `context/foundation/factory-spec.yaml`).  
**Checkpoint Status:** Decisions `D-01`–`D-06`, risk mitigations `R-01`–`R-10`, and Pilot Product baseline (`pan_tilt_v01`) **Locked** (2026-12-28). Tooling smoke tests, headless CI container, and `spec/icd.yaml` v0.1 commit pending Phase 0 Infrastructure & Tech Stack setup.

---

## 1. Phase 0 Decision Log

All six core architectural decisions are locked for `v0.1` and traced to `context/foundation/factory-spec.yaml`.

| ID | Decision Area | Options | Recommendation for v0.1 | Status | Owner / Decision |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **D-01** | **Master Mechanical CAD Ownership**<br>*(Ref: `adapters.mcad`, `pipeline[2_mcad_sync_and_geometry_check]`)* | A) `build123d` master (Fusion optional viewer)<br>B) Fusion master via MCP (`STEP` + manifest exported to Git)<br>C) Hybrid skeleton (`build123d` owns interfaces, Fusion owns surfacing) | **Option A or C** for fastest Git/CI loop; **Option B** only if complex ergonomics are required on day one. | `[x] Locked` | **User — Option A:** `build123d` is sole custom geometry master (`mcad/**/*.py`), exporting `artifacts/mcad/*.step`, `*.stl` (Git-LFS), and SHA-stamped `mass_properties.json`. Autodesk Fusion is optional read-only viewer only. |
| **D-02** | **Pilot Product Selection**<br>*(Ref: `icd_contract`, `pipeline[3_kinematics_dynamics_and_fea]`)* | A) 1-DOF smart linear actuator<br>B) 2-DOF pan-tilt or planar arm<br>C) Custom motorized test jig | **2-DOF planar mechanism or pan-tilt** (enough kinematics to test torque/inertia/collisions without multi-axis complexity). | `[x] Locked` | **User — Option B (Pan-Tilt):** 2-DOF motorized desktop camera/sensor pan-tilt gimbal (`pan_tilt_v01`, `0.50 kg` payload, `<= 1.20 kg` unit mass). |
| **D-03** | **ECAD Authoring Frontend**<br>*(Ref: `adapters.ecad`, `pipeline[4_ecad_and_harness_verification]`)* | A) Direct KiCad + KiCad MCP<br>B) `atopile` (`.ato`) compiling to KiCad | **Option A** for lower learning curve; **Option B** if you want automated constraint/component solving early. | `[x] Locked` | **User — Option A:** Direct KiCad (`9.x-10.x`) + scoped KiCad IPC MCP (`<= 40` tools, read-only default, human-led PCB placement & power/RF routing) + `kicad-cli` & `WireViz` in headless CI. |
| **D-04** | **Target Embedded & Cloud Stack**<br>*(Ref: `adapters.software_and_eval.embedded_toolchain`, `pipeline[1]`, `pipeline[5]`)* | A) STM32 / ESP32 + CMake/PlatformIO<br>B) Zephyr RTOS<br>Cloud: Python/FastAPI, Go, or .NET | Lock **one MCU family** and **one build system** so the ICD code-generator stays simple. | `[x] Locked` | **User — Option A (ESP32-S3) + Python/FastAPI:** `ESP32-S3` firmware built via `PlatformIO` / CMake with mandatory C/C++ HAL isolation (`icd_pins.h`, `icd_limits.h`); `Python (FastAPI)` for cloud ingestion & digital-twin services (`telemetry_pb2.py`). |
| **D-05** | **SiL Execution Fidelity**<br>*(Ref: `adapters.software_and_eval.sil_runner`, `pipeline[6_sil_and_hil_eval_suite]`)* | A) Host-compiled HAL + MuJoCo<br>B) Renode instruction-level MCU emulation + MuJoCo | Start with **Option A** (fast, easy to debug); add **Option B** in Phase 2 for peripheral/register verification. | `[x] Locked` | **User — Option A:** Host-compiled C/C++ HAL linked against `MuJoCo` (`fast_loop: host_compiled_hal_with_mujoco`) in `v0.1`; instruction-level MCU emulation deferred to Phase 2 (see `R-10` / `SC-04`). |
| **D-06** | **HIL Execution Model**<br>*(Ref: `adapters.software_and_eval.hil_runner`, `governance.agent_autonomy`)* | A) Local CLI bench run (`factory eval --hil`)<br>B) Self-hosted CI runner wired to lab PSU/DAQ | Start with **Option A** on release tags; graduate to **Option B** once hardware stabilizes. | `[x] Locked` | **User — Option A:** Local CLI bench suite (`pytest` via `factory eval --hil`) triggered on release tags with explicit HITL approval prior to actuator motion on unverified firmware; graduate to Option B post-`v0.1`. |

---

## 2. Technical Risk & Pain-Point Triage

*(Checkbox `[x]` indicates Phase 0 architectural mitigation and verification contract are locked; empirical CI failure-injection checks execute during Phase 0/1 pipeline bring-up.)*

### P0 — Blocking Architectural Risks (Mitigations Locked in Phase 0 Design)

- [x] **R-01: Desktop-Bound MCPs vs. Headless CI** *(Ref: `invariants.execution_planes`, `adapters`)*
  - **Symptom:** Autodesk Fusion MCP and live KiCad IPC MCP require active desktop GUI sessions and cannot run inside headless Linux CI containers.
  - **Mitigation:** Enforce a hard split between the **Authoring Plane** (local workstation + MCPs on sandboxed feature branches) and the **Verification Plane** (headless Linux CI running exclusively `build123d`, `kicad-cli`, `WireViz`, `MuJoCo`, `CalculiX`, `PlatformIO`/host `gcc`, and `pytest`).
  - **Verification:** Confirm headless CI container builds with zero GUI display server dependencies and every Stage 1–6 gate consumes only Git/Git-LFS neutral artifacts (`STEP`, `STL`, `mass_properties.json`, `.kicad_sch`, `.kicad_pcb`, `netlist.xml`, `bom.csv`, `MJCF`).

- [x] **R-02: Lossy Bidirectional CAD Sync** *(Ref: `pipeline[2_mcad_sync_and_geometry_check].ownership_rule`)*
  - **Symptom:** Round-tripping GUI edits from Fusion back into `build123d` Python code fails due to missing AST mapping and topological naming shifts.
  - **Mitigation:** Locked **D-01 (Option A)**: `build123d` (`mcad/**/*.py`) has 100% one-way ownership of custom mechanical parts; COTS vendor models (`mcad/vendor/*.step`) and ECAD board exports (`artifacts/ecad/pcb.step`) are strictly read-only inputs. Commit `STEP`/`STL` (via Git-LFS) + `icd.yaml` SHA-256 stamped `mass_properties.json` to Git.
  - **Verification:** Headless CI Stage 2 rebuilds `build123d` from source and rejects any PR where committed `STEP`/`mass_properties.json` hashes or mass/inertia properties drift from deterministic script output.

- [x] **R-03: False Confidence from Zero ERC/DRC** *(Ref: `pipeline[4_ecad_and_harness_verification]`)*
  - **Symptom:** `kicad-cli` ERC/DRC passes even when functional nets are miswired or components are under-rated for rail voltage/current.
  - **Mitigation:** Enforce Stage 4 semantic ECAD verification: (1) diff `kicad-cli` `netlist.xml` against `spec/icd.yaml` `electrical_architecture.pin_assignments`, `power_rails`, and `buses`; (2) require `V_max`, `I_max`, and `P_max` symbol fields on power/active BOM parts and enforce **$\ge 30\%$ voltage margin** ($V_{\text{peak}} \le 0.70 \times V_{\max}$) and **$\ge 25\%$ current/power margin** ($I_{\text{peak}} \le 0.75 \times I_{\max}$, $P_{\text{peak}} \le 0.75 \times P_{\max}$) against `spec/icd.yaml` rails and Stage 3 `artifacts/sim/actuator_sizing.json` (see `SC-03`).
  - **Verification:** Intentionally swap two `ESP32-S3` pins and under-rate a `24 V` rail capacitor/regulator in a test branch and confirm Stage 4 CI fails while `kicad-cli` ERC passes.

---

### P1 — High-Friction Operational Risks (Addressed in Phase 0/1 Tooling Contracts)

- [x] **R-04: MCP Context Bloat & Client Tool Caps** *(Ref: `adapters.ecad[kicad].authoring_interface`)*
  - **Symptom:** Full ECAD/MCAD MCP servers expose 200+ tools, degrading agent accuracy and hitting client tool limits.
  - **Mitigation:** Enable server-side toolbox filtering, default to read-only mode, and mount $\le 40$ scoped tools per specialized agent role (e.g., MCAD code-authoring inspector vs. schematic capture/review agent).
  - **Verification:** Validate tool count ($\le 40$) and read-only default state in Phase 0 workstation MCP smoke tests (Exit Criterion 3).

- [x] **R-05: Unit Mismatches & Fragile GUI RPCs** *(Ref: `invariants.canonical_units`, `adapters.mcad[autodesk_fusion]`)*
  - **Symptom:** Fusion's API internally uses centimeters (`cm`), crashes on batched modeling calls, and times out main-thread calls after ~30 seconds.
  - **Mitigation:** Primarily neutralized in `v0.1` by **D-01 (`build123d` master)**, which natively authors in millimeters (`mm`). Enforce canonical SI validation (`mm`, `kg`, `deg`, `Nm`, `N`, `V`, `A`, `Hz`) at every adapter/exporter boundary; if optional read-only Fusion MCP inspection is attached, enforce `cm_to_mm` normalization and sequential single-operation calls.
  - **Verification:** Unit schema assertions in Stage 1 (`icd_params.json`), Stage 2 (`mass_properties.json`), and Stage 3 (`actuator_sizing.json`).

- [x] **R-06: Cloud-Locked CAD State vs. Git Branches** *(Ref: `invariants.source_control`, `pipeline[2]`)*
  - **Symptom:** Fusion models live in Autodesk cloud storage rather than Git branches, causing version skew against `spec/icd.yaml`.
  - **Mitigation:** Neutralized for custom `v0.1` parts by **D-01 (`build123d` master in Git)**. Retain provenance protection by stamping `source_icd_sha256` and `mcad_source_sha256` into `artifacts/mcad/mass_properties.json` (and `assembly_manifest.json` if Fusion exports are ever enabled in later phases).
  - **Verification:** CI Stage 2 fails immediately if `mass_properties.json` SHA-256 stamp does not match current `spec/icd.yaml`.

- [x] **R-07: AI Limitations in Dense PCB Layout** *(Ref: `governance.agent_autonomy.requires_explicit_human_approval`)*
  - **Symptom:** Agent-driven PCB placement/routing struggles with high-current motor driver thermals, ground return paths, and EMI/EMC.
  - **Mitigation:** Restrict agent ECAD autonomy to read-only inspection, WireViz harness YAML, netlist/BOM derating verification, and ERC/DRC triage. Require explicit human approval for live KiCad write mutations and keep physical placement, `24 V` `DRV8316` motor phase/ground return routing, and `ESP32-S3` 2.4 GHz RF antenna keep-out routing human-led.
  - **Verification:** Governance check requiring explicit human sign-off (`commit_pcb_layout_for_high_current_or_rf_nets`) on `.kicad_pcb` power/RF changes.

- [x] **R-08: Missing Kinematic Metadata in Raw STEP Exports** *(Promoted from P2 to `v0.1` P1 — Ref: `pipeline[3_kinematics_dynamics_and_fea]`)*
  - **Symptom:** Raw `STEP` files lack joint axes, friction defaults, and fast convex collision hulls for MuJoCo.
  - **Mitigation:** Pull kinematic & collision metadata export directly into `v0.1`: `build123d` scripts explicitly define `JNT_<name>_<axis>` joint coordinate frames (emitted into `mass_properties.json`) and `COL_<name>` simplified convex collision meshes (`artifacts/mcad/COL_*.stl`) consumed directly by the CAD-to-MJCF compiler (`SC-02`).
  - **Verification:** Stage 3 `compile_mjcf_from_cad_and_icd` builds `artifacts/sim/robot.mjcf` without manual coordinate patching and runs MuJoCo self-collision sweeps cleanly.

---

### P2 — Downstream Fidelity Risks (Tracked for Phase 2+)

- [x] **R-09: Sim-to-Real Calibration Drift** *(Ref: `pipeline[6_sil_and_hil_eval_suite]`)*
  - **Symptom:** Firmware passing SiL oscillates or trips overcurrent on real hardware due to unmodeled backlash, cable drag, or sensor latency.
  - **Mitigation:** Run domain randomization ($\pm 20\%$ inertia, friction, and payload variance) in Stage 6 SiL fault/robustness evals during `v0.1`, and calibrate MJCF joint damping/friction parameters against the first physical HIL sweep once bench hardware arrives.
  - **Verification:** Stage 6 `+20% payload` & parameter-variance SiL test passes stability and torque-margin gates.

- [x] **R-10: Xtensa (`ESP32-S3`) Instruction-Level Emulation Coverage in Phase 2** *(Added from `D-04` + `D-05` Triage — Ref: `adapters.software_and_eval.sil_runner`)*
  - **Symptom:** `factory-spec.yaml` specifies `renode_elf_emulation_with_mujoco` for the Phase 2 high-fidelity SiL loop, whereas `ESP32-S3` uses the Xtensa LX7 core (with sparser Renode peripheral modeling than STM32 ARM Cortex-M or RISC-V ESP32 variants).
  - **Mitigation:** Mandatory HAL isolation (`D-04`/`D-05`) decouples `v0.1` control/safety logic from Xtensa registers. Before entering Phase 2 `fidelity_loop`, benchmark Espressif `qemu-system-xtensa` vs. Renode Xtensa peripheral support—or evaluate pin-compatible RISC-V migration (`ESP32-C6` / `ESP32-P4`) if full Renode register co-simulation is required.
  - **Verification:** Verify zero direct ESP-IDF register headers leak outside `firmware/hal/` during Stage 5 host-compiled builds.

---

## 3. Pilot Product Readiness Baseline (`pan_tilt_v01`)

Concrete physical baseline for `spec/icd.yaml` v0.1 (all values in canonical SI units per `invariants.canonical_units`):

- [x] **Mechanism defined (`D-02` Desktop Camera/Sensor Gimbal):**
  - **Topology & DOFs:** 2-DOF serial revolute pan-tilt mechanism (`JNT_pan_z` base yaw + `JNT_tilt_y` yoke pitch).
  - **Envelope & Link Geometry:** Bounding envelope $\le 160 \times 160 \times 200\text{ mm}$; base-to-pan shoulder height $65\text{ mm}$, pan-to-tilt axis offset $50\text{ mm}$, tilt-axis-to-payload CoM offset $45\text{ mm}$.
  - **Motion Limits:** Pan `-170 deg` to `+170 deg` (hard/soft stops protecting routed flex harness; exercises WireViz harness loop); Tilt `-45 deg` to `+90 deg` (exercises payload-to-base self-collision boundary).
  - **Mass & Payload Budget:** Mechanism mass budget $\le 1.20\text{ kg}$ (excluding payload); rated target payload $0.50\text{ kg}$ ($+20\%$ overload eval at $0.60\text{ kg}$).

- [x] **Actuation defined:**
  - **Motors & Reduction:** Dual low-voltage gimbal BLDC motors with $5:1$ belt/planetary reduction stage (clean $I_q \to \tau$ linear torque mapping to MuJoCo actuators).
  - **Motor Drivers:** Dual TI `DRV8316` integrated 3-phase MOSFET drivers with integrated current sensing on the custom KiCad controller PCB.
  - **Position Feedback:** Dual `AS5048A` 14-bit contactless magnetic absolute encoders ($0.022\text{ deg}$ raw motor-shaft resolution; $16384$ counts/rev) over dedicated SPI harnesses.

- [x] **Electronics defined:**
  - **Power Rails:** `24 V` DC main actuator bus (with regenerative braking / surge TVS clamp) $\to$ `5 V` synchronous buck auxiliary rail $\to$ `3.3 V` logic and sensor rail.
  - **MCU:** `ESP32-S3` (MCPWM 3-phase FOC timers, dual-core control/telemetry split, native USB-JTAG/CDC, 2.4 GHz Wi-Fi).
  - **Communication Buses:**
    - **CAN 2.0B** (`ESP32-S3` built-in TWAI controller + `3.3 V` CAN transceiver) for deterministic external motion commands, heartbeat watchdog, and HIL bench bus (`can_usb`).
    - **SPI** for dual off-board `AS5048A` pan/tilt encoders (routed via WireViz-compiled harnesses).
    - **I2C** for on-board `INA226` `24 V` bus voltage/current/power monitoring and PCB thermal sensor.
    - **USB-CDC / Wi-Fi** for firmware flashing, diagnostics, and FastAPI cloud digital-twin telemetry streaming.

- [x] **Eval scenarios defined (`3` Nominal Profiles + `5` Fault-Injection Cases):**
  - **Nominal Motion Profiles:**
    1. *Point-to-Point Step & Settle:* Simultaneous `0 -> +90 deg` pan and `0 -> +45 deg` tilt step at $0.50\text{ kg}$ payload (verifies settling time, overshoot, and steady-state error targets).
    2. *Coupled Figure-8 Continuous Tracking:* Multi-frequency sinusoidal pan/tilt tracking trajectory (verifies coupled inertial/gravity torque utilization and dynamic tracking accuracy).
    3. *Workspace Boundary & Homing Sweep:* Full-range sweep approaching `+-170 deg` pan and `-45..+90 deg` tilt limits (verifies 0 self-collisions and soft-limit deceleration ramps).
  - **Fault-Injection Matrix (Stage 6):**
    1. *Jammed Joint / Hard Stall:* Mechanical lock injected mid-slew $\to$ verify overcurrent/following-error detection and safe driver torque disable.
    2. *Encoder SPI Dropout / Frozen Angle:* Loss of `AS5048A` SPI frames or stuck CRC $\to$ verify immediate fault latch and PWM high-Z coast/disable.
    3. *Supply Rail Brownout:* `24 V` bus sag below undervoltage threshold (`INA226` / UVLO) $\to$ verify controlled safe-state transition and brownout fault code.
    4. *CAN Command Heartbeat Loss:* Drop external CAN keepalive frames $\to$ verify watchdog timeout triggers safe hold/disable within contracted deadline.
    5. *$+20\%$ Payload & Dynamics Overload:* $0.60\text{ kg}$ payload with $\pm 20\%$ friction/inertia randomization $\to$ verify closed-loop stability and RMS/peak torque compliance without false trips.

---

## 4. Specification Clarifications & `factory-spec.yaml` Reconciliation Notes

The clarifications below concretize `context/foundation/factory-spec.yaml` (`draft`) for `v0.1` without mutating `factory-spec.yaml` prematurely:

- **SC-01 (`build123d` Freshness & Git-LFS Contract — `invariants.source_control`, `pipeline[2]`):** `artifacts/mcad/*.step` and `*.stl` are committed to Git-LFS alongside `artifacts/mcad/mass_properties.json` containing `source_icd_sha256` and `mcad_source_sha256`. Stage 2 headless CI re-executes `build123d` and fails on any geometry, mass-property, or hash discrepancy.
- **SC-02 (CAD-to-MJCF Frame & Collision Contract — `pipeline[3]`, `R-08`):** `build123d` parts expose `JNT_pan_z` and `JNT_tilt_y` datum frames in `mass_properties.json` (in `mm` and `deg`) and export convex collision meshes (`COL_base.stl`, `COL_pan_yoke.stl`, `COL_tilt_bracket.stl`, `COL_payload.stl`) consumed directly by the MJCF compiler.
- **SC-03 (Component Rating Fields & Derating Math — `pipeline[4]`, `R-03`):** Active and power-path KiCad symbols must carry `V_max` (`V`), `I_max` (`A`), and `P_max` (`W`) properties. Stage 4 enforces $V_{\text{rail\_peak}} \le 0.70 \times V_{\max}$, $I_{\text{load\_peak}} \le 0.75 \times I_{\max}$, and $P_{\text{load\_peak}} \le 0.75 \times P_{\max}$. *(Design note: `DRV8316` is rated $35\text{ V}$ recommended max / $40\text{ V}$ abs-max; operating on `24 V` requires an explicit `24 V` TVS/clamp in schematic capture so transient bus surge stays $\le 28.0\text{ V}$ abs-max derated ceiling.)*
- **SC-04 (`ESP32-S3` HIL & Phase 2 Emulation Follow-Up — `adapters.software_and_eval`):** `context/foundation/factory-spec.yaml` remains unchanged during Phase 0 triage per user decision. When `factory-spec.yaml` is promoted from `draft` to `v0.1`, record two additive adapter clarifications:
  1. Append `usb_jtag_esptool` alongside `swd_flasher` under `adapters.software_and_eval.hil_runner.interfaces` for `ESP32-S3` flashing/reset.
  2. Allow `qemu_xtensa_or_renode_elf_with_mujoco` under `adapters.software_and_eval.sil_runner.modes.fidelity_loop` (per `R-10`).

---

## 5. Phase 0 Exit Criteria (Go / No-Go Gate)

Phase 0 is complete and Phase 1 (`v0.1` vertical slice) can begin when:

1. `[x]` All six items in the **Phase 0 Decision Log (`D-01` through `D-06`)** are locked.
2. `[x]` One concrete **Pilot Product** (`pan_tilt_v01` 2-DOF desktop sensor gimbal) is selected and documented.
3. `[x]` Local workstation smoke tests confirm basic connectivity for chosen **Authoring MCPs** (`build123d_mcp.py` 6 tools & `kicad_mcp.py` 7 strict read-only tools pass `pytest` governance tests; `git-lfs 3.8.1` configured; live desktop `KiCad 9.x` IPC ping explicitly deferred to Phase 1 Stage 4 ECAD authoring).
4. `[x]` A minimal **Headless CI container** (`build123d` + `kicad-cli` 9.0.9 + `WireViz` + `MuJoCo` 4.2.0 + `CalculiX` 2.21 + `Gmsh` 5.0.0 + `PlatformIO` 6.2.0 + `pytest`) builds cleanly and passes `infra/docker/smoke_verify.py`.
5. `[x]` `spec/icd.yaml` v0.1 schema draft is committed to Git (`95100f0` on `main`).
