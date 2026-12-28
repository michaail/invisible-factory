# Phase 2 Plan: Interactive Digital Twin, Real `ESP32-S3` Firmware & Hardware Bring-Up (`v0.2`)

**Document Purpose:** Graduate `pan_tilt_v01` from a verified offline simulation vertical slice (Phase 1) into an interactively controllable 3D digital twin, real `ESP32-S3` peripheral HAL & wire codec, schematic-driven KiCad 9.x verification/release pipeline, and HITL-gated HIL bench & sim-to-real calibration tooling.  
**Predecessor Checkpoint:** [context/phase1/phase_1_vertical_slice_plan.md](../phase1/phase_1_vertical_slice_plan.md) (Stages 1–6 verified `PASS`; 8/8 closed-loop MuJoCo SiL scenarios passed).  
**Authoritative Spec Reference:** `context/foundation/factory-spec.yaml` (`apiVersion: cpf.factory/v0.1`).  
**Explicitly Out of Scope (Phase 2 — Deferred to Phase 3+):** Permanent self-hosted 24/7 lab HIL CI runner (`D-06` Option B), multi-product factory templates, cloud Kubernetes/TimescaleDB deployment, and `factory-spec.yaml` exclusions (custom CAD kernel, CFD, nonlinear fatigue FEA).

---

## 1. Phase 2 Decision Log

| ID | Decision Area | Options | Recommendation | Status | Owner / Decision |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **P2-D01** | **Digital Twin UI & Telemetry Replay Platform**<br>*(Ref: `pipeline[5]`, `pipeline[6]`, `D-04b`)* | A) **Viser** (live interactive 3D + sliders/fault buttons) + **Lichtblick / `foxglove-sdk`** (`.mcap` + native Protobuf WebSocket)<br>B) **Viser** + **Rerun** (`.rrd`)<br>C) **Lichtblick / `foxglove-sdk`** only<br>D) Custom React + Three.js from scratch | **Option A** — zero custom JS frontend, native Retina browser 3D + interactive controls via Viser, plus industry-standard Protobuf/MCAP replay via Lichtblick. | `[x] Locked` | **User — Option A:** `Viser` (`factory twin run`) for live interactive 3D digital twin & fault/slider control, paired with `.mcap` / `foxglove-sdk` Protobuf recording & streaming for Lichtblick replay. |
| **P2-D02** | **Embedded Wire Serialization (`ESP32-S3` <-> Cloud)**<br>*(Ref: `INF-02`, `spec/contracts/telemetry.proto`)* | A) Zero-heap C Protobuf wire encoder/decoder (`telemetry_wire.h/.c`, `nanopb`-compatible proto3 binary wire format)<br>B) External `nanopb` generator binary required at build time | **Option A** (with zero-allocation proto3 wire conformance verified against `telemetry_pb2.py` in Stage 5). | `[x] Locked` | **Locked (Phase 2):** Deterministic zero-heap C proto3 wire codec (`firmware/generated/telemetry_wire.h/.c` generated from `telemetry.proto` in Stage 1) verified bit-for-bit against `cloud/generated/telemetry_pb2.py` in Stage 5. |
| **P2-D03** | **KiCad Schematic & Fab Release Governance**<br>*(Ref: `R-03`, `R-07`, `governance.agent_autonomy`)* | A) Full `pan_tilt_controller.kicad_sch` driving `kicad-cli sch erc` + `sch export netlist/bom`; human-led PCB copper layout & explicit HITL flag for `factory ecad release`<br>B) Agent-routed PCB copper | **Option A** — strictly obeys `R-07` and `governance.agent_autonomy`. | `[x] Locked` | **Locked (Phase 2):** Schematic-driven `kicad-cli` ERC/netlist/BOM in Stage 4; PCB high-current/RF copper routing and `factory ecad release` manufacturing export require explicit human sign-off. |
| **P2-D04** | **HIL Bench & Sim-to-Real Calibration (`D-06`, `R-09`)**<br>*(Ref: `adapters.software_and_eval.hil_runner`)* | A) Local `factory eval --hil` with mandatory HITL safety gate + `--dry-run` mock-CAN CI mode + `factory sim calibrate` (least-squares damping/friction fit)<br>B) Unattended lab runner | **Option A** per locked `D-06`. | `[x] Locked` | **Locked (Phase 2):** `evals/hil/` bench runner (`esptool` + `python-can` + HITL motor-enable gate) with deterministic mock-CAN tests, plus `factory sim calibrate` updating damping/friction from bench sweeps. |
| **P2-D05** | **Phase 2 High-Fidelity Emulation (`R-10`) & Spec Promotion (`SC-04`)**<br>*(Ref: `adapters.software_and_eval.sil_runner`)* | A) Document `qemu-system-xtensa` vs. Renode parity assessment + stage `factory-spec.yaml` promotion diff for explicit user approval<br>B) Mutate `factory-spec.yaml` automatically | **Option A** — preserves `factory-spec.yaml` governance until explicit human sign-off. | `[x] Locked` | **Locked (Phase 2):** Add `pan_yoke` linear FEA, document `R-10` Xtensa emulation benchmark, and prepare explicit `factory-spec.yaml` v0.1 promotion checklist (`SC-04`). |

---

## 2. Phase 2 Workstream Tracker

| Workstream | Pipeline Stage(s) | Deliverables | Status |
| :--- | :--- | :--- | :--- |
| **WS-1: Interactive Digital Twin (`Viser` + `Lichtblick`/MCAP + Outbound Command API)** | `5`, `6` | `POST /api/v1/command` & `WS /ws/control` in `cloud/app/main.py`, live `Viser` 3D digital twin (`cloud/twin/viser_twin.py` via `factory twin run`), native Protobuf `.mcap` recorder (`cloud/twin/mcap_logger.py`) for Lichtblick replay, SVG/HTML step-response plots (`artifacts/sim/sil_step_response.svg`) | `[x] Complete` |
| **WS-2: Real `ESP32-S3` Peripheral HAL & Zero-Heap Proto3 Wire Codec** | `1`, `5` | Stage 1 generated C proto3 wire codec (`firmware/generated/telemetry_wire.h/.c`), `ESP32-S3` ESP-IDF peripheral drivers (`firmware/hal/esp32s3/`: `MCPWM` FOC, `SPI2` `AS5048A`, `I2C0` `INA226`/`TMP117`, `TWAI0` `CAN 2.0B`, `GPIO` E-Stop), bit-exact C ↔ Python `telemetry_pb2.py` round-trip test, `PlatformIO env:esp32s3` build support | `[x] Complete` |
| **WS-3: Schematic-Driven `KiCad 9.x` Verification & HITL Fab Release** | `4` | Complete `ecad/kicad/pan_tilt_controller.kicad_sch` (29 `ESP32-S3` pins, `DRV8316`, `SMBJ24A`, `LMR33630`, `TLV75533`, `INA226`, `TMP117`, `SN65HVD230`, `V_max`/`I_max`/`P_max` fields), `kicad-cli sch erc` (0 errors) + automated netlist/BOM export in Stage 4, HITL-gated `factory ecad release` (Gerbers/drill/BOM/`pcb.step`) | `[x] Complete` |
| **WS-4: Local HIL Bench Runner & Sim-to-Real Calibration (`D-06`, `R-09`)** | `3`, `6` | `evals/hil/hil_runner.py` (`factory eval hil` with mandatory HITL torque-enable gate + `--dry-run` mock-CAN verification), `factory/sim/calibrate.py` (`factory sim calibrate` fitting joint damping & Coulomb friction from telemetry logs) | `[x] Complete` |
| **WS-5: Multi-Part FEA (`pan_yoke`), `R-10` Emulation Benchmark & `SC-04` Spec Review** | `3`, `6` | `tilt_bracket` + `pan_yoke` CalculiX linear static FEA (`SF = 119.14 >= 2.0`), `R-10` `qemu-system-xtensa` vs. Renode trade study & `SC-04` promotion review in `context/phase2/phase_2_emulation_and_spec_review.md` | `[x] Complete` |

---

## 3. Phase 2 Risks & Mitigations

- [x] **P2-R01: Binary Wire Drift Between Embedded C and Python `telemetry_pb2.py`**
  - **Symptom:** Hand-maintained C structs diverge from `spec/contracts/telemetry.proto` field numbers/types.
  - **Mitigation:** Generate `firmware/generated/telemetry_wire.h/.c` deterministically in Stage 1 (`factory compile`) and assert bit-exact C-encode → Python-decode & Python-encode → C-decode round-trips in Stage 5.
  - **Verification:** `tests/test_stage5_software.py` cross-language Protobuf wire round-trip tests pass in CI.

- [x] **P2-R02: Unintended Physical Motor Motion During HIL Testing**
  - **Symptom:** Running `factory eval --hil` could energize real `24 V` BLDC actuators on unverified firmware or unsecured bench hardware.
  - **Mitigation:** Require explicit `--human-approved-hil` flag plus interactive confirmation unless running `--dry-run` mock-CAN mode; enforce E-Stop check prior to mode transition out of `CONTROL_MODE_DISABLED`.
  - **Verification:** `tests/test_phase2_hil_and_twin.py` verifies `factory eval --hil` refuses live motion without explicit HITL attestation.

- [x] **P2-R03: KiCad 9.x Schematic S-Expression Compatibility in Headless `kicad-cli`**
  - **Symptom:** Programmatically authored `.kicad_sch` files can fail `kicad-cli sch erc` if pin types, power flags, or symbol lib entries are malformed.
  - **Mitigation:** Validate `ecad/kicad/pan_tilt_controller.kicad_sch` directly with real `kicad-cli 9.0.9` inside `Dockerfile.verify` (`sch erc --exit-code-violations` + `sch export netlist` + `sch export python-bom`).
  - **Verification:** Stage 4 runs real `kicad-cli sch erc` and `sch export netlist` cleanly in Docker CI.

---

## 4. Phase 2 Exit Criteria (Go / No-Go Gate)

Phase 2 (`v0.2`) is complete when:
1. `[x]` `FastAPI` outbound `CommandFrame` API (`POST /api/v1/command`, `WS /ws/control`), live `Viser` 3D digital twin (`factory twin run`), `.mcap` Protobuf logger (Lichtblick-compatible, `artifacts/sim/sil_step_response.mcap`), and SVG SiL response plots (`artifacts/sim/sil_step_response.svg`) are implemented and verified.
2. `[x]` Stage 1 generates zero-heap C proto3 wire codec (`telemetry_wire.h/.c`), Stage 5 verifies bit-exact C ↔ Python `telemetry_pb2.py` serialization, and `firmware/hal/esp32s3/` implements all peripheral HAL drivers (`MCPWM`, `SPI2`, `I2C0`, `TWAI0`, `GPIO`).
3. `[x]` Real `ecad/kicad/pan_tilt_controller.kicad_sch` passes headless `kicad-cli sch erc` (0 errors, 0 warnings) and exports `netlist.xml` & `bom.csv` verified by Stage 4 (29/29 ICD pins, 0 derating violations), plus HITL-gated `factory ecad release`.
4. `[x]` `factory eval hil --dry-run` and `factory sim calibrate` pass automated unit/integration tests, and `tilt_bracket` + `pan_yoke` pass CalculiX linear static FEA (`SF = 119.14 >= 2.0`).
5. `[x]` All 6 Verification Plane stages (`factory verify`) and the full `pytest` + `ruff` + `mypy` suite pass inside Docker and locally.
