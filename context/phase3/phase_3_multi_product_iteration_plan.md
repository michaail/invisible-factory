# Phase 3 Plan: Multi-Product Generalization & Spec/Human-Input Iteration Loop (`v0.3`)

**Document Purpose:** Refactor the factory from a single-product `pan_tilt_v01` layout into a reusable, multi-product Cyber-Physical Product Factory (`products/<product_id>/`) with a structured human-in-the-loop specification iteration workflow (`spec/iterations.yaml` + `factory iterate`), proven end-to-end across **two fundamentally different physical products**:
1. `products/pan_tilt_v01/` — 2-DOF fully actuated revolute pan-tilt gimbal (zero regressions).
2. `products/cart_pole_v01/` — **Self-balancing inverted pendulum on a linear slider** (mixed prismatic actuated cart + passive underactuated revolute pendulum, LQR stabilization).

**Predecessor Checkpoint:** [context/phase2/phase_2_hardware_bringup_plan.md](../phase2/phase_2_hardware_bringup_plan.md) (`v0.2` complete; `Viser` + `Lichtblick`/`.mcap` locked, real `kicad-cli` schematic ERC/exports, C ↔ Python proto3 wire round-trip, dual-part FEA).  
**Authoritative Spec Reference:** `context/foundation/factory-spec.yaml` (`apiVersion: cpf.factory/v0.1`).  
**Note on `factory-spec.yaml` Path Convention:** Each product under `products/<product_id>/` preserves the exact internal `factory-spec.yaml` directory contract (`spec/icd.yaml`, `mcad/`, `ecad/`, `firmware/`, `evals/`, `artifacts/`) while sharing the reusable `factory/`, `cloud/`, and `infra/` engine at repository root.

---

## 1. Phase 3 Decision Log

| ID | Decision Area | Options | Recommendation | Status | Owner / Decision |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **P3-D01** | **Multi-Product Repo Layout**<br>*(Ref: `invariants.single_source_of_truth`, `INF-01`)* | A) Self-contained `products/<id>/` workspaces sharing root `factory/`, `cloud/`, `infra/`<br>B) Keep `pan_tilt_v01` at root + extra products under `products/` | **Option A** for clean isolation and uniform CLI/CI orchestration. | `[x] Locked` | **User — Option A:** Migrate `pan_tilt_v01` into `products/pan_tilt_v01/` and host all products uniformly under `products/<product_id>/` with `factory --product <id>` and `factory products` discovery. |
| **P3-D02** | **Second Product Proof Point**<br>*(Ref: `icd_contract.kinematic_chain`, Stages 1–6)* | A) 1-DOF linear actuator<br>B) 2-DOF planar arm<br>C) **Self-balancing inverted pendulum on a slider (`cart_pole_v01`)** | Proves prismatic + revolute, actuated + passive/underactuated, and nonlinear LQR stabilization. | `[x] Locked` | **User — Option C (`cart_pole_v01`):** Self-balancing inverted pendulum on a motorized linear rail (`JNT_cart_x` prismatic actuated + `JNT_pendulum_y` revolute passive), plus `factory init <id>` scaffolder for future products. |
| **P3-D03** | **Spec & Human-Input Iteration Loop**<br>*(Ref: `governance.agent_autonomy`, Stages 1–6)* | A) Git-tracked `spec/iterations.yaml` ledger + `factory iterate` (baseline snapshot, automatic Stage 1–6 cascade, Before/After engineering delta & HITL gate flags)<br>B) Lightweight CLI only<br>C) Web form | **Option A** for auditable human rationale, HITL approvals, and deterministic metric deltas in Git. | `[x] Locked` | **User — Option A:** Per-product `spec/iterations.yaml` + `factory iterate` (and `factory diff`) that captures human change requests, runs impacted stages, computes Before/After deltas, and flags triggered HITL gates. |

---

## 2. Phase 3 Workstream Tracker

| Workstream | Deliverables | Status |
| :--- | :--- | :--- |
| **WS-1: Product Workspace Abstraction & Generic ICD Schema** | `factory/workspace.py` (`ProductContext`, product registry), generalized `factory/icd/models.py` (revolute + prismatic + passive/underactuated joints, generic `link_parameters` & `joint_sweeps`, `IterationLedger` models), generic Stage 1 C header & CAD param templates | `[x] Complete` |
| **WS-2: Migrate `pan_tilt_v01` -> `products/pan_tilt_v01/`** | Clean migration of `pan_tilt_v01` `spec/`, `mcad/`, `ecad/`, `firmware/`, `evals/`, `artifacts/` into `products/pan_tilt_v01/`; updated all Stage 1–6 verifiers, `Viser` twin, MCP servers, and tests with zero regressions | `[x] Complete` |
| **WS-3: Iteration Engine (`factory iterate` / `factory diff`) & Product Scaffolder (`factory init`)** | `factory/iterate/engine.py` (baseline metric snapshot, ICD semantic diff, HITL trigger detector, automatic Stage 1–6 cascade, Before/After delta table, `spec/iterations.yaml` ledger writer) + `factory/scaffold.py` (`factory init <new_id>`) | `[x] Complete` |
| **WS-4: Onboard `products/cart_pole_v01/` Across All 6 Stages** | Complete `cart_pole_v01` SSOT (`spec/icd.yaml`, `requirements.yaml`, `telemetry.proto`, `iterations.yaml`), parametric `build123d` linear rail + sliding cart + cantilevered pendulum rod (`mcad/`), generic CAD→MJCF compiler (`prismatic` + `revolute`), CalculiX `cart_carriage` FEA (`SF = 3431.87`), KiCad 9 schematic (`ESP32-S3` + `DRV8316` + 2× `AS5048A` + limit switches, 0 ERC errors, 24/24 pins matched), WireViz harness, C11 Riccati 4-state LQR controller + 5 safety interlocks, 8/8 closed-loop MuJoCo SiL evals, and generic `Viser` 3D twin | `[x] Complete` |
| **WS-5: Multi-Product CI & End-to-End Iteration Verification** | `.github/workflows/verify.yml` looping over every product (`factory verify --all`), automated `factory iterate` test demonstrating HITL gate blocking on electrical changes and clean Stage 1–6 cascade with Before/After deltas + `spec/iterations.yaml` logging, full local + Docker green suite | `[x] Complete` |

---

## 3. Phase 3 Exit Criteria (Go / No-Go Gate)

Phase 3 (`v0.3`) is complete when:
1. `[x]` `factory verify --all` passes Stages 1–6 for **both** `products/pan_tilt_v01` and `products/cart_pole_v01` locally and inside `Dockerfile.verify`.
2. `[x]` `products/cart_pole_v01` builds watertight 3D CAD (rail + cart + pendulum, 0 interferences), passes CalculiX FEA (`SF = 3431.87 >= 2.0`), passes real `kicad-cli sch erc` + 100% netlist/derating checks (24/24 pins), and stabilizes the inverted pendulum from initial tilt disturbance (`1209 ms` settle, `0.027°` final tilt) + balanced `+70 mm` step + `+0.6 rad/s` impulse push + `+20%` bob overload in closed-loop MuJoCo SiL (8/8 pass).
3. `[x]` `factory iterate -p <id> --note "..."` demonstrates a real spec change cascading across stages, printing Before/After engineering deltas, flagging triggered HITL gates, and recording an auditable entry in `products/<id>/spec/iterations.yaml`.
4. `[x]` `factory twin run -p cart_pole_v01` and `factory twin run -p pan_tilt_v01` both render and articulate their respective 3D models in `Viser` using the shared generic digital twin runner (verified with headless Viser + `.mcap` smoke tests for both products).
5. `[x]` `factory init <temp_product>` cleanly scaffolds a new product workspace passing Stage 1 validation.

