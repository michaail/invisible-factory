# New Product Onboarding Flow (`v0.4` Multi-Domain & Brownfield Architecture)

This document summarizes the end-to-end workflow for onboarding a brand-new cyber-physical product into **Invisible Factory** across both supported CAD entry paths:

- **Path A — Greenfield Code-CAD:** Parametric `build123d` mechanisms (`mechatronics-motion`) scaffolded via `factory init`.
- **Path B — Designer-First Brownfield CAD:** Immutable industrial-design `.step`/`.stl` shells (`smart-lighting`, `mechatronics-motion`, or `aero-rc`) bound via `spec/geometry_bindings.yaml` and non-destructive `mcad/derived/` inserts.

---

## 1. End-to-End Product Factory Flow

```mermaid
flowchart TD
    Start["New Product Intake\nproducts/PRODUCT_ID/"] --> Mode{"CAD Entry Path?"}

    Mode -->|"Path A: Greenfield"| GF["factory init PRODUCT_ID\n+ mcad/PRODUCT_ID/assembly.py\n(domain_profile: mechatronics-motion)"]
    Mode -->|"Path B: Brownfield"| BF["Drop locked designer CAD\nmcad/imported/*.step or *.stl\n+ Inspect via geometry_mcp.py\n+ Write spec/geometry_bindings.yaml"]

    GF --> S1
    BF --> S1

    S1["Stage 1: factory compile\nCore ICD + DomainSpecPlugin\n-> C headers, pf_sil_abi.h, wire codec, pb2"] --> S2
    S2["Stage 2: factory mcad build\nGeometryProvider (greenfield or brownfield)\n-> mass_properties.json v0.2 + Stage 2B DFM"] --> S3
    S3["Stage 3: factory sim run\nDomainProfile PhysicsBackendPlugins\n(MuJoCo + CalculiX C3D10 | Enclosed Thermal | Aero)"] --> S4
    S4["Stage 4: ECAD and Harness Gate\nkicad-cli + WireViz + ElectricalRulePlugin\n(FOC power | LED V-drop and rib length)"] --> S5
    S5["Stage 5: Software Factory\nHAL isolation + C11 lib + cppcheck\n+ C-to-Python Proto3 and FastAPI Cloud test"] --> S6
    S6["Stage 6: factory eval sil and twin run\nEvalRunnerPlugin (MuJoCo or Pixel/ABL SiL)\n+ Live Viser 3D Twin and .mcap"]

    S6 --> Iter["Design Change Loop\nEdit spec/icd.yaml -> factory diff -> factory iterate\n(Auto-cascades impacted stages and enforces HITL gates)"]
    S6 --> Rel["Bench and Release (HITL-Gated)\nfactory ecad build-breadboard --open\nfactory eval hil --dry-run / --human-approved-hil\nfactory ecad release --human-approved"]
```

---

## 2. Human / Designer Inputs vs. Factory Automated Outputs

| Layer | Human / Designer Inputs | Factory Automated Outputs & Blocking Gates |
| :--- | :--- | :--- |
| **Stage 1: Spec** | `spec/icd.yaml`, `spec/requirements.yaml`, `spec/contracts/telemetry.proto` | Core SI & pin/bus checks, `DomainSpecPlugin` validation, `icd_pins.h`, `icd_limits.h`, `pf_sil_abi.h`, N-channel `telemetry_wire.{h,c}`, domain headers (e.g. `icd_led_map.h`), `icd_params.json`, `telemetry_pb2.py` |
| **Stage 2: CAD** | Greenfield `mcad/<id>/assembly.py` **or** locked `mcad/imported/*.step` + `spec/geometry_bindings.yaml` + optional `mcad/derived/inserts.py` | Normalized `artifacts/mcad/mass_properties.json` (`v0.2`), `STEP`/`STL`/`GLB`/`COL_*`, SHA-256 lock verification, 6-DOF PCB cavity fit, Stage 2B wall-thickness / spline bend-radius / plug-vector / exterior Class-A zero-bleedthrough gates |
| **Stage 3: Physics** | Material properties, joint ratings, and thermal/structural targets in `spec/icd.yaml` | Dispatched by `DomainProfile`: MuJoCo MJCF + reachability + CalculiX `C3D10` FEA (`mechatronics-motion`), **or** first-principles `enclosed_thermal_budget` (`smart-lighting`), **or** low-order non-CFD polar loads (`aero-rc`) |
| **Stage 4: ECAD** | KiCad schematic/PCB (`ecad_ownership_mode: human_authored` or `generated`) + WireViz harness YAML | `kicad-cli` ERC/DRC, 100% ICD pin-to-netlist match, BOM `V/I/P` derating, WireViz ampacity & DC voltage-drop ($\Delta V$), `ElectricalRulePlugin` checks (FOC sizing or LED strip length & power-injection V-drop), interactive `breadboard_viewer.html` |
| **Stage 5: Software** | Portable C11 core in `firmware/src/` (using `pf_sil_abi.h` + `pf_safety_core.h`) + thin HAL | HAL isolation check, `-Wall -Wextra -Werror` C11 shared lib, `cppcheck`, bit-exact C ↔ Python proto3 wire roundtrip, generic FastAPI digital-twin API contract test |
| **Stage 6: Evals & Twin** | Eval scenario definitions in `spec/requirements.yaml` | `EvalRunnerPlugin` closed-loop nominal + fault-injection SiL (`traceability_report.json`, `sil_step_response.svg`, `.mcap`), live browser `Viser` 3D digital twin, and HITL-gated HIL/manufacturing release |

---

## 3. Quick Command Sequence for a New Product (`<id>`)

```bash
# 1. Stage 1: Validate ICD + domain extensions & compile C/Python/CAD contracts
uv run factory compile -p <id>

# 2. Stage 2: Build greenfield CAD or ingest brownfield designer CAD + Stage 2B DFM
uv run factory mcad build -p <id>

# 3. Stage 3: Run active DomainProfile physics backends (MuJoCo+FEA or Enclosed Thermal)
uv run factory sim run -p <id>

# 4. Stages 1-6: Run all deterministic Verification Plane gates
uv run factory verify -p <id>

# 5. Launch live interactive 3D digital twin (kinematic mechanism or 3D spline RGBW lamp)
uv run factory twin run -p <id> --record-mcap /tmp/<id>.mcap

# 6. Iterate safely on spec changes with automatic HITL gate detection & ledgering
uv run factory diff -p <id>
uv run factory iterate -p <id> --author "Engineer" --note "Describe requirement change"

# 7. Bench prototyping & HITL-gated release
uv run factory ecad build-breadboard -p <id> --open
uv run factory eval hil -p <id> --dry-run
uv run factory ecad release -p <id> --human-approved --approver "Engineer"
```

---

## 4. Related Reference Implementations & Architecture Docs

- **Greenfield Mechanisms:** [`products/pan_tilt_v01/`](../../products/pan_tilt_v01/spec/icd.yaml) (2-DOF PID gimbal) and [`products/cart_pole_v01/`](../../products/cart_pole_v01/spec/icd.yaml) (underactuated LQR inverted pendulum).
- **Brownfield 0-DOF Smart Lighting:** [`products/halo_lamp_v01/`](../../products/halo_lamp_v01/spec/icd.yaml) (`mcad/imported/halo_lamp_shade.stl` + `spec/geometry_bindings.yaml` + `mcad/derived/inserts.py`).
- **Plugin Architecture RFC:** [`docs/architecture/phase3-plugin-assessment.md`](./phase3-plugin-assessment.md).
- **Phase 4 Checkpoint:** [`context/phase4/phase_4_refactor_and_architecture_refinement_plan.md`](../../context/phase4/phase_4_refactor_and_architecture_refinement_plan.md).
