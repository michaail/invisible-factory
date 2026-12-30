# Phase 3 Architectural Assessment & Phase 4 RFC: Modular Plugin Architecture & Brownfield CAD Workflows

- **Status:** Draft RFC — Read-Only Assessment Complete (Awaiting Human Approval Before Refactor)
- **Target Phase:** Phase 4 — *Refactor & Architecture Refinement* (`v0.4`)
- **Companion Phase Checkpoint:** [`context/phase4/phase_4_refactor_and_architecture_refinement_plan.md`](../../context/phase4/phase_4_refactor_and_architecture_refinement_plan.md)
- **Baseline Audited:** Phase 3 (`v0.3`) — `products/pan_tilt_v01` & `products/cart_pole_v01`
- **Authoritative Spec Reference:** [`context/foundation/factory-spec.yaml`](../../context/foundation/factory-spec.yaml) (`cpf.factory/v0.1`)

---

## 1. Executive Verdict

Phase 3 (`v0.3`) successfully proved that a single deterministic repository can compile and verify two mechanically and dynamically distinct cyber-physical mechanisms (`pan_tilt_v01` 2-DOF PID gimbal and `cart_pole_v01` underactuated prismatic+revolute LQR inverted pendulum) across all six pipeline stages.

However, a line-by-line audit of `factory/`, `cloud/`, `infra/`, and `products/*` reveals that **Phase 3 achieved multi-product support only within a narrow implicit archetype**: *greenfield `build123d` mechanisms driven by `ESP32-S3` + `24 V` `DRV8316` BLDC controllers simulated in `MuJoCo` + `CalculiX` with a hardcoded 2-axis wire protocol*. Scaling to **multi-domain product families** (`smart-lighting`, `aero-rc`) and **designer-first brownfield CAD inputs** (`STEP`, `Fusion`, `FreeCAD`) will break Stages 1–6 unless four targeted extension seams are extracted—while keeping the deterministic orchestration spine strictly monolithic.

### What Must Stay Monolithic in Core (`KEEP IN CORE`)
1. **Six-Stage Pipeline Orchestrator, CLI, & HITL Iteration Engine** (`factory/cli.py`, `factory/iterate/engine.py`, `factory/workspace.py`): Deterministic stage numbering (`1..6`), SHA-256 provenance chaining, semantic ICD diffing, `spec/iterations.yaml` ledgering, and human-in-the-loop (HITL) approval gates are universal across every hardware domain. They need profile-driven stage dispatch, not a plugin framework.
2. **Stage 2 Neutral Geometry Contract Verifier** (`factory/mcad_checks/`): Watertightness, mass budget, envelope bounds, SHA-256 freshness, and 6-DOF solid interference verification operate on neutral B-Reps (`STEP`/`STL` + `mass_properties.json`) regardless of whether geometry was authored in Python or imported from an industrial designer.
3. **Stage 4 `kicad-cli` + `WireViz` Verification Spine** (`factory/ecad_checks/verify.py`, `release.py`): Every target domain (`mechatronics-motion`, `smart-lighting`, `aero-rc`) uses PCBs/breakouts and cable harnesses. Headless `kicad-cli` ERC/DRC, netlist-to-ICD pin diffing, BOM `V/I/P` derating, and HITL-gated manufacturing release remain universal.
4. **Stage 5 C11 HAL Isolation & Host Shared-Library Compiler + Generic Telemetry Store** (`factory/software_checks/verify.py`, `cloud/app/main.py`, `cloud/twin/mcap_logger.py`): Compiling portable `firmware/src/*.c` with `check_hal_isolation` and `cppcheck` works across motion controllers, LED pixel engines, and RC mixers once the hardcoded `pan`/`tilt` wire structs are generalized to an N-channel schema.
5. **Static Role-Scoped Authoring MCP Servers** (`infra/mcp/`): Existing stdio `FastMCP` servers use only 6 (`build123d_mcp.py`) and 7 (`kicad_mcp.py`) read-only tools—far below the `<= 40` cap (`R-04`). Extending `build123d_mcp.py` into `geometry_mcp.py` (~11 read-only tools) handles brownfield CAD inspection cleanly without an overengineered dynamic MCP gateway.

### What Actually Needs Modularizing Now (`EXTRACT AS PLUGIN`)
Only **four lightweight Python `Protocol` seams** (composed declaratively via a static `DomainProfile`, with zero third-party plugin framework) are justified:
1. **`DomainSpecPlugin` (Stage 1 ICD Extension Blocks & Validators):** Decouples 0-DOF products (`smart-lighting`) and aero mechanisms (`aero-rc`) from mandatory `kinematic_chain` (`degrees_of_freedom >= 1`) and `actuator_drivers` (`min_length=1`) blocks via typed `extensions.<domain>` Pydantic models.
2. **`GeometryProvider` (Stage 2 Greenfield Code-CAD vs. Brownfield Imported CAD):** Normalizes both `build123d_greenfield` and `brownfield_step` (immutable designer shell + `spec/geometry_bindings.yaml` + non-destructive derived internal mounts/cutouts) into one backwards-compatible `mass_properties.json` (`v0.2`) artifact bundle.
3. **`ElectricalRulePlugin` (Stage 4 Domain Electrical Calculators & Optional Schematic Starters):** Separates `24 V` `DRV8316` FOC motor templates from `5 V`/`12 V` addressable LED strip DC voltage-drop ($\Delta V$), power-injection, and `aero-rc` BEC/ESC peak-current checks, while guarding human-authored `.kicad_sch` files against automatic overwrite.
4. **`PhysicsBackendPlugin` & `EvalRunnerPlugin` (Stage 3 Physics & Stage 6 Closed-Loop Plant/Twin Runners):** Replaces unconditional `MuJoCo` + `CalculiX` assumptions with composable physics backends (`mujoco_kinematics`, `calculix_fea`, `enclosed_thermal`, `low_order_aero`) and plant runners over a unified vectorized C-ABI (`pf_sil_abi.h`), eliminating ~850 lines of duplicated product boilerplate while fixing four P0 defects found in `v0.3`.

### What Must Be Explicitly Deferred (`DEFER — Too Early`)
- **Alternative ECAD Tool Providers (`Altium`, `Allegro`, `atopile` compiler wrapper):** Zero divergence across current products or target domains; `KiCad 9.x` + `WireViz` covers 100% of current needs (`D-03`).
- **Instruction-Level MCU Emulator Plugins (`Renode` / `qemu-system-xtensa`):** Per `context/phase2/phase_2_emulation_and_spec_review.md` (`R-10`), host-compiled C11 HAL executes 8 closed-loop scenarios in `< 2 s` deterministically; peripheral register co-simulation adds high maintenance cost with zero immediate domain payoff.
- **Dynamic Runtime MCP Tool Router / Multiplexer:** Unnecessary while role-scoped stdio `FastMCP` servers remain at `7–11` tools (`<= 40` cap).

> [!IMPORTANT]
> **Mandatory `context/foundation/factory-spec.yaml` Governance Reconciliations (Requires Explicit User Sign-Off Before Implementation)**
> Per `GEMINI.md` Section 3 (*Source Precedence & Reconciliation*), the following three items touch baseline contracts in `context/foundation/factory-spec.yaml` and are flagged explicitly for human approval before any Phase 4 code changes:
> 1. **0-DOF Non-Kinematic Domains vs. `icd_contract.required_sections` (`factory-spec.yaml#L130-L143`):** `factory-spec.yaml` currently lists `kinematic_chain` and motion-centric `verification_targets` (`max_torque_utilization_pct`, `max_settling_time_ms`, `max_overshoot_pct`) as globally required ICD sections. Supporting 0-DOF `smart-lighting` products requires reconciling `icd_contract` so `kinematic_chain` allows `degrees_of_freedom: 0` (`joints: []`)—or is required only when `domain_profile` includes actuated motion.
> 2. **Brownfield CAD Mode vs. `pipeline[2].ownership_rule` (`factory-spec.yaml#L161-L172`):** `skeleton_or_master_one_way` already permits external GUI CAD as master (`Fusion is master and exports STEP + JSON`). Phase 4 formalizes `brownfield_assisted` (*immutable imported designer `STEP` shell + one-way factory-generated internal `build123d` inserts/cutouts*), preserving strict one-way ownership and zero GUI calls in the Verification Plane (`R-01`, `R-02`).
> 3. **Low-Order Aero Models vs. `metadata.scope.excluded` (`factory-spec.yaml#L16-L19`):** `cfd_and_multiphase_fluid_simulation` is explicitly excluded. Any future `aero-rc` plugin must be strictly scoped in `factory-spec.yaml` to **low-order algebraic / blade-element-momentum (BEM) / precomputed 2D polar (`CL`/`CD`/`CM`) lookup models** feeding rigid-body wrenches and static spar FEA—never 3D Navier-Stokes CFD.

---

## 2. Current-State Coupling Matrix & Discovered Risks

### 2.1 Ground-Truth Coupling & Duplication Matrix (`Core` vs. `pan_tilt_v01` vs. `cart_pole_v01`)

| Pipeline Stage / Layer | Core Engine (`factory/`, `cloud/`, `infra/`) | `pan_tilt_v01` Implementation | `cart_pole_v01` Implementation | Coupling, Leaks & Duplication Diagnosis |
| :--- | :--- | :--- | :--- | :--- |
| **Workspace & CLI Orchestration** | `factory/cli.py` (`#L1-L700`), `factory/workspace.py` (`#L1-L139`), `factory/iterate/engine.py` (`#L1-L447`), `factory/scaffold.py` (`#L1-L491`) | `products/pan_tilt_v01/` (default fallback in `workspace.py#L94`) | `products/cart_pole_v01/` | **Rigid assumptions:** `workspace.py#L127-L138` hardcodes `mcad/**/assembly.py` and `evals/sil/sil_runner.py`. `scaffold.py#L18` only knows `revolute_2dof` and `prismatic_1dof` (`ESP32-S3` + `24 V` + `DRV8316`). `iterate/engine.py#L130-L157` maps fixed top-level ICD keys to fixed stages `1..6` and unconditionally overwrites `.kicad_sch` (`#L372`). |
| **Stage 1: ICD Schema & Codegen** | `factory/icd/models.py` (`#L1-L452`), `validator.py` (`#L1-L290`), `compiler.py` (`#L1-L226`), `templates/*.j2` | `products/pan_tilt_v01/spec/icd.yaml` (`pan_sweep_deg`, `tilt_sweep_deg`), `telemetry.proto` (`pan = 4`, `tilt = 5`) | `products/cart_pole_v01/spec/icd.yaml` (`joint_sweeps`, passive `pendulum` forced to set dummy `0.01 Nm` motor torque `#L108-L111`), `telemetry.proto` (`cart = 4`, `pendulum = 5`) | **Direct `pan_tilt` leak:** `templates/telemetry_wire.h.j2#L22-L44` and `telemetry_wire.c.j2#L97-L115` hardcode `wire_joint_state_t pan; wire_joint_state_t tilt; float pan_target; float tilt_target;`—even inside `cart_pole_v01/firmware/generated/telemetry_wire.h`! `models.py#L165-L178` retains legacy `pan_sweep_deg`/`tilt_sweep_deg`, mandates `degrees_of_freedom >= 1` (`#L198`), and requires `actuator_drivers` `min_length=1` (`#L304`). |
| **Stage 2: MCAD & Geometry Checks** | `factory/mcad_checks/verify.py` (`#L1-L214`) | `products/pan_tilt_v01/mcad/pan_tilt/assembly.py` (`#L1-L619`, 6 parts, `base_housing.step`) | `products/cart_pole_v01/mcad/cart_pole/assembly.py` (`#L1-L487`, 4 parts, `rail_base.step`) | **P0 bug + ~185 LOC duplication:** `verify.py#L188` hardcodes `base_housing.step` and `(0, 0, pcb_z=12.2)`, **silently skipping MCAD–ECAD PCB interference on `cart_pole_v01`** (`rail_base.step`). `verify.py#L27-L34` crashes if `mcad/**/assembly.py` is absent (blocks brownfield STEP). Both `assembly.py` files copy-paste `PartSpec`, inertia math, AABB+boolean interference loops, `trimesh` `.convex_hull` export, GLB/STEP writers, and `mass_properties.json` serialization (`pan_tilt#L417-L605` vs. `cart_pole#L305-L475`). |
| **Stage 3: Kinematics, Dynamics & FEA** | `factory/sim/mjcf_compiler.py` (`#L1-L454`), `dynamics_and_fea.py` (`#L1-L613`), `calibrate.py` (`#L1-L96`) | Uses hardcoded `if tilt_bracket.step:` branch in core `dynamics_and_fea.py#L433-L478` (`SF = 119.14`) | Declares `fea_targets: [{part: cart_carriage, load_n: 28.0}]` (`mass_properties.json#L32`), hitting `_generic_z_end_bcs` (`SF = 3431.87`) | **Direct `pan_tilt` leak & solver rigidity:** Core function is named `run_tilt_bracket_linear_fea` (`dynamics_and_fea.py#L422`) with hardcoded Y/Z node coordinate cuts for `tilt_bracket` and `pan_yoke`. Fallback `_generic_z_end_bcs` (`#L411`) clamps bottom 8% Z / loads top 8% Z with `C3D4` elements and hardcoded `Al_6061_T6` (`#L25-L27`). `mjcf_compiler.py#L26-L37` hardcodes part color map; `calibrate.py#L28` defaults `joint_id="tilt"` and only supports rotational `rad/s` & `Nm`. |
| **Stage 4: ECAD, Harnesses & Breadboard** | `factory/ecad_checks/verify.py` (`#L1-L431`), `sch_builder.py` (`#L1-L402`), `breadboard_builder.py` (`#L1-L1410`), `release.py` (`#L1-L101`) | `pan_tilt_controller.kicad_sch` (generated), `pan_tilt_controller.kicad_pcb` (70×70 stub), `pan_tilt_harness.yml` | `cart_pole_controller.kicad_sch` (generated), `cart_pole_controller.kicad_pcb` (identical 70×70 stub), `cart_pole_harness.yml` | **Fixed topology assumption:** `sch_builder.py#L249-L347` hardcodes `LMR33630` + `TLV75533` + `SMBJ24A` + `10mOhm` shunt + `DRV8316` and dumps buses onto passive `J1`. `breadboard_builder.py#L43-L140` hardcodes `ESP32-S3-DevKitC-1` J1/J3 pins and `24 V` off-breadboard layout. `verify.py#L150` guesses series bus parts via `rail_id == "VBUS_24V" and load_i >= 0.5`; `#L216-L222` guesses wire current from `"UMBILICAL"`/`"PWR"`/`"MOT"` substrings with zero voltage-drop ($\Delta V$) check. |
| **Stage 5: Firmware & Cloud API** | `factory/software_checks/verify.py` (`#L1-L405`), `cloud/app/main.py` (`#L1-L275`), `cloud/generated/telemetry_pb2.py` | `pan_tilt_controller.{h,c}` (PID + gravity FF + 6 interlocks), `hal/esp32s3/{app_main,hal_drivers}.c`, `hal/host_mock/sil_bridge.c`, `platformio.ini` (`env:native`) | `cart_pole_controller.{h,c}` (4-state LQR + same 6 interlocks), `hal/esp32s3/hal_esp32s3.c` (34-line stub), `hal/host_mock/sil_bridge.c`, `platformio.ini` (`env:native_sil`) | **P0 silent test skip + `pan_tilt` coupling:** `software_checks/verify.py#L226-L263` hardcodes `pan`/`tilt` in ctypes round-trip structs, and `#L345` gates cloud testing on `hasattr(pb.TelemetryFrame, "pan")` (**skipping `cart_pole_v01`!**). `cloud/app/main.py#L20-L69` imports root `pan_tilt` `telemetry_pb2` and hardcodes `pan_position_deg` / `tilt_position_deg` SQL columns. Both C controllers duplicate ~90 lines of safety interlock timers/latching. |
| **Stage 6: SiL/HIL Evals & Viser Twin** | `factory/hil/hil_runner.py` (`#L1-L85`), `cloud/twin/viser_twin.py` (`#L1-L325`), `cloud/twin/mcap_logger.py` (`#L1-L152`) | `products/pan_tilt_v01/evals/sil/sil_runner.py` (`#L1-L634`), `test_sil_evals.py` | `products/cart_pole_v01/evals/sil/sil_runner.py` (`#L1-L630`), `test_sil_evals.py` | **~240 LOC duplication + `pan_tilt` naming residue:** `mcap_logger.py#L15` names class `PanTiltMcapRecorder` and hardcodes `pan_deg`/`tilt_deg` in `write_step_response_svg` (`#L63`), forcing `cart_pole` to duplicate `_write_cart_pole_svg` (`cart_pole/evals/sil/sil_runner.py#L81-L137`). Both `sil_runner.py` files duplicate `_load_sil_lib`, `verify_stage6_report`, 4 fault-injection runners, `+20%` MJCF `meshdir` string-patching, HIL dry-run checks, and `TwinAdapter`. `viser_twin.py#L207` hardcodes `90.0 if j.id == "pan" else 45.0`. |
| **Authoring MCP & Verification CI** | `infra/mcp/build123d_mcp.py` (6 tools), `kicad_mcp.py` (7 tools), `infra/docker/Dockerfile.verify`, `smoke_verify.py`, `.github/workflows/verify.yml` | Default product in MCP pings (`test_mcp_servers.py#L31`) | Supported via `product_id` arg in MCP tools; verified in `verify.yml` (`factory verify --all`) | **Clean plane split, missing brownfield inspection:** `verify.yml` and `Dockerfile.verify` cleanly enforce `R-01` (headless neutral artifacts). `build123d_mcp.py#L118-L166` has basic `inspect_step_geometry` and `check_step_interference`, but lacks XCAF sub-body/datum tree listing, bore/plane anchor discovery, and ray-cast wall-thickness checks needed for brownfield CAD ingestion. |

---

### 2.2 P0 & P1 Technical Risks Discovered in the `v0.3` Codebase

#### P0 — Correctness & Silent-Pass Risks (Fix First in Phase 4)
- **`P4-R01` (P0): Silent Skip of Stage 2 MCAD–ECAD Enclosure Clearance on Non-`pan_tilt` Products**
  - *Evidence:* [`factory/mcad_checks/verify.py`](../../factory/mcad_checks/verify.py#L187-L205) checks `if pcb_step.is_file() and (Path(tmpdir) / "base_housing.step").is_file():`. Because `cart_pole_v01` names its enclosure `rail_base.step`, Stage 2 reports `0 interferences` without ever testing `pcb.step` against `rail_base.step`. Even on `pan_tilt_v01`, `pcb_mount_z_mm` is absent from `mass_properties.json`, falling back to literal `12.2 mm` with zero rotation support.
- **`P4-R02` (P0): Hardcoded 2-Joint `pan`/`tilt` Wire Codec & Silent Skip of Cloud Contract Verification**
  - *Evidence:* [`factory/icd/templates/telemetry_wire.h.j2`](../../factory/icd/templates/telemetry_wire.h.j2#L22-L44) generates C structs with `pan` and `tilt` fields for every product; [`factory/software_checks/verify.py`](../../factory/software_checks/verify.py#L345) checks `hasattr(pb.TelemetryFrame, "pan")`, silently skipping FastAPI contract tests on `cart_pole_v01`; [`cloud/app/main.py`](../../cloud/app/main.py#L29-L69) persists fixed `pan_position_deg`/`tilt_position_deg` SQL columns. Any 0-DOF, 1-DOF, or $\ge 3$-DOF product fails wire generation or silently bypasses cloud checks.
- **`P4-R03` (P0): Unconditional `.kicad_sch` Overwrite in `factory iterate`**
  - *Evidence:* [`factory/iterate/engine.py`](../../factory/iterate/engine.py#L370-L374) calls `build_kicad_schematic(product_root)` whenever Stage 4 is impacted. Once engineers or domain plugins author real multi-sheet or custom-IC schematics (beyond the passive-pin `DRV8316` net-label stub in `sch_builder.py`), running `factory iterate` will destroy human schematic edits.
- **`P4-R04` (P0): Convex-Hull Collision Brick Trap on Hollow Brownfield Shells**
  - *Evidence:* Both `assembly.py` scripts build MuJoCo collision meshes via `combined.convex_hull` ([`pan_tilt/assembly.py`](../../products/pan_tilt_v01/mcad/pan_tilt/assembly.py#L510)). Applying `.convex_hull` to a hollow industrial-design lamp housing, drone fuselage, or articulated outer shell fills the entire interior void into a solid collision brick, causing false 100% collision failures for any internal moving joint or payload.

#### P1 — Engineering Fidelity & Scalability Risks
- **`P4-R05` (P1): Unphysical Stage 3 FEA Fallback (`SF = 3431.87`), `C3D4` Shear Locking & Hardcoded `Al_6061_T6`**
  - *Evidence:* [`factory/sim/dynamics_and_fea.py`](../../factory/sim/dynamics_and_fea.py#L25-L27) and [`#L310-L505`](../../factory/sim/dynamics_and_fea.py#L310-L505) mesh parts with coarse 1st-order `C3D4` tetrahedra (1 element across thin walls), hardcode `Al_6061_T6` (`276 MPa` yield) even if a part is `PETG_GF` or `PLA`, and apply `_generic_z_end_bcs` (bottom 8% Z fixed, top 8% Z loaded) for any product lacking `tilt_bracket.step` (see also [`docs/learning/06_anty_vibecoding_audyt_i_droga_do_produkcji.md`](../../docs/learning/06_anty_vibecoding_audyt_i_droga_do_produkcji.md#L64-L80)).
- **`P4-R06` (P1): Substring-Based Harness Current Guessing & Zero DC Voltage-Drop Verification**
  - *Evidence:* [`factory/ecad_checks/verify.py`](../../factory/ecad_checks/verify.py#L216-L228) assigns `expected_a = 0.20 A` to any WireViz cable whose ID lacks `"UMBILICAL"`, `"PWR"`, or `"MOT"`, and checks ampacity only—never $\Delta V = 2 I L R_{\text{AWG/m}}$. A `5 V`, `6 A` addressable LED strip on `W_LED_STRIP` (`26 AWG`, `1.5 m`) would pass Stage 4 today while dropping $> 2.4\text{ V}$ in reality and browning out pixels.
- **`P4-R07` (P1): ~850 Lines of Copy-Pasted Product MCAD/SiL/C Boilerplate & Hardware Bring-Up Drift**
  - *Evidence:* `assembly.py` (~185 LOC × 2), `sil_runner.py` (~240 LOC × 2), C safety interlocks (~90 LOC × 2), `platformio.ini` environment name drift (`env:native` vs. `env:native_sil`), plus the CAN 2.0B `8-byte` MTU vs. `~55-byte` Protobuf mismatch documented in [`hal_drivers.c`](../../products/pan_tilt_v01/firmware/hal/esp32s3/hal_drivers.c#L158-L167).

---

## 3. Subsystem Plugin Triage Table ("Extract Only Where Justified")

Applying the anti-overengineering rule—**extract a plugin interface only where (a) `pan_tilt_v01` and `cart_pole_v01` already diverge, OR (b) `smart-lighting`, `aero-rc`, or brownfield CAD would otherwise force breaking core changes or heavy optional dependencies**:

| Subsystem | Verdict (`KEEP IN CORE` / `EXTRACT AS PLUGIN` / `DEFER`) | Evidence from Repo | Proposed Seam |
| :--- | :--- | :--- | :--- |
| **Pipeline CLI, Provenance & HITL Iteration Engine** | **KEEP IN CORE** | `factory/cli.py`, `factory/iterate/engine.py`, `factory/workspace.py` work identically across products; only stage-to-section routing (`engine.py#L130-L157`) and diagnostic types (`6` duplicate `*Issue` dataclasses) need cleanup. | None — unify `GateIssue` / `StageGateReport` in `factory/core/diagnostics.py` and dispatch active stages from `DomainProfile`. |
| **ICD / Spec Schema: Core Envelope & SI Units** | **KEEP IN CORE** | `CanonicalUnits`, `ProductMetadata`, `MechanicalInterfaces`, `PowerRail`, `BusSpec`, `PinAssignments`, `DeratingPolicy`, `FaultCodeSpec`, `RequirementsDocument`, `IterationLedger` (`factory/icd/models.py`) apply to every cyber-physical product. | None — relax mandatory top-level `kinematic_chain` (`dof >= 1`) and `actuator_drivers` (`min_length=1`) into optional/domain-validated blocks (pending `factory-spec.yaml` sign-off). |
| **ICD / Spec Schema: Domain Extension Blocks** | **EXTRACT AS PLUGIN** | `ICDDocument` (`models.py#L341`, `extra="forbid"`) currently rejects LED strip pixel topologies, diffuser thermal limits, airfoil/propeller polars, and brownfield CAD anchor bindings, while forcing 0-DOF lamps to fake 1-DOF motors. | `DomainSpecPlugin`: registers typed `Pydantic v2` model for `extensions.<domain>`, cross-section validator `validate_icd()`, and Stage 1 Jinja2 codegen templates. |
| **Geometry / CAD: Neutral B-Rep Bundle Verifier & Helpers** | **KEEP IN CORE** | Both `pan_tilt/assembly.py#L417-L605` and `cart_pole/assembly.py#L305-L475` duplicate identical mass/inertia, AABB+boolean interference, STEP/STL/GLB export, and `mass_properties.json` verification (`mcad_checks/verify.py`). | None — extract shared `factory/mcad_checks/brep_bundle.py` in core and verify normalized `mass_properties.json` (`v0.2`) + 6-DOF `MNT_controller_pcb` clearance. |
| **Geometry / CAD: Authoring & Ingestion Providers** | **EXTRACT AS PLUGIN** | `mcad_checks/verify.py#L27-L34` hardcodes `mcad/**/assembly.py` (`build123d`). Brownfield designer workflows supply locked `.step`/`.FCStd`/`.f3d` shells as *inputs* rather than Python *outputs*, and OpenCASCADE (`build123d`) is an optional heavy extra (`pyproject.toml#L33`). | `GeometryProvider`: `build123d_greenfield` (runs `assembly.py`) and `brownfield_step` (ingests `mcad/imported/*.step` + `spec/geometry_bindings.yaml` + runs non-destructive `mcad/derived/*.py`). |
| **ECAD & Harness: `kicad-cli`, `WireViz`, Netlist & BOM Derating Spine** | **KEEP IN CORE** | `ecad_checks/verify.py` (`run_kicad_cli_checks`, `diff_netlist_against_icd`, `verify_bom_derating`) and `release.py` validate neutral `netlist.xml`, `bom.csv`, `pcb.step`, and WireViz `.yml` across all target domains (`D-03`). | None — replace hardcoded `"VBUS_24V"` / `load_i >= 0.5` / `"UMBILICAL"` heuristics with explicit `path_role` and WireViz `max_current_a` / `rail` metadata, and guard `.kicad_sch` via `ecad_ownership_mode`. |
| **ECAD & Harness: Domain Electrical Rules & Starter Templates** | **EXTRACT AS PLUGIN** | `sch_builder.py` and `breadboard_builder.py` hardcode `24 V` + `DRV8316` + `AS5048A` + `ESP32-S3-DevKitC-1`. `smart-lighting` requires 5V/12V LED strip DC voltage-drop ($\Delta V$), power-injection, and level-shifter checks; `aero-rc` requires BEC/servo peak brownout & ESC C-rating checks. | `ElectricalRulePlugin`: contributes Stage 4 `verify_electrical(product_root, icd)` checks (e.g., `foc_motor_power`, `led_vdrop_and_injection`, `aero_esc_bec_budget`) and optional starter schematic/breadboard generators. |
| **ECAD: Commercial EDA / `atopile` Tool Adapters** | **DEFER (Too Early)** | Neither existing product nor the 3 immediate expansion domains require Altium, Allegro, or `.ato` compilation; `KiCad 9.x` covers all active workflows. | Deferred until a team brings an existing `.PrjPcb`/`.brd` brownfield board. |
| **Simulation & Physics Backends (Stage 3)** | **EXTRACT AS PLUGIN** | `dynamics_and_fea.py#L433` already diverged between `pan_tilt_v01` (`if tilt_bracket.step:`) and `cart_pole_v01` (`_generic_z_end_bcs`), and unconditionally requires `mujoco`, `gmsh`, and `ccx`. `smart-lighting` (0-DOF) needs enclosed thermal/wattage verification without MuJoCo; `aero-rc` needs low-order polar/BEM aero loads. | `PhysicsBackendPlugin`: composable Stage 3 backends (`mujoco_kinematics`, `calculix_linear_fea`, `enclosed_thermal_budget`, `low_order_aero_polar`), each lazy-loading its solver dependency. |
| **Firmware Build (Stage 5) & Cloud Telemetry Store** | **KEEP IN CORE** | `software_checks/verify.py` (`check_hal_isolation`, `build_native_sil_library`, `run_cppcheck`) and `cloud/app/main.py` are domain-agnostic once `telemetry_wire.{h,c}.j2` and SQLAlchemy `TelemetryRecord` drop hardcoded `pan`/`tilt` fields. | None — replace `pan`/`tilt` with schema-driven `channels[]` in `telemetry_wire.{h,c}.j2` and JSON/Protobuf channel persistence in `cloud/app/main.py`; share a header-only C11 interlock helper (`pf_safety_core.h`). |
| **Plant SiL, Eval Runners & Digital Twin Visualizers (Stage 6)** | **EXTRACT AS PLUGIN** | `pan_tilt` and `cart_pole` already diverge into two 630-line `evals/sil/sil_runner.py` scripts with incompatible ctypes structs while duplicating ~240 LOC of fault/report/MCAP harness. `smart-lighting` needs non-MuJoCo pixel/ABL/thermal SiL + Viser 3D emissive LED visualization; `aero-rc` needs 6-DOF aero plant SiL. | `EvalRunnerPlugin` + standardized C-ABI (`pf_sil_abi.h`): shared core fault/traceability/MCAP harness driving pluggable plant runners (`mujoco_mechanism_sil`, `lighting_pixel_thermal_sil`, `aero_plant_sil`) and Viser scene overlays. |
| **Firmware: Instruction-Level Emulation (`Renode` / `QEMU`)** | **DEFER (Too Early)** | Assessed in `context/phase2/phase_2_emulation_and_spec_review.md` (`R-10`): host C11 HAL runs 8 closed-loop scenarios in `< 2 s`; Xtensa LX7 peripheral emulation adds complexity before physical HAL drivers (`hal_drivers.c`) leave stub stage. | Deferred until physical EVT peripheral drivers stabilize. |
| **MCP Toolboxes & Agent Roles** | **KEEP IN CORE** *(Static Role Servers)* / **DEFER** *(Dynamic Router)* | `infra/mcp/build123d_mcp.py` (6 tools) and `kicad_mcp.py` (7 tools) sit well below the `<= 40` cap (`R-04`). MCP hosts mount stdio servers statically via `mcp.json`. | Rename/extend `build123d_mcp.py` -> `geometry_mcp.py` (~11 read-only tools adding brownfield STEP tree, datum/bore anchor discovery, cavity & wall-thickness checks) + static `mcp.<role>.json` presets. Defer dynamic runtime MCP multiplexing. |

### How Domain Profiles Compose Plugins Cleanly (Zero Heavy Framework)

| Domain Profile (`product_metadata.domain_profile`) | `DomainSpecPlugin` | `GeometryProvider` | `PhysicsBackendPlugin`(s) (Stage 3) | `ElectricalRulePlugin`(s) (Stage 4) | `EvalRunnerPlugin` & Twin Overlay (Stage 6) |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **`mechatronics-motion`** *(default — `pan_tilt_v01`, `cart_pole_v01`)* | `mechatronics_spec` | `build123d_greenfield` *(or `brownfield_step`)* | `mujoco_kinematics`, `calculix_linear_fea` | `foc_actuator_power` | `mujoco_mechanism_sil` + kinematic joint Viser twin |
| **`smart-lighting`** *(0-DOF or articulated lamps/installations)* | `lighting_spec` (`led_strips`, `diffusers`, `optical_thermal`) | `brownfield_step` *(or `build123d_greenfield`)* | `enclosed_thermal_budget` *(+ `mujoco_kinematics` only if `dof > 0`)* | `led_vdrop_and_injection` | `lighting_pixel_sil` (FPS, ABL current cap, thermal derating) + Viser 3D spline RGBW emitter twin |
| **`aero-rc`** *(control surfaces, gimbals, propulsion pods)* | `aero_rc_spec` (`aero_surfaces`, `propulsors`, `cg_margin`) | `brownfield_step` *(or `build123d_greenfield`)* | `low_order_aero_polar`, `mujoco_kinematics`, `calculix_linear_fea` | `aero_esc_bec_budget` | `aero_mujoco_wrench_sil` (hinge moment, thrust/mixer saturation, failsafe) + Viser aero force-vector twin |

---

## 4. Brownfield Designer Workflow Design

### 4.1 What Breaks Today When CAD Is an Input Rather Than an Output

| Current File & Location | Assumption in `v0.3` | Why Brownfield Designer CAD Breaks It |
| :--- | :--- | :--- |
| `factory/workspace.py#L127-L132`, `factory/mcad_checks/verify.py#L27-L34` | Every product has `mcad/**/assembly.py` (`build123d`). | Designer provides `mcad/imported/lamp_shell.step` (or `.FCStd`/`.f3d` exported to `.step`); `verify_stage2_mcad` crashes immediately with `FileNotFoundError`. |
| `factory/mcad_checks/verify.py#L48-L53`, `#L101-L109` | `compute_mcad_tree_sha256` hashes only `*.py` files. | Modifications or silent corruption to `mcad/imported/*.step` go completely undetected by Stage 2 provenance checks. |
| `products/*/mcad/*/assembly.py#L510` | `COL_<link>.stl` is generated via `combined.convex_hull`. | Taking `.convex_hull` of a hollow designer shell turns its internal electronics/actuator cavity into a solid collision volume, breaking internal packaging and joint sweeps. |
| `factory/mcad_checks/verify.py#L187-L205` | PCB clearance checks `base_housing.step` vs. `pcb.step` translated to `(0, 0, pcb_z)`. | Designer cavities may be tilted, off-center, non-rectangular (`Edge.Cuts` polygon), and named after industrial design parts (`shade_lower.step`). |
| `factory/sim/dynamics_and_fea.py#L25-L27` | Hardcodes `Al_6061_T6` material and has zero thermal/wall checks. | Designer shells are frequently 3D-printed (`PLA`, `PETG`, `SLS PA12`), injection-molded `PC/ABS`, or wood/acrylic—vulnerable to thin walls and enclosed LED/driver heat softening. |
| `factory/iterate/engine.py#L351-L361` | Spec changes rebuild and resize outer CAD geometry to fit. | In designer-first workflows, **the outer Class-A aesthetic surface is frozen**; increasing battery/PCB size or LED wattage must trigger a *cavity-interference or thermal gate failure*, never mutate the outer form. |

### 4.2 End-to-End Brownfield Data Flow

```mermaid
flowchart TD
    subgraph Authoring["Authoring Plane (Interactive Workstation + Read-Only MCP)"]
        CADIn["Designer CAD Drop<br/>mcad/imported/master_shell.step<br/>(Immutable Git-LFS, SHA-256 Pinned)"]
        Brief["Designer Integration Brief<br/>(LED rib channel, servo hinge,<br/>PCB + battery cavity, USB-C port)"]
        MCPInsp["geometry_mcp.py Inspection<br/>(XCAF sub-bodies, bores, planes,<br/>void volumes, ray-cast thickness)"]
        Bind["spec/geometry_bindings.yaml +<br/>spec/icd.yaml (SSOT)"]
        DerivedPy["mcad/derived/internal_mounts.py<br/>(build123d carrier brackets,<br/>LED clips, opt-in port cutouts)"]
        CADIn --> MCPInsp
        Brief --> MCPInsp
        MCPInsp --> Bind
        Bind --> DerivedPy
    end

    subgraph Verification["Verification Plane (Headless Deterministic Linux CI)"]
        Provider["GeometryProvider: brownfield_step<br/>1. Verify master_shell.step SHA-256<br/>2. Resolve anchors & measure splines<br/>3. Build derived mounts/inserts<br/>4. Verify 0 outer Class-A bleedthrough"]
        Stage2B["Stage 2B Brownfield DFM Gates<br/>- Watertight B-Rep & min wall thickness<br/>- 6-DOF PCB/battery/COTS keep-in fit<br/>- Spline bend radius & pinch clearance<br/>- USB-C plug insertion vector sweep"]
        Bundle["Normalized Geometry Bundle<br/>artifacts/mcad/mass_properties.json (v0.2)<br/>+ *.step, *.stl, COL_*.stl, pcb_outline.dxf"]
        Downstream["Downstream Stages 3-6<br/>- Stage 3: Thermal / MuJoCo / CalculiX<br/>- Stage 4: KiCad Edge.Cuts, WireViz & V-drop<br/>- Stage 5: C11 Firmware & Wire Codec<br/>- Stage 6: Closed-Loop SiL & Viser 3D Twin"]

        CADIn --> Provider
        Bind --> Provider
        DerivedPy --> Provider
        Provider --> Stage2B
        Stage2B --> Bundle
        Bundle --> Downstream
    end
```

### 4.3 Four Pillars of the Brownfield CAD Architecture

#### 1. Unified Geometry Output Contract (`artifacts/mcad/mass_properties.json` `v0.2`)
Both `build123d_greenfield` and `brownfield_step` compile into the **exact same neutral artifact directory (`artifacts/mcad/`)**, preserving 100% of existing `v0.1` keys (`parts`, `joint_frames`, `collision_hulls`, `assembly_bbox_mm`, `total_dry_mass_kg`, `interferences`) while adding four additive fields:
- **`geometry_mode`**: `"greenfield_code"` | `"brownfield_assisted"`
- **`upstream_inputs`**: `[{path: "mcad/imported/master_shell.step", sha256: "...", locked: true}]` — Stage 2 fails if the binary STEP file drifts from its pinned hash without an explicit re-bind.
- **`parts[].provenance_role`**: `"designer_immutable"` | `"factory_generated"` | `"cots_readonly"` (plus explicit `material` thermal/structural properties `yield_mpa`, `max_service_temp_c`).
- **`semantic_frames`**: Generalizes `joint_frames` across all physical interfaces in canonical SI (`mm`, `deg`):
  - `JNT_<id>`: 6-DOF hinge/slider origin + axis + parent/child links.
  - `MNT_<id>`: 6-DOF mounting datum (`origin_mm`, `x_axis`, `z_axis`, `keep_in_bbox_mm`, `max_component_height_mm`, optional `outline_dxf` for non-rectangular PCBs).
  - `PORT_<id>`: External connector/sensor aperture datum (`origin_mm`, `outward_normal`, `plug_swept_bbox_mm`).
  - `CHN_<id>`: 3D routing channel (`waypoints_mm`, `arc_length_mm`, `min_bend_radius_mm`, `cross_section_mm`)—automatically feeding **exact cable/strip lengths** into Stage 4 WireViz and LED pixel-count / voltage-drop verification.

#### 2. Intent-to-Geometry Binding (`spec/geometry_bindings.yaml`)
Because raw STEP files frequently lack semantic metadata (`R-08`)—and raw OpenCASCADE face/edge integer indices (`Face_42`) break whenever a designer tweaks an unrelated fillet—intent binding uses a **3-Tier Deterministic Selector Contract** compiled into `spec/geometry_bindings.yaml`:
1. **Tier 1 — Native XCAF / CAD Label Match:** Matches named STEP sub-shapes or datum frames (`label_glob: "CAV_base*"` or `"JNT_hinge*"`) exported from FreeCAD (`LCS_*`), Fusion, or SolidWorks.
2. **Tier 2 — Spatial-Geometric Signature Selector (Primary Brownfield Mechanism):** In the Authoring Plane, the agent inspects the imported STEP via `geometry_mcp.py` (`inspect_step_anchors`) and records a topological-invariant geometric query—e.g., *"cylindrical bore of radius `4.0 ± 0.15 mm` coaxial with `[0, 1, 0]` nearest `[0, 0, 115] mm`"* or *"interior upward planar face (`normal ≈ [0, 0, 1]`, `area >= 3500 mm²`) nearest `[0, 0, 6] mm`"*. Headless OpenCASCADE (`build123d`) re-evaluates these selectors deterministically in CI and fails closed (`ambiguous_anchor_selector` or `missing_anchor_selector`) if a designer revision invalidates the feature.
3. **Tier 3 — Datum-Relative 6-DOF Transform:** Explicit `(origin_mm, euler_deg)` relative to the locked shell datum, guarded by `upstream_sha256` and shell bounding-box assertions.

```yaml
# Example: products/halo_lamp_v01/spec/geometry_bindings.yaml
apiVersion: cpf.geometry_bindings/v0.1
kind: BrownfieldGeometryBindings
upstream_sources:
  - id: outer_shade
    path: "mcad/imported/halo_lamp_shade.step"
    sha256: "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
    link_name: base
    material: PLA_MATTE
    density_kg_m3: 1240.0
    max_service_temp_c: 55.0
    integration_mode: internal_insert # Never mutates halo_lamp_shade.step

anchors:
  - id: MNT_controller_pcb
    kind: mount_plane
    source_id: outer_shade
    selector:
      surface_type: plane
      normal: [0.0, 0.0, 1.0]
      normal_tol_deg: 2.0
      near_point_mm: [0.0, 0.0, 8.0]
      min_area_mm2: 3200.0
    keep_in_envelope_mm: [64.0, 48.0, 18.0]
    binds_to_icd: "mechanical_interfaces.mounting_patterns[controller_pcb_mount]"

  - id: PORT_usb_c_power
    kind: external_port
    source_id: outer_shade
    selector:
      label_or_near_point_mm: [-58.0, 0.0, 14.0]
      outward_normal: [-1.0, 0.0, 0.0]
    aperture_mm: [9.4, 3.6]
    plug_overmold_clearance_mm: [12.8, 6.8, 24.0]

  - id: CHN_spiral_led_rib
    kind: routing_spline
    source_id: outer_shade
    selector:
      edge_chain_near_waypoints_mm: [[45.0, 0.0, 30.0], [0.0, 45.0, 95.0], [-45.0, 0.0, 160.0]]
    cross_section_mm: [10.5, 4.0]   # 10 mm IP20 SK6812 FPC strip + clip
    min_bend_radius_mm: 15.0
    binds_to_icd: "extensions.lighting.led_channels[main_spiral]"
```

#### 3. Non-Destructive Ownership Boundary ("Immutable Shell + Derived Overlay")
- **Quarantined Input Directory (`mcad/imported/`):** Treated as immutable upstream input (never modified by `factory mcad build` or `factory iterate`).
- **Default `internal_insert` Mode:** `mcad/derived/internal_carrier.py` constructs drop-in/bonded PCB carrier trays, servo cradles, and snap-in LED channel clips conformal to the inner surface of `master_shell.step` (`carrier_solid - master_shell.offset_3d(0.25)`), leaving the designer's CAD file 100% untouched.
- **Opt-In `derived_shell_modifier` Mode (for 3D-printed/machined shells needing port apertures or fused bosses):** Reads `mcad/imported/master_shell.step` and writes `artifacts/mcad/shell_derived.step`. **Stage 2 Exterior Class-A Protection Gate** boolean-diffs all exterior boundary faces of `shell_derived.step` against `master_shell.step` outside the declared `PORT_*` aperture bounding boxes and fails (`exterior_class_a_bleedthrough`) if any internal boss, screw hole, or LED channel pierces or distorts the designer's outer surface.
- **Concavity-Preserving Collision Hulls:** For any link containing parts with `provenance_role: "designer_immutable"` and internal cavities/moving child links, `brep_bundle.py` replaces single `.convex_hull` with multi-part convex decomposition (wall-slab sub-hulls / `CoACD` fallback) so internal joints move freely inside hollow housings.

#### 4. Stage 2B Validation Gates for Brownfield Inputs
1. **Manifold & Residual Wall-Thickness Gate:** Verifies imported solids are closed watertight B-Reps (`is_valid`) and performs surface-normal ray-casting across shell faces and derived channel/pocket floors to enforce `min_wall_thickness_mm >= material_min_wall_mm` (e.g., `>= 1.6 mm` for FDM/SLS polymers, `>= 1.2 mm` residual skin behind internal wire channels).
2. **6-DOF Keep-In & Swept Volume Interference Gate:** Transforms `artifacts/ecad/pcb.step` (+ top component keep-out height prism), battery pack solids (+ `8%` LiPo swell margin), and COTS actuators (`mcad/vendor/*.step`) into their resolved `MNT_*` 6-DOF frames and asserts `0.0 mm³` boolean overlap against the shell and across full joint sweeps.
3. **3D Channel Routing & Bend-Radius Gate:** Sweeps the declared cable/FPC cross-section along `CHN_*` splines, checking `curvature_radius_mm >= min_bend_radius_mm` (preventing cracked FPC LED strips or pinched coaxial cables) and checking zero intersection with moving joint envelopes.
4. **Enclosed Thermal & Polymer Softening Gate (Stage 2B / Stage 3 `enclosed_thermal_budget`):** Computes steady-state internal air/wall temperature rise from enclosed electrical dissipation ($P_{\text{diss}} = P_{\text{LED,heat}} + P_{\text{reg,loss}} + P_{\text{MCU}}$) over external shell surface area $A_{\text{ext}}$ (`surface_area_mm2` already in `mass_properties.json`!) and checks minimum emitter-to-wall clearance, failing if $T_{\text{wall,est}} > 0.80 \times T_{\text{service,max}}$ (catching e.g. a `25 W` LED strip melting an unvented `55 °C` PLA designer shade).
5. **External Port Plug-Boot & Assembly Insertion Gate:** Sweeps `plug_overmold_clearance_mm` outward along `PORT_*` `outward_normal` to guarantee a real USB-C / XT30 connector plug is not obstructed by a recessed designer bezel.

---

## 5. Minimal Plugin Interface Specs & Target Repo Layout

Only the **four approved `EXTRACT AS PLUGIN` seams** are specified below, written in the repository's existing Python 3.12 (`mypy --strict`, `Pydantic v2`, `@dataclass(frozen=True)`, `typing.Protocol`) and C11 conventions—requiring **zero external plugin framework**.

### 5.1 Unified Diagnostics & Core Plugin Protocols (`factory/core/diagnostics.py` & `factory/plugins/contracts.py`)

```python
"""Minimal typed contracts for Phase 4 Physical Factory plugins (`mypy --strict`)."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Literal, Protocol

from pydantic import BaseModel, ConfigDict

from factory.icd.models import ICDDocument

Severity = Literal["error", "warning"]
GeometryMode = Literal["greenfield_code", "brownfield_assisted"]


@dataclass(frozen=True)
class GateIssue:
    """Canonical verification finding shared across Stages 1-6 and all plugins."""

    stage: int
    plugin_id: str
    category: str
    message: str
    severity: Severity = "error"
    artifact_path: str | None = None


@dataclass(frozen=True)
class StageGateReport:
    stage: int
    passed: bool
    issues: tuple[GateIssue, ...] = ()
    metrics: dict[str, Any] = field(default_factory=dict)
    artifacts: tuple[str, ...] = ()


class DomainExtensionModel(BaseModel):
    """Base Pydantic v2 model for `spec/icd.yaml` -> `extensions.<domain_id>`."""

    model_config = ConfigDict(extra="forbid")


# --- Seam 1: ICD Domain Extension & Stage 1 Codegen ---
class DomainSpecPlugin(Protocol):
    plugin_id: str
    extension_key: str  # Key under `icd.extensions`, e.g. "mechatronics", "lighting", "aero"
    schema_model: type[DomainExtensionModel]

    def validate_icd(self, icd: ICDDocument, ext: DomainExtensionModel) -> list[GateIssue]: ...

    def render_stage1_artifacts(
        self, icd: ICDDocument, ext: DomainExtensionModel, icd_sha256: str
    ) -> dict[str, str]:
        """Return `{relative_product_path: rendered_text}` checked for drift in Stage 1."""
        ...


# --- Seam 2: Stage 2 Greenfield & Brownfield Geometry Providers ---
class GeometryProvider(Protocol):
    plugin_id: str
    supported_modes: tuple[GeometryMode, ...]

    def compute_source_fingerprint(self, product_root: Path) -> dict[str, str]:
        """Return deterministic SHA-256 map of code scripts and/or locked imported STEP files."""
        ...

    def build_or_ingest(
        self, product_root: Path, out_dir: Path | None = None
    ) -> tuple[dict[str, Any], list[GateIssue]]:
        """Produce normalized `mass_properties.json` (v0.2) + STEP/STL/COL_* bundle."""
        ...


# --- Seam 3: Stage 4 Domain Electrical Rules & Optional Starter Templates ---
class ElectricalRulePlugin(Protocol):
    plugin_id: str

    def verify_electrical(
        self, product_root: Path, icd: ICDDocument, sim_Context: dict[str, Any]
    ) -> list[GateIssue]:
        """Run domain checks (e.g., LED strip DC voltage drop, ESC/BEC budget, FOC sizing)."""
        ...


# --- Seam 4A: Stage 3 Composable Physics & Thermal Backends ---
class PhysicsBackendPlugin(Protocol):
    plugin_id: str

    def run_analysis(self, product_root: Path, icd: ICDDocument) -> StageGateReport:
        """Execute headless solver (MuJoCo, CalculiX, Enclosed Thermal, Low-Order Aero)."""
        ...

    def verify_committed_artifacts(
        self, product_root: Path, icd: ICDDocument, expected_icd_sha: str
    ) -> StageGateReport:
        """Fast local verification against committed neutral JSON/MJCF/INP artifacts."""
        ...


# --- Seam 4B: Stage 6 Closed-Loop Plant SiL & Digital Twin Runner ---
class EvalRunnerPlugin(Protocol):
    plugin_id: str

    def run_sil_suite(self, product_root: Path, icd: ICDDocument) -> StageGateReport: ...

    def create_viser_bridge(self, product_root: Path, icd: ICDDocument) -> Any:
        """Return live C-ABI controller + Viser 3D scene overlay (kinematic frames or LEDs)."""
        ...
```

### 5.2 Standardized Vectorized Firmware SiL C-ABI (`factory/icd/templates/pf_sil_abi.h.j2`)
Eliminates `PanTiltInputs` vs. `CartPoleInputs` and the hardcoded `pan`/`tilt` wire codec while supporting N-DOF mechanisms, 0-DOF LED pixel buffers, and N-servo aero mixers:

```c
/* AUTO-GENERATED BY STAGE 1 (`pf_sil_abi.h`) — UNIFIED HOST-HAL SIL C-ABI (`pf_sil_v1`) */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PF_STATE_DIM ({{ icd_state_dim }}U)       /* e.g. 2*N_DOF or sensor channel count */
#define PF_ACTUATOR_DIM ({{ icd_actuator_dim }}U) /* N_actuated joints or PWM/ESC channels */
#define PF_PIXEL_BUF_BYTES ({{ icd_pixel_bytes }}U) /* 4 * N_leds for smart-lighting, else 0 */

typedef struct {
    float dt_s;
    uint32_t mode;
    float state_pos[PF_STATE_DIM > 0 ? PF_STATE_DIM : 1];
    float state_vel[PF_STATE_DIM > 0 ? PF_STATE_DIM : 1];
    float targets[PF_ACTUATOR_DIM > 0 ? PF_ACTUATOR_DIM : 1];
    float channel_currents_a[PF_ACTUATOR_DIM > 0 ? PF_ACTUATOR_DIM : 1];
    float bus_voltage_v;
    float pcb_temp_c;
    uint32_t comm_crc_errors;
    uint32_t digital_inputs_mask; /* Bit 0: ESTOP_OK, Bits 1..N: endstops/interlocks */
    bool heartbeat_valid;
    bool clear_latched_faults;
} pf_sil_in_t;

typedef struct {
    float efforts[PF_ACTUATOR_DIM > 0 ? PF_ACTUATOR_DIM : 1];
    uint8_t pixel_rgbw[PF_PIXEL_BUF_BYTES > 0 ? PF_PIXEL_BUF_BYTES : 1];
    int32_t active_fault;
    bool safety_enabled;
    bool limit_clamped;
} pf_sil_out_t;

void pf_sil_init(void);
void pf_sil_step(const pf_sil_in_t *in, pf_sil_out_t *out);
```

### 5.3 Declarative Domain Profile Composition (`factory/plugins/profiles.py`)
No dynamic metaclass magic or third-party framework—just an immutable Python registry mapping `product_metadata.domain_profile` (defaulting to `"mechatronics-motion"`) to concrete plugin instances:

```python
@dataclass(frozen=True)
class DomainProfile:
    profile_id: str
    spec_plugin_id: str
    default_geometry_provider_id: str
    physics_backend_ids: tuple[str, ...]
    electrical_rule_ids: tuple[str, ...]
    eval_runner_id: str
    impacted_stages_by_section: dict[str, tuple[int, ...]]


BUILTIN_PROFILES: dict[str, DomainProfile] = {
    "mechatronics-motion": DomainProfile(
        profile_id="mechatronics-motion",
        spec_plugin_id="mechatronics_spec",
        default_geometry_provider_id="build123d_greenfield",
        physics_backend_ids=("mujoco_kinematics", "calculix_linear_fea"),
        electrical_rule_ids=("foc_actuator_power",),
        eval_runner_id="mujoco_mechanism_sil",
        impacted_stages_by_section={
            "mechanical_interfaces": (1, 2, 3, 6),
            "kinematic_chain": (1, 2, 3, 5, 6),
            "electrical_architecture": (1, 4, 5, 6),
            "software_contracts": (1, 5, 6),
            "verification_targets": (1, 2, 3, 4, 5, 6),
        },
    ),
    "smart-lighting": DomainProfile(
        profile_id="smart-lighting",
        spec_plugin_id="lighting_spec",
        default_geometry_provider_id="brownfield_step",
        physics_backend_ids=("enclosed_thermal_budget",),
        electrical_rule_ids=("led_vdrop_and_injection",),
        eval_runner_id="lighting_pixel_sil",
        impacted_stages_by_section={
            "mechanical_interfaces": (1, 2, 3),
            "extensions.lighting": (1, 2, 3, 4, 5, 6),
            "electrical_architecture": (1, 3, 4, 5, 6),
            "software_contracts": (1, 5, 6),
        },
    ),
    "aero-rc": DomainProfile(
        profile_id="aero-rc",
        spec_plugin_id="aero_rc_spec",
        default_geometry_provider_id="brownfield_step",
        physics_backend_ids=("low_order_aero_polar", "mujoco_kinematics", "calculix_linear_fea"),
        electrical_rule_ids=("aero_esc_bec_budget",),
        eval_runner_id="aero_mujoco_wrench_sil",
        impacted_stages_by_section={
            "mechanical_interfaces": (1, 2, 3, 6),
            "kinematic_chain": (1, 2, 3, 5, 6),
            "extensions.aero": (1, 3, 4, 6),
            "electrical_architecture": (1, 4, 5, 6),
        },
    ),
}
```

### 5.4 Proposed Target Repository Directory Layout

```text
.
├── context/
│   ├── foundation/factory-spec.yaml         # Reconciled v0.2 (0-DOF profiles, brownfield mode, aero scope note)
│   └── phase0..phase4/                      # Sequential decision & risk checkpoints
├── docs/
│   ├── architecture/
│   │   └── phase3-plugin-assessment.md      # This architectural assessment & Phase 4 RFC
│   └── learning/                            # Engineering deep-dive curriculum
├── factory/
│   ├── cli.py                               # Profile-dispatched Typer CLI (backwards-compatible UX)
│   ├── workspace.py                         # ProductContext (+ mcad/imported, mcad/derived, geometry_bindings)
│   ├── core/
│   │   ├── diagnostics.py                   # Canonical GateIssue & StageGateReport
│   │   └── provenance.py                    # Unified SHA-256 code + binary STEP/LFS fingerprinting
│   ├── icd/                                 # Core SI schema, pin/bus conflict checks, generic N-channel codegen
│   │   └── templates/                       # icd_pins.h.j2, icd_limits.h.j2, pf_sil_abi.h.j2, telemetry_wire.*
│   ├── mcad_checks/
│   │   ├── brep_bundle.py                   # Shared mass/inertia, 6-DOF interference, convex/concave hulls
│   │   ├── brownfield_dfm.py                # Stage 2B wall-thickness, cavity fit, bend-radius, plug-vector gates
│   │   └── verify.py                        # Normalized mass_properties.json (v0.2) & Class-A protection gate
│   ├── ecad_checks/                         # Core kicad-cli ERC/DRC, netlist diff, V/I/P derating, release gate
│   ├── software_checks/                     # HAL isolation, native C11 shared-lib builder, generic proto3 roundtrip
│   ├── evals/
│   │   └── sil_harness.py                   # Shared fault-injection matrix, MCAP logger, N-channel SVG, traceability
│   ├── iterate/                             # Profile-aware ICD diff, HITL trigger detector, ledger engine
│   └── plugins/                             # Lightweight in-tree plugin implementations (zero external framework)
│       ├── contracts.py                     # DomainSpecPlugin, GeometryProvider, ElectricalRulePlugin, Physics, Eval
│       ├── profiles.py                      # Declarative DomainProfile definitions
│       ├── registry.py                      # Static + optional entry_points lookup
│       ├── geometry/
│       │   ├── build123d_greenfield.py      # Wraps mcad/**/assembly.py
│       │   └── brownfield_step.py           # Ingests mcad/imported/*.step + spec/geometry_bindings.yaml
│       ├── domains/
│       │   ├── mechatronics/                # MuJoCo kinematics, CalculiX C3D10 FEA, FOC power rules, mechanism SiL
│       │   ├── lighting/                    # LED strip schema, enclosed thermal budget, DC V-drop, Viser RGBW twin
│       │   └── aero_rc/                     # Low-order polar/BEM loads, ESC/BEC budget, 6-DOF wrench SiL (optional)
│       └── firmware_common/
│           └── pf_safety_core.h             # Header-only C11 reusable E-Stop/UVLO/CRC/watchdog state machine
├── cloud/
│   ├── app/main.py                          # Multi-product N-channel Protobuf/JSON telemetry & command persistence
│   └── twin/                                # Generic Viser 3D digital twin + pluggable scene overlays & MCAP writer
├── infra/
│   ├── docker/                              # Headless Verification Plane container (`Dockerfile.verify`)
│   └── mcp/
│       ├── geometry_mcp.py                  # 11 read-only tools: build123d + brownfield STEP anchor/wall inspector
│       ├── kicad_mcp.py                     # 7 strict read-only KiCad 9 IPC tools
│       └── mcp.example.json
└── products/
    ├── pan_tilt_v01/                        # Greenfield mechatronics-motion reference (0 regressions)
    ├── cart_pole_v01/                       # Greenfield underactuated mechatronics-motion reference (0 regressions)
    └── <future_brownfield_product>/
        ├── spec/                            # icd.yaml, geometry_bindings.yaml, requirements.yaml, contracts/
        ├── mcad/
        │   ├── imported/                    # READ-ONLY designer STEP files (Git-LFS, SHA-256 locked)
        │   └── derived/                     # Factory-generated internal carriers, brackets, opt-in cutouts
        └── ...
```

---

## 6. Phased Refactor Plan (Phase 4: "Refactor & Architecture Refinement")

Every milestone below is PR-sized, ordered by highest risk-reduction and leverage first, and **must leave both `pan_tilt_v01` and `cart_pole_v01` 100% green** before merging.

### Milestone `PR-4.1`: P0 Bug/Leak Elimination & Shared Core Helpers (Zero Schema Changes)
- **Scope:**
  1. Fix `factory/mcad_checks/verify.py` (`P4-R01`) to resolve `enclosure_part` and 6-DOF `MNT_controller_pcb` pose from `mass_properties.json` so `cart_pole_v01` (`rail_base.step`) actually runs MCAD–ECAD PCB interference checks.
  2. Generalize `telemetry_wire.{h,c}.j2`, `factory/software_checks/verify.py`, `cloud/app/main.py`, and `cloud/twin/mcap_logger.py` (`P4-R02`) from hardcoded `pan`/`tilt` to schema-driven `channels[]` while preserving proto3 wire-tag backwards compatibility for `pan_tilt_v01` and `cart_pole_v01` (enabling Stage 5 FastAPI contract tests on `cart_pole_v01` too).
  3. Add `ecad_ownership_mode: "generated" | "human_authored"` (`P4-R03`) so `factory iterate` never overwrites human-authored `.kicad_sch` files, and replace WireViz cable-ID substring guessing (`P4-R06`) with explicit cable current/rail metadata (with legacy fallback).
  4. Extract duplicated MCAD B-Rep/inertia/hull helpers into `factory/mcad_checks/brep_bundle.py` and shared SiL fault/report/SVG/MCAP helpers into `factory/evals/sil_harness.py` (`P4-R07`), deleting ~500 duplicated lines across `pan_tilt_v01` and `cart_pole_v01` and aligning `cart_pole_v01/firmware/platformio.ini` (`env:native`).
- **Verification Commands:**
  ```bash
  uv run factory compile -p pan_tilt_v01 && uv run factory compile -p cart_pole_v01
  uv run factory verify --all
  uv run pytest -v
  uv run ruff check factory cloud infra products tests
  uv run mypy factory tests
  ```

### Milestone `PR-4.2`: Unified Diagnostics, `DomainProfile` Registry & `DomainSpecPlugin` Seam
- **Prerequisite:** Explicit user approval of `context/foundation/factory-spec.yaml` `icd_contract` 0-DOF domain reconciliation (`P4-D01`).
- **Scope:**
  1. Introduce `factory/core/diagnostics.py` (`GateIssue`, `StageGateReport`) and `factory/plugins/{contracts,profiles,registry}.py`.
  2. Extract `mechatronics_spec` (`DomainSpecPlugin`) so `product_metadata.domain_profile` defaults to `"mechatronics-motion"` (zero changes required in existing product `icd.yaml` files) while enabling `extensions.<domain>` and `degrees_of_freedom: 0` for non-kinematic profiles.
  3. Refactor `factory/cli.py` and `factory/iterate/engine.py` to dispatch stage validators and section-to-stage impact maps from the resolved `DomainProfile`.
- **Verification Commands:**
  ```bash
  uv run factory verify --all
  uv run factory diff -p pan_tilt_v01 && uv run factory diff -p cart_pole_v01
  uv run pytest -v tests/test_stage1_icd.py tests/test_phase3_multiproduct_and_iterate.py
  uv run ruff check factory cloud infra products tests && uv run mypy factory tests
  ```

### Milestone `PR-4.3`: `GeometryProvider` Seam, Brownfield STEP Ingestor & Authoring MCP Upgrade
- **Scope:**
  1. Extract `build123d_greenfield` (`factory/plugins/geometry/build123d_greenfield.py`) behind `GeometryProvider`.
  2. Implement `brownfield_step` (`factory/plugins/geometry/brownfield_step.py`), `spec/geometry_bindings.yaml` Pydantic models, 3-tier anchor resolution (XCAF label -> spatial-geometric B-Rep signature -> SHA-locked transform), concavity-preserving collision hulls (`P4-R04`), and Stage 2B brownfield DFM checks (`factory/mcad_checks/brownfield_dfm.py`: wall thickness, 6-DOF cavity keep-in, spline bend radius, plug insertion vector, exterior Class-A zero-bleedthrough gate).
  3. Extend `infra/mcp/build123d_mcp.py` -> `geometry_mcp.py` (keeping `build123d_mcp.py` shim for existing configs, `<= 12` read-only tools `<= 40` cap) with `inspect_step_tree`, `discover_geometric_anchors`, `check_shell_wall_thickness`, and `verify_cavity_fit`.
- **Verification Commands:**
  ```bash
  docker compose -f infra/docker/docker-compose.verify.yml run --rm verify \
    bash -c "factory mcad build -p pan_tilt_v01 && factory mcad build -p cart_pole_v01 && factory verify --all && pytest -v"
  uv run pytest -v tests/test_mcp_servers.py
  uv run mypy factory tests
  ```

### Milestone `PR-4.4`: `PhysicsBackendPlugin`, `ElectricalRulePlugin` & Vectorized C-ABI `EvalRunnerPlugin`
- **Scope:**
  1. Extract `mujoco_kinematics` and `calculix_linear_fea` into `factory/plugins/domains/mechatronics/`, upgrading FEA (`P4-R05`) to read part-specific material yield/modulus from `mass_properties.json`, support quadratic `C3D10` elements (`gmsh` order 2), and bind BCs to named mounting bore selectors rather than `if tilt_bracket.step:` / `_generic_z_end_bcs`; generalize `factory/sim/calibrate.py` to support prismatic (`m/s`, `N`) joints.
  2. Extract `foc_actuator_power` (`ElectricalRulePlugin`) and add DC wire/strip voltage-drop calculator (`factory/ecad_checks/`).
  3. Generate `pf_sil_abi.h` in Stage 1, migrate `pan_tilt_v01` and `cart_pole_v01` host bridges + `mujoco_mechanism_sil` to `EvalRunnerPlugin` (preserving all 8/8 nominal + fault scenarios per product), and add reusable `pf_safety_core.h`.
- **Verification Commands:**
  ```bash
  docker compose -f infra/docker/docker-compose.verify.yml run --rm verify \
    bash -c "factory sim run -p pan_tilt_v01 && factory sim run -p cart_pole_v01 && factory verify --all && pytest -v"
  uv run factory eval hil -p pan_tilt_v01 --dry-run
  uv run factory eval hil -p cart_pole_v01 --dry-run
  ```

### Milestone `PR-4.5`: Multi-Domain & Brownfield Reference Proof (`smart-lighting` Slice)
- **Scope:**
  1. Implement `lighting_spec`, `enclosed_thermal_budget` (`PhysicsBackendPlugin`), `led_vdrop_and_injection` (`ElectricalRulePlugin`), and `lighting_pixel_sil` + Viser 3D spline RGBW emitter overlay (`EvalRunnerPlugin`).
  2. Validate end-to-end with an automated brownfield reference fixture/product ingesting a locked designer lamp shell `.step` + `geometry_bindings.yaml` (`5 V` SK6812 strip along inner rib + `ESP32-S3` carrier insert + USB-C port aperture + thermal/voltage-drop gates + C11 pixel/ABL firmware + Viser twin) while asserting zero regressions across `pan_tilt_v01` and `cart_pole_v01`.
- **Verification Commands:**
  ```bash
  docker compose -f infra/docker/docker-compose.verify.yml run --rm verify \
    bash -c "factory verify --all && pytest -v && ruff check factory cloud infra products tests && mypy factory tests"
  ```

---

## 7. Approval Request (Next Step)

Per **READ-ONLY ASSESSMENT FIRST** governance, **no existing source, schema, product, or configuration files have been modified**.

To proceed into **Phase 4 (`v0.4` — Refactor & Architecture Refinement)** implementation, please confirm:
1. Approval of the **4 plugin seams** (`DomainSpecPlugin`, `GeometryProvider`, `ElectricalRulePlugin`, `PhysicsBackendPlugin` + `EvalRunnerPlugin`) and the **KEEP IN CORE / DEFER** boundaries in Section 3.
2. Approval of the **3 additive `context/foundation/factory-spec.yaml` reconciliations** flagged in Section 1 (0-DOF domain ICD profiles, `brownfield_assisted` immutable-shell ownership mode, and low-order polar/BEM aero scope boundary excluding 3D CFD).
3. Whether you want to execute **`PR-4.1` -> `PR-4.5`** sequentially starting with **`PR-4.1` (P0 leak/bug fixes & shared MCAD/SiL deduplication)**, and which new domain slice (`smart-lighting` brownfield lamp vs. `aero-rc` mechanism) you want prioritized as the `PR-4.5` reference proof.
