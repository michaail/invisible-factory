# Physical Factory — Local Antigravity Agent Configuration

This repository implements the **Cyber-Physical Product Factory** (`ProductFactorySpec`). Follow the context hierarchy, phase checkpoint workflow, and governance rules below on every task.

## 1. Authoritative Project Sources

### Primary Source of Truth
- **`context/foundation/factory-spec.yaml`** is the main source specification for the entire project.
- It defines the binding baseline for:
  - Project scope (included vs. explicitly excluded domains)
  - Core architectural invariants (downstream `spec/icd.yaml` SSOT, canonical SI units, Git/Git-LFS, Authoring vs. Verification execution planes)
  - Bring-Your-Own-Tool (BYOT) adapters & MCP registry (MCAD, ECAD, mechanics simulation, embedded/cloud software, SiL/HiL)
  - Canonical Interface Control Document (`spec/icd.yaml`) schema contract
  - Six-stage deterministic pipeline and blocking verification gates
  - Human-in-the-loop (HITL) governance and agent autonomy boundaries

### Phase Checkpoints (`phase<N>/`)
- Directories named **`phase<N>/`** (conventionally located at `context/phase<N>/`, e.g., `context/phase0/`, `context/phase1/`, ..., or any `phase<N>/` directory in the repository) serve as **checkpoint-based phase records**.
- Each `phase<N>/` directory captures that phase's:
  - Architectural & technical **triages** (decision logs `D-XX`, prioritized risk registers `R-XX`)
  - **Specification clarifications** and concrete scoping decisions (e.g., pilot product selection, locked toolchains)
  - Readiness checklists and **Go/No-Go exit criteria** required before advancing to `phase<N+1>/`

## 2. Mandatory Context Loading Protocol

Before proposing designs, editing specifications, writing code, or configuring adapters/CI:
1. **Read `context/foundation/factory-spec.yaml`** to ground decisions in the authoritative factory specification.
2. **Inspect all `phase<N>/` directories** (starting with `context/phase*/`) in ascending numerical order (`phase0`, `phase1`, ...):
   - Identify the current active phase (the latest `phase<N>/` whose exit criteria are not yet fully satisfied).
   - Carry forward all **locked decisions** and **specification clarifications** from completed and active phases.
   - Respect open `P0`/`P1` risks and unresolved triage items before assuming an architectural choice is settled.

## 3. Source Precedence & Reconciliation

1. **`context/foundation/factory-spec.yaml` invariants and HITL governance** are binding project baselines.
2. **Latest locked `phase<N>/` checkpoint decisions and clarifications** concretize open options left flexible in `factory-spec.yaml` (for example, locking `D-01`–`D-06` in `context/phase0/`).
3. **Never silently override `factory-spec.yaml`**: if a phase clarification or task request conflicts with an invariant, excluded scope, or pipeline gate in `factory-spec.yaml`, stop and flag the discrepancy explicitly so the user can reconcile either the phase doc or `factory-spec.yaml`.
4. **Product-level SSOT (`spec/icd.yaml`)**: once materialized, `spec/icd.yaml` is the single source of truth for the target product and must conform to `icd_contract` in `factory-spec.yaml`.

## 4. Non-Negotiable Architectural & HITL Guardrails

- **Canonical SI Units**: Always use `mm`, `kg`, `deg`, `Nm`, `N`, `V`, `A`, `Hz`. Normalize tool-specific units (such as Fusion `cm`) at the adapter boundary.
- **Plane Separation**: Keep desktop-bound MCP authoring tools (`autodesk_fusion`, live KiCad IPC) strictly in the **Authoring Plane**. The **Verification Plane** (headless CI) must operate exclusively on Git-tracked neutral artifacts (`STEP`, `mass_properties.json`, `.kicad_pcb`, `netlist.xml`, `MJCF`).
- **One-Way MCAD Ownership**: Never round-trip arbitrary GUI CAD edits back into `build123d` Python code.
- **Scoped MCP Toolboxes**: Keep mounted MCP tools filtered to `<= 40` tools per agent role, defaulting to read-only where supported.
- **Explicit Human Approval Required** (per `governance.agent_autonomy.requires_explicit_human_approval` in `factory-spec.yaml`):
  - Write mutations to a live Fusion or KiCad session
  - Committing PCB layouts for high-current or RF nets
  - Waiving any DRC, ERC, or FEA warning
  - Triggering physical HIL actuator motion on unverified firmware
  - Releasing a manufacturing package (`STEP`, Gerbers, BOM, Pick-and-Place)
