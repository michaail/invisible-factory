---
trigger: glob
globs: "context/phase*/**, phase*/**"
description: "Conventions and lifecycle rules for phase<N>/ checkpoint directories containing phase triages, decision logs, risk registers, and specification clarifications."
---

# Phase Checkpoint Rules (`phase<N>/`)

Files under `context/phase<N>/` (and any `phase<N>/` directory) are sequential checkpoint records governing how the project progresses from `context/foundation/factory-spec.yaml` into implementation.

## 1. Checkpoint Structure & Conventions

When creating or updating files in a `phase<N>/` directory, maintain consistency with `context/phase0/phase_0_triage_architecture_readiness.md`:

- **Header Metadata**: State the document purpose, target scope for the phase, and explicit out-of-scope boundaries.
- **Decision Log (`D-XX`)**: Track architectural and tooling choices in a table with `ID`, `Decision Area`, `Options`, `Recommendation`, `Status` (`[ ] Open` / `[x] Locked`), and `Owner / Decision`.
- **Technical Risk & Pain-Point Triage (`R-XX`)**: Group risks by severity (`P0` blocking, `P1` high-friction, `P2` downstream fidelity). Each risk entry must include **Symptom**, **Mitigation**, and **Verification**.
- **Specification Clarifications & Checklists**: Record concrete ambiguities resolved against `context/foundation/factory-spec.yaml` (e.g., pilot product parameters, unit/naming conventions, adapter contracts) as actionable checklists or structured notes.
- **Phase Exit Criteria (Go / No-Go Gate)**: Define objective, verifiable conditions that must be met before opening `phase<N+1>/`.

## 2. Traceability to `factory-spec.yaml`

- Cross-reference the exact section of `context/foundation/factory-spec.yaml` (`invariants`, `adapters`, `icd_contract`, `pipeline`, `governance`) whenever locking a decision or adding a specification clarification.
- Never silently introduce capabilities listed under `metadata.scope.excluded` in `factory-spec.yaml` (custom CAD kernel development, CFD/multiphase fluid simulation, nonlinear fatigue/impact FEA) without explicitly flagging a scope change to the user.
- If a locked phase decision changes an invariant, adapter role, or pipeline gate in `factory-spec.yaml`, note the required follow-up update to `context/foundation/factory-spec.yaml` in the checkpoint document.

## 3. Checkpoint Progression & Immutability

- **Respect Phase Order**: Read earlier `phase<N>/` directories before authoring or updating a later phase so decisions build cleanly without regressions.
- **Preserve Closed Checkpoints**: Do not silently rewrite locked decisions or history in completed earlier `phase<N>/` directories. If a later phase revises an earlier decision, record a new entry in the active phase checkpoint with an explicit note (e.g., `Supersedes phase0 D-03`) and explain the rationale.
- **Do Not Mark Decisions Locked Unilaterally**: Leave undecided `D-XX` items as `[ ] Open` unless the user has explicitly confirmed the decision.
