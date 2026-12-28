---
trigger: glob
globs: "context/foundation/**, spec/**"
description: "Compliance and synchronization rules when editing context/foundation/factory-spec.yaml or downstream spec/ artifacts such as spec/icd.yaml."
---

# Factory Specification & ICD Compliance Rules

When modifying `context/foundation/factory-spec.yaml` or downstream files in `spec/` (e.g., `spec/icd.yaml`, `spec/requirements.yaml`):

## 1. Preserve Core Invariants
- Keep canonical units strictly aligned with `invariants.canonical_units`: `mm`, `kg`, `deg`, `Nm`, `N`, `V`, `A`, `Hz`.
- Preserve the strict split between `authoring_plane` (interactive desktop/MCP authoring on sandboxed branches) and `verification_plane` (headless, deterministic CI authoritative for merge).
- Preserve one-way MCAD part ownership (`skeleton_or_master_one_way`) and never add adapters or pipeline actions that invoke GUI-only desktop sessions (`headless_ci_capable: false`) inside headless CI gates.
- Keep `governance.agent_autonomy.requires_explicit_human_approval` intact unless the user explicitly approves relaxing a gate.

## 2. Synchronize with `phase<N>/` Checkpoints
- Before editing `context/foundation/factory-spec.yaml`, inspect all `context/phase*/` checkpoint files to verify whether relevant decisions (`D-XX`), risk mitigations (`R-XX`), or specification clarifications already exist.
- When a `spec/icd.yaml` draft or update is authored, validate that it includes every required section and field specified under `icd_contract.required_sections` in `context/foundation/factory-spec.yaml`:
  - `product_metadata`
  - `mechanical_interfaces`
  - `kinematic_chain`
  - `electrical_architecture`
  - `software_contracts`
  - `verification_targets`
- Flag any mismatch between `factory-spec.yaml`, active `phase<N>/` clarifications, and `spec/icd.yaml` before finalizing changes.
