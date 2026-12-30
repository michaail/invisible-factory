"""Minimal typed Protocol contracts for the 4 approved Phase 4 plugin seams (`P4-D03`)."""

from __future__ import annotations

from pathlib import Path
from typing import TYPE_CHECKING, Any, Literal, Protocol

from pydantic import BaseModel, ConfigDict

from factory.core.diagnostics import GateIssue, StageGateReport

if TYPE_CHECKING:
    from factory.icd.models import ICDDocument

GeometryMode = Literal["greenfield_code", "brownfield_assisted"]


class DomainExtensionModel(BaseModel):
    """Base Pydantic v2 model for `spec/icd.yaml` -> `extensions.<domain_key>`."""

    model_config = ConfigDict(extra="forbid")


class DomainSpecPlugin(Protocol):
    """Seam 1: Domain-specific ICD extension validation and Stage 1 codegen."""

    plugin_id: str
    extension_key: str

    @property
    def schema_model(self) -> type[DomainExtensionModel]: ...

    def validate_icd(
        self, icd: ICDDocument, ext: DomainExtensionModel | None
    ) -> list[GateIssue]: ...

    def render_stage1_artifacts(
        self, icd: ICDDocument, ext: DomainExtensionModel | None, icd_sha256: str
    ) -> dict[str, str]: ...


class GeometryProvider(Protocol):
    """Seam 2: Stage 2 greenfield code-CAD or brownfield imported STEP normalization."""

    plugin_id: str
    supported_modes: tuple[GeometryMode, ...]

    def compute_source_fingerprint(self, product_root: Path) -> dict[str, str]: ...

    def build_or_ingest(
        self, product_root: Path, out_dir: Path | None = None
    ) -> tuple[dict[str, Any], list[GateIssue]]: ...


class ElectricalRulePlugin(Protocol):
    """Seam 3: Stage 4 domain electrical checks (FOC sizing, LED V-drop, aero ESC/BEC)."""

    plugin_id: str

    def verify_electrical(
        self, product_root: Path, icd: ICDDocument, sim_context: dict[str, Any]
    ) -> list[GateIssue]: ...


class PhysicsBackendPlugin(Protocol):
    """Seam 4A: Stage 3 composable physics, FEA, thermal, or low-order aero solvers."""

    plugin_id: str

    def run_analysis(self, product_root: Path, icd: ICDDocument) -> StageGateReport: ...

    def verify_committed_artifacts(
        self, product_root: Path, icd: ICDDocument, expected_icd_sha: str
    ) -> StageGateReport: ...


class EvalRunnerPlugin(Protocol):
    """Seam 4B: Stage 6 closed-loop plant SiL evaluation & Viser digital-twin bridge."""

    plugin_id: str

    def run_sil_suite(self, product_root: Path, icd: ICDDocument) -> StageGateReport: ...

    def verify_committed_report(
        self, product_root: Path, icd: ICDDocument
    ) -> StageGateReport: ...

    def create_viser_bridge(self, product_root: Path, icd: ICDDocument) -> Any: ...
