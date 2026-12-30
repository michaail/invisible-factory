"""Canonical verification diagnostics shared across Stages 1-6 and all plugins."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Literal

Severity = Literal["error", "warning"]


@dataclass(frozen=True)
class GateIssue:
    """Standardized verification issue emitted by core gates or domain plugins."""

    stage: int
    plugin_id: str
    category: str
    message: str
    severity: Severity = "error"
    artifact_path: str | None = None


@dataclass(frozen=True)
class StageGateReport:
    """Deterministic result bundle returned by a pipeline stage or plugin check."""

    stage: int
    passed: bool
    issues: tuple[GateIssue, ...] = ()
    metrics: dict[str, Any] = field(default_factory=dict)
    artifacts: tuple[str, ...] = ()
