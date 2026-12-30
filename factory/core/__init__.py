"""Core domain-agnostic verification contracts (diagnostics and provenance)."""

from factory.core.diagnostics import GateIssue, Severity, StageGateReport
from factory.core.provenance import compute_file_sha256, compute_tree_sha256

__all__ = [
    "GateIssue",
    "Severity",
    "StageGateReport",
    "compute_file_sha256",
    "compute_tree_sha256",
]
