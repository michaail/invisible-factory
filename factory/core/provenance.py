"""Deterministic SHA-256 provenance helpers for source code trees and binary CAD assets."""

from __future__ import annotations

import hashlib
from pathlib import Path


def compute_file_sha256(path: Path) -> str:
    """Compute SHA-256 hex digest of a single file (text or binary/Git-LFS blob)."""
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def compute_tree_sha256(root_dir: Path, pattern: str = "*.py") -> str:
    """Compute deterministic SHA-256 over all files matching `pattern` under `root_dir`."""
    h = hashlib.sha256()
    if not root_dir.is_dir():
        return h.hexdigest()
    for file_path in sorted(root_dir.rglob(pattern)):
        if not file_path.is_file():
            continue
        h.update(file_path.relative_to(root_dir).as_posix().encode("utf-8"))
        h.update(file_path.read_bytes())
    return h.hexdigest()
