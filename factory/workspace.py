"""Central multi-product workspace resolver (`P3-D01`: self-contained `products/<id>/` layout)."""

from __future__ import annotations

import importlib.util
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class ProductContext:
    """Resolved canonical paths for one cyber-physical product workspace."""

    repo_root: Path
    product_id: str
    product_root: Path

    @property
    def icd_path(self) -> Path:
        return self.product_root / "spec/icd.yaml"

    @property
    def requirements_path(self) -> Path:
        return self.product_root / "spec/requirements.yaml"

    @property
    def iterations_path(self) -> Path:
        return self.product_root / "spec/iterations.yaml"

    @property
    def schema_path(self) -> Path:
        return self.product_root / "spec/schemas/icd.schema.json"

    @property
    def mcad_dir(self) -> Path:
        return self.product_root / "mcad"

    @property
    def imported_mcad_dir(self) -> Path:
        return self.product_root / "mcad/imported"

    @property
    def derived_mcad_dir(self) -> Path:
        return self.product_root / "mcad/derived"

    @property
    def geometry_bindings_path(self) -> Path:
        return self.product_root / "spec/geometry_bindings.yaml"

    @property
    def ecad_dir(self) -> Path:
        return self.product_root / "ecad"

    @property
    def kicad_dir(self) -> Path:
        return self.product_root / "ecad/kicad"

    @property
    def harnesses_dir(self) -> Path:
        return self.product_root / "ecad/harnesses"

    @property
    def firmware_dir(self) -> Path:
        return self.product_root / "firmware"

    @property
    def evals_dir(self) -> Path:
        return self.product_root / "evals"

    @property
    def artifacts_dir(self) -> Path:
        return self.product_root / "artifacts"

    @property
    def cloud_generated_dir(self) -> Path:
        # Per-product generated pb2 under product workspace; pan_tilt keeps cloud/generated sync
        return self.product_root / "artifacts/cloud"


def discover_products(repo_root: Path) -> list[str]:
    """Return sorted product IDs discovered under `<repo_root>/products/*/spec/icd.yaml`."""
    products_dir = repo_root / "products"
    if not products_dir.is_dir():
        return []
    found: list[str] = []
    for child in sorted(products_dir.iterdir()):
        if child.is_dir() and (child / "spec/icd.yaml").is_file():
            found.append(child.name)
    return found


def resolve_product(repo_root: Path, product_id: str | None = None) -> ProductContext:
    """Resolve a product workspace (`products/<id>/`) or legacy root workspace."""
    root = repo_root.resolve()
    products_dir = root / "products"

    if product_id is not None:
        candidate = products_dir / product_id
        if not (candidate / "spec/icd.yaml").is_file():
            available = discover_products(root)
            raise FileNotFoundError(
                f"Product '{product_id}' not found under {products_dir}. "
                f"Available products: {available}"
            )
        return ProductContext(repo_root=root, product_id=product_id, product_root=candidate)

    # Support passing a product directory directly as repo_root (e.g., unit tests using tmp_path)
    if (root / "spec/icd.yaml").is_file():
        return ProductContext(repo_root=root, product_id=root.name, product_root=root)

    available = discover_products(root)
    if not available:
        raise FileNotFoundError(
            f"No products found under {products_dir} or {root / 'spec/icd.yaml'}"
        )
    default_id = available[0]
    if (products_dir / "pan_tilt_v01/spec/icd.yaml").is_file():
        default_id = "pan_tilt_v01"
    return ProductContext(
        repo_root=root,
        product_id=default_id,
        product_root=products_dir / default_id,
    )


def load_product_module(product_root: Path, module_file: Path, alias: str) -> Any:
    """Dynamically import a Python module belonging to a specific product workspace."""
    if not module_file.is_file():
        raise FileNotFoundError(f"Product module not found: {module_file}")
    mod_name = f"pf_product_{product_root.name}_{alias}"
    spec = importlib.util.spec_from_file_location(mod_name, module_file)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Could not create module spec for {module_file}")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[mod_name] = mod
    spec.loader.exec_module(mod)
    return mod


def load_product_mcad_module(product_root: Path) -> Any:
    """Locate and dynamically load `<product_root>/mcad/**/assembly.py`."""
    candidates = sorted((product_root / "mcad").rglob("assembly.py"))
    if not candidates:
        raise FileNotFoundError(f"No MCAD assembly.py found under {product_root / 'mcad'}")
    return load_product_module(product_root, candidates[0], "mcad_assembly")


def load_product_sil_runner(product_root: Path) -> Any:
    """Locate and dynamically load `<product_root>/evals/sil/sil_runner.py`."""
    runner_file = product_root / "evals/sil/sil_runner.py"
    return load_product_module(product_root, runner_file, "sil_runner")
