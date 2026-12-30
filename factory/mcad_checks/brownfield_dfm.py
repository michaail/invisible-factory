"""Brownfield CAD bindings schema (`spec/geometry_bindings.yaml`) & Stage 2B DFM gates (`P4-D02`).

Implements deterministic, headless checks for designer-first brownfield workflows:
  1. Manifold & ray-cast shell wall-thickness verification
  2. 6-DOF keep-in cavity clearance (PCB + components, battery swell, COTS parts)
  3. 3D routing spline arc length & minimum bend-radius feasibility (LED strips / harnesses)
  4. External port plug-overmold insertion vector clearance
  5. Exterior Class-A surface zero-bleedthrough verification for derived shell copies
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Literal

import numpy as np
import yaml
from pydantic import BaseModel, ConfigDict, Field


class StrictBindingModel(BaseModel):
    model_config = ConfigDict(extra="forbid")


class UpstreamCadSource(StrictBindingModel):
    """Immutable designer CAD input pinned by SHA-256 inside `mcad/imported/`."""

    id: str = Field(min_length=1)
    path: str = Field(min_length=1)
    sha256: str = Field(min_length=16)
    link_name: str = "base"
    material: str = "PETG_GF"
    density_kg_m3: float = Field(default=1270.0, gt=0)
    min_wall_thickness_mm: float = Field(default=1.6, gt=0)
    max_service_temp_c: float = Field(default=75.0, gt=0)
    yield_strength_mpa: float | None = Field(default=None, gt=0)
    youngs_modulus_mpa: float | None = Field(default=None, gt=0)
    integration_mode: Literal["internal_insert", "derived_shell_modifier"] = "internal_insert"
    collision_strategy: Literal["convex_hull", "concave_decomposition"] = "concave_decomposition"


class AnchorSelector(StrictBindingModel):
    """3-tier deterministic anchor selector (XCAF label, geometric signature, or datum pose)."""

    label_glob: str | None = None
    surface_type: Literal["plane", "cylinder", "edge_chain", "datum"] | None = None
    normal: tuple[float, float, float] | None = None
    normal_tol_deg: float = Field(default=3.0, gt=0)
    radius_mm: float | None = Field(default=None, gt=0)
    radius_tol_mm: float = Field(default=0.2, gt=0)
    near_point_mm: tuple[float, float, float] | None = None
    min_area_mm2: float | None = Field(default=None, ge=0)
    origin_mm: tuple[float, float, float] | None = None
    euler_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)
    outward_normal: tuple[float, float, float] | None = None
    edge_chain_near_waypoints_mm: list[tuple[float, float, float]] = Field(default_factory=list)


class AnchorBinding(StrictBindingModel):
    """Semantic feature binding mapping functional intent onto imported designer geometry."""

    id: str = Field(min_length=1)
    kind: Literal["mount_plane", "external_port", "routing_spline", "joint_axis"]
    source_id: str = Field(min_length=1)
    selector: AnchorSelector
    keep_in_envelope_mm: tuple[float, float, float] | None = None
    aperture_mm: tuple[float, float] | None = None
    plug_overmold_clearance_mm: tuple[float, float, float] | None = None
    cross_section_mm: tuple[float, float] | None = None
    min_bend_radius_mm: float | None = Field(default=None, gt=0)
    binds_to_icd: str | None = None


class BrownfieldGeometryBindings(StrictBindingModel):
    """Canonical `spec/geometry_bindings.yaml` document."""

    apiVersion: Literal["cpf.geometry_bindings/v0.1"] = "cpf.geometry_bindings/v0.1"
    kind: Literal["BrownfieldGeometryBindings"] = "BrownfieldGeometryBindings"
    upstream_sources: list[UpstreamCadSource] = Field(min_length=1)
    anchors: list[AnchorBinding] = Field(default_factory=list)


def load_geometry_bindings(path: Path) -> BrownfieldGeometryBindings:
    raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ValueError(f"Expected YAML mapping at {path}")
    return BrownfieldGeometryBindings.model_validate(raw)


def measure_routing_spline(
    waypoints_mm: list[tuple[float, float, float]],
    min_bend_radius_mm: float | None = None,
) -> dict[str, Any]:
    """Compute exact 3D arc length (mm) and minimum discrete bend radius (mm) along waypoints."""
    if len(waypoints_mm) < 2:
        return {
            "passed": False,
            "arc_length_mm": 0.0,
            "min_observed_bend_radius_mm": 0.0,
            "message": "Routing spline requires at least 2 waypoints.",
        }

    pts = np.asarray(waypoints_mm, dtype=float)
    seg_vecs = pts[1:] - pts[:-1]
    seg_lens = np.linalg.norm(seg_vecs, axis=1)
    arc_length_mm = float(np.sum(seg_lens))

    min_radius = float("inf")
    for idx in range(1, len(pts) - 1):
        p0, p1, p2 = pts[idx - 1], pts[idx], pts[idx + 1]
        a = float(np.linalg.norm(p1 - p0))
        b = float(np.linalg.norm(p2 - p1))
        c = float(np.linalg.norm(p2 - p0))
        cross_norm = float(np.linalg.norm(np.cross(p1 - p0, p2 - p0)))
        if cross_norm > 1e-6:
            # Circumradius R = (a * b * c) / (4 * Area) = (a * b * c) / (2 * ||(p1-p0)x(p2-p0)||)
            radius = (a * b * c) / (2.0 * cross_norm)
            min_radius = min(min_radius, radius)

    observed_r = round(min_radius, 3) if math.isfinite(min_radius) else None
    passed = True
    message = (
        f"Arc length {arc_length_mm:.2f} mm, min bend radius "
        f"{'straight' if observed_r is None else f'{observed_r:.2f} mm'}"
    )
    if (
        min_bend_radius_mm is not None
        and observed_r is not None
        and observed_r < min_bend_radius_mm
    ):
        passed = False
        message = (
            f"Spline bend radius {observed_r:.2f} mm violates min_bend_radius_mm "
            f"{min_bend_radius_mm:.2f} mm"
        )

    return {
        "passed": passed,
        "arc_length_mm": round(arc_length_mm, 3),
        "min_observed_bend_radius_mm": observed_r,
        "required_min_bend_radius_mm": min_bend_radius_mm,
        "message": message,
    }


def _ray_triangle_hits(
    triangles: np.ndarray,
    origin: np.ndarray,
    direction: np.ndarray,
) -> np.ndarray:
    """Vectorized pure-NumPy Moller-Trumbore ray-triangle intersection (zero rtree dep)."""
    v0 = triangles[:, 0, :]
    v1 = triangles[:, 1, :]
    v2 = triangles[:, 2, :]
    e1 = v1 - v0
    e2 = v2 - v0
    h = np.cross(direction, e2)
    a = np.einsum("ij,ij->i", e1, h)
    valid = np.abs(a) > 1e-8
    f = np.zeros_like(a)
    f[valid] = 1.0 / a[valid]
    s = origin - v0
    u = f * np.einsum("ij,ij->i", s, h)
    q = np.cross(s, e1)
    v = f * np.einsum("ij,j->i", q, direction)
    t = f * np.einsum("ij,ij->i", e2, q)
    mask = valid & (u >= 0.0) & (u <= 1.0) & (v >= 0.0) & ((u + v) <= 1.0) & (t > 1e-5)
    result: np.ndarray = np.asarray(t[mask], dtype=float)
    return result


def _points_inside_watertight_mesh(mesh: Any, points: np.ndarray) -> np.ndarray:
    """Odd-even ray-cast containment test using pure-NumPy Moller-Trumbore (zero rtree dep)."""
    triangles = np.asarray(mesh.triangles, dtype=float)
    bb_min = np.asarray(mesh.bounds[0], dtype=float)
    bb_max = np.asarray(mesh.bounds[1], dtype=float)
    # Slightly tilted ray direction avoids hitting axis-aligned triangle edges/vertices
    ray_dir = np.array([0.81923192, 0.42184931, 0.38871954], dtype=float)
    ray_dir /= np.linalg.norm(ray_dir)
    inside = np.zeros(len(points), dtype=bool)
    for idx, pt in enumerate(points):
        if np.any(pt < bb_min) or np.any(pt > bb_max):
            continue
        hits = _ray_triangle_hits(triangles, pt, ray_dir)
        inside[idx] = (len(hits) % 2) == 1
    return inside


def check_mesh_wall_thickness(
    mesh: Any,
    min_wall_mm: float,
    sample_count: int = 80,
) -> dict[str, Any]:
    """Estimate minimum shell wall thickness via deterministic inward ray-casting on a mesh."""
    if not bool(getattr(mesh, "is_watertight", False)):
        return {
            "passed": False,
            "min_wall_thickness_mm": 0.0,
            "required_min_wall_mm": min_wall_mm,
            "message": "Shell mesh is not watertight/closed; cannot verify wall thickness.",
        }

    triangles = np.asarray(mesh.triangles, dtype=float)
    centroids = np.asarray(mesh.triangles_center, dtype=float)
    normals = np.asarray(mesh.face_normals, dtype=float)
    if len(triangles) == 0:
        return {
            "passed": False,
            "min_wall_thickness_mm": 0.0,
            "required_min_wall_mm": min_wall_mm,
            "message": "Shell mesh has zero faces.",
        }

    step = max(1, len(triangles) // max(1, sample_count))
    idxs = np.arange(0, len(triangles), step)[:sample_count]

    thicknesses: list[float] = []
    for f_idx in idxs:
        n = normals[int(f_idx)]
        n_norm = float(np.linalg.norm(n))
        if n_norm < 1e-6:
            continue
        d = -n / n_norm
        # Offset slightly inward (-0.05 mm) along negative face normal to cast across wall thickness
        orig = centroids[int(f_idx)] + d * 0.05
        hits = _ray_triangle_hits(triangles, orig, d)
        if len(hits) > 0:
            dist = float(np.min(hits)) + 0.05
            if dist > 0.1:
                thicknesses.append(dist)

    if not thicknesses:
        return {
            "passed": False,
            "min_wall_thickness_mm": 0.0,
            "required_min_wall_mm": min_wall_mm,
            "message": "Ray-cast wall-thickness sampling found zero opposing faces.",
        }

    min_obs = min(thicknesses)
    passed = min_obs + 1e-3 >= min_wall_mm
    return {
        "passed": passed,
        "min_wall_thickness_mm": round(min_obs, 3),
        "required_min_wall_mm": min_wall_mm,
        "samples_checked": len(thicknesses),
        "message": (
            f"Minimum wall thickness {min_obs:.2f} mm >= {min_wall_mm:.2f} mm"
            if passed
            else f"Thin wall detected: {min_obs:.2f} mm < required {min_wall_mm:.2f} mm"
        ),
    }


def check_cavity_keep_in_box(
    shell_mesh: Any,
    origin_mm: tuple[float, float, float],
    keep_in_size_mm: tuple[float, float, float],
) -> dict[str, Any]:
    """Verify a keep-in volume placed inside a shell neither enters nor pierces shell walls."""
    sx, sy, sz = (float(v) for v in keep_in_size_mm)
    ox, oy, oz = (float(v) for v in origin_mm)
    x0, x1 = ox - sx / 2.0 + 0.1, ox + sx / 2.0 - 0.1
    y0, y1 = oy - sy / 2.0 + 0.1, oy + sy / 2.0 - 0.1
    z0, z1 = oz + 0.1, oz + sz - 0.1

    corners = np.array(
        [
            (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
            (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
            (ox, oy, oz + sz / 2.0),
        ],
        dtype=float,
    )
    inside_hits = int(np.sum(_points_inside_watertight_mesh(shell_mesh, corners)))

    # Also test all 12 box edges + 2 diagonals for wall piercing (catches thin walls cleanly)
    edges = (
        (0, 1), (1, 2), (2, 3), (3, 0),
        (4, 5), (5, 6), (6, 7), (7, 4),
        (0, 4), (1, 5), (2, 6), (3, 7),
        (0, 6), (1, 7),
    )
    triangles = np.asarray(shell_mesh.triangles, dtype=float)
    edge_pierces = 0
    for i_a, i_b in edges:
        pa, pb = corners[i_a], corners[i_b]
        vec = pb - pa
        seg_len = float(np.linalg.norm(vec))
        if seg_len < 1e-6:
            continue
        hits = _ray_triangle_hits(triangles, pa, vec / seg_len)
        if np.any(hits < seg_len - 1e-4):
            edge_pierces += 1

    hit_count = inside_hits + edge_pierces
    passed = hit_count == 0
    return {
        "passed": passed,
        "solid_hit_samples": hit_count,
        "inside_corner_hits": inside_hits,
        "edge_wall_pierces": edge_pierces,
        "message": (
            f"Keep-in volume ({sx:.1f}x{sy:.1f}x{sz:.1f} mm) clears shell walls (0 hits)"
            if passed
            else (
                f"Keep-in volume interferes with shell solid "
                f"({inside_hits} corner hits, {edge_pierces} wall pierces)"
            )
        ),
    }


def check_plug_insertion_vector(
    shell_mesh: Any,
    port_origin_mm: tuple[float, float, float],
    outward_normal: tuple[float, float, float],
    plug_overmold_mm: tuple[float, float, float],
) -> dict[str, Any]:
    """Verify straight-line external connector plug clearance outward from `PORT_*`."""
    normal = np.asarray(outward_normal, dtype=float)
    norm_len = float(np.linalg.norm(normal))
    if norm_len < 1e-6:
        return {"passed": False, "message": "Invalid zero-length port outward_normal."}
    n_hat = normal / norm_len
    origin = np.asarray(port_origin_mm, dtype=float)
    depth = float(plug_overmold_mm[2])
    probe_pts = np.array(
        [origin + n_hat * dist for dist in np.linspace(1.0, max(2.0, depth), 8)],
        dtype=float,
    )
    hits = _points_inside_watertight_mesh(shell_mesh, probe_pts)
    hit_count = int(np.sum(hits))
    passed = hit_count == 0
    return {
        "passed": passed,
        "obstruction_hits": hit_count,
        "checked_depth_mm": depth,
        "message": (
            f"External plug vector clear for {depth:.1f} mm outward"
            if passed
            else f"Port plug insertion blocked by shell geometry ({hit_count} obstruction hits)"
        ),
    }


def check_exterior_class_a_preservation(
    master_mesh: Any,
    derived_mesh: Any,
    allowed_port_centers_mm: list[tuple[float, float, float]],
    port_radius_mm: float = 15.0,
    tol_mm: float = 0.25,
) -> dict[str, Any]:
    """Verify derived shell modifications do not bleed through exterior Class-A faces (`P4-D02`)."""
    master_verts = np.asarray(master_mesh.vertices, dtype=float)
    derived_verts = np.asarray(derived_mesh.vertices, dtype=float)
    bb_min, bb_max = master_mesh.bounds
    center = 0.5 * (bb_min + bb_max)
    dists_from_center = np.linalg.norm(master_verts - center, axis=1)
    outer_thresh = float(np.percentile(dists_from_center, 70))
    outer_verts = master_verts[dists_from_center >= outer_thresh]

    if allowed_port_centers_mm:
        keep_mask = np.ones(len(outer_verts), dtype=bool)
        for p_center in allowed_port_centers_mm:
            pc = np.asarray(p_center, dtype=float)
            keep_mask &= np.linalg.norm(outer_verts - pc, axis=1) > port_radius_mm
        outer_verts = outer_verts[keep_mask]

    if len(outer_verts) == 0 or len(derived_verts) == 0:
        return {"passed": True, "max_deviation_mm": 0.0, "message": "No exterior points checked."}

    # Compute exact nearest-vertex Hausdorff bound (zero rtree dependency)
    from scipy.spatial import cKDTree

    tree = cKDTree(derived_verts)
    distances, _ = tree.query(outer_verts)
    max_dev = float(np.max(distances)) if len(distances) else 0.0
    passed = max_dev <= tol_mm
    return {
        "passed": passed,
        "max_deviation_mm": round(max_dev, 4),
        "tolerance_mm": tol_mm,
        "message": (
            f"Exterior Class-A surface preserved ({max_dev:.3f} mm <= {tol_mm:.2f} mm)"
            if passed
            else (
                f"Exterior Class-A bleedthrough detected: max deviation {max_dev:.3f} mm "
                f"> {tol_mm:.2f} mm"
            )
        ),
    }
