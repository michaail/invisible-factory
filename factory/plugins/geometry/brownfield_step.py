"""Brownfield Designer-First CAD GeometryProvider (`P4-D02`, `brownfield_assisted`).

Ingests locked, immutable designer CAD files from `<product>/mcad/imported/` (`.step`/`.stl`),
resolves semantic anchors declared in `spec/geometry_bindings.yaml`, runs optional non-destructive
derived insert generators in `mcad/derived/`, executes all 5 Stage 2B brownfield DFM checks, and
emits the unified `artifacts/mcad/mass_properties.json` (`v0.2`) bundle consumed by Stages 3-6.
"""

from __future__ import annotations

import importlib.util
import json
import sys
from pathlib import Path
from typing import Any

import numpy as np

from factory.core.diagnostics import GateIssue
from factory.core.provenance import compute_file_sha256, compute_tree_sha256
from factory.icd.validator import compute_sha256, load_and_validate_icd
from factory.mcad_checks.brownfield_dfm import (
    AnchorBinding,
    BrownfieldGeometryBindings,
    UpstreamCadSource,
    check_cavity_keep_in_box,
    check_exterior_class_a_preservation,
    check_mesh_wall_thickness,
    check_plug_insertion_vector,
    load_geometry_bindings,
    measure_routing_spline,
)
from factory.plugins.contracts import GeometryMode

MM3_TO_M3 = 1e-9
MM5_RHO_TO_KGM2 = 1e-15


def _load_imported_mesh(cad_path: Path, tmp_dir: Path) -> Any:
    """Load an imported `.stl` directly or `.step`/`.stp` via `build123d` into a trimesh."""
    import trimesh

    suffix = cad_path.suffix.lower()
    if suffix == ".stl":
        loaded: Any = trimesh.load_mesh(str(cad_path))
        return loaded

    if suffix in {".step", ".stp"}:
        if importlib.util.find_spec("build123d") is not None:
            import build123d as b3d

            solid = b3d.import_step(str(cad_path))
            tmp_stl = tmp_dir / f"._tmp_import_{cad_path.stem}.stl"
            b3d.export_stl(solid, str(tmp_stl), tolerance=0.15, angular_tolerance=0.2)
            try:
                return trimesh.load_mesh(str(tmp_stl))
            finally:
                tmp_stl.unlink(missing_ok=True)
        # Fallback: look for a committed companion `.stl` in `mcad/imported/`
        companion_stl = cad_path.with_suffix(".stl")
        if companion_stl.is_file():
            return trimesh.load_mesh(str(companion_stl))
        raise RuntimeError(
            f"Cannot tessellate '{cad_path.name}' without `build123d` or companion "
            f"'{companion_stl.name}'."
        )
    raise ValueError(f"Unsupported brownfield CAD format: {cad_path.suffix}")


def _mesh_mass_props(
    mesh: Any,
    *,
    name: str,
    link_name: str,
    material: str,
    density_kg_m3: float,
    provenance_role: str,
    max_service_temp_c: float | None = None,
    yield_strength_mpa: float | None = None,
) -> dict[str, Any]:
    vol_mm3 = float(abs(mesh.volume))
    area_mm2 = float(mesh.area)
    mass_kg = vol_mm3 * MM3_TO_M3 * density_kg_m3
    com = np.asarray(mesh.center_mass, dtype=float)
    bb_min = np.asarray(mesh.bounds[0], dtype=float)
    bb_max = np.asarray(mesh.bounds[1], dtype=float)
    # trimesh.moment_inertia uses unit density in mm^5
    raw_i = np.asarray(mesh.moment_inertia, dtype=float) * (density_kg_m3 * MM5_RHO_TO_KGM2)

    rec: dict[str, Any] = {
        "name": name,
        "link_name": link_name,
        "material": material,
        "density_kg_m3": density_kg_m3,
        "provenance_role": provenance_role,
        "is_valid_watertight": bool(mesh.is_watertight),
        "volume_mm3": round(vol_mm3, 4),
        "surface_area_mm2": round(area_mm2, 4),
        "mass_kg": round(mass_kg, 6),
        "center_of_mass_mm": [round(float(v), 4) for v in com],
        "bbox_min_mm": [round(float(v), 4) for v in bb_min],
        "bbox_max_mm": [round(float(v), 4) for v in bb_max],
        "inertia_com_kg_m2": {
            "ixx": round(float(raw_i[0, 0]), 9),
            "iyy": round(float(raw_i[1, 1]), 9),
            "izz": round(float(raw_i[2, 2]), 9),
            "ixy": round(float(raw_i[0, 1]), 9),
            "ixz": round(float(raw_i[0, 2]), 9),
            "iyz": round(float(raw_i[1, 2]), 9),
        },
    }
    if max_service_temp_c is not None:
        rec["max_service_temp_c"] = max_service_temp_c
    if yield_strength_mpa is not None:
        rec["yield_strength_mpa"] = yield_strength_mpa
    return rec


def _resolve_anchor_frame(
    anchor: AnchorBinding,
    src_mesh: Any,
    src: UpstreamCadSource,
) -> tuple[dict[str, Any], dict[str, Any] | None]:
    """Resolve an anchor selector to a canonical SI semantic frame + optional Stage 2B DFM check."""
    sel = anchor.selector
    origin = list(sel.origin_mm or sel.near_point_mm or (0.0, 0.0, 0.0))
    frame: dict[str, Any] = {
        "kind": anchor.kind,
        "source_id": anchor.source_id,
        "enclosure_part": src.id,
        "origin_mm": [round(float(v), 4) for v in origin],
        "euler_deg": [round(float(v), 4) for v in sel.euler_deg],
    }
    if anchor.binds_to_icd:
        frame["binds_to_icd"] = anchor.binds_to_icd

    dfm_check: dict[str, Any] | None = None
    if anchor.kind == "mount_plane":
        if anchor.keep_in_envelope_mm is not None:
            frame["keep_in_envelope_mm"] = [float(v) for v in anchor.keep_in_envelope_mm]
            dfm_check = check_cavity_keep_in_box(
                src_mesh,
                (float(origin[0]), float(origin[1]), float(origin[2])),
                anchor.keep_in_envelope_mm,
            )
    elif anchor.kind == "external_port":
        normal = sel.outward_normal or (-1.0, 0.0, 0.0)
        frame["outward_normal"] = [float(v) for v in normal]
        if anchor.aperture_mm is not None:
            frame["aperture_mm"] = [float(v) for v in anchor.aperture_mm]
        if anchor.plug_overmold_clearance_mm is not None:
            frame["plug_overmold_clearance_mm"] = [
                float(v) for v in anchor.plug_overmold_clearance_mm
            ]
            dfm_check = check_plug_insertion_vector(
                src_mesh,
                (float(origin[0]), float(origin[1]), float(origin[2])),
                normal,
                anchor.plug_overmold_clearance_mm,
            )
    elif anchor.kind == "routing_spline":
        wps = sel.edge_chain_near_waypoints_mm
        dfm_check = measure_routing_spline(wps, min_bend_radius_mm=anchor.min_bend_radius_mm)
        frame["waypoints_mm"] = [[round(float(c), 3) for c in pt] for pt in wps]
        frame["arc_length_mm"] = dfm_check["arc_length_mm"]
        if anchor.cross_section_mm is not None:
            frame["cross_section_mm"] = [float(v) for v in anchor.cross_section_mm]
        if anchor.min_bend_radius_mm is not None:
            frame["min_bend_radius_mm"] = float(anchor.min_bend_radius_mm)
    elif anchor.kind == "joint_axis":
        axis = sel.normal or (0.0, 0.0, 1.0)
        frame["axis"] = [float(v) for v in axis]
        if sel.radius_mm is not None:
            frame["bore_radius_mm"] = float(sel.radius_mm)

    return frame, dfm_check


def _run_derived_insert_script(
    product_root: Path,
    bindings: BrownfieldGeometryBindings,
    semantic_frames: dict[str, dict[str, Any]],
) -> list[dict[str, Any]]:
    """Run optional `<product>/mcad/derived/inserts.py` non-destructively."""
    derived_script = product_root / "mcad/derived/inserts.py"
    if not derived_script.is_file():
        return []
    mod_name = f"pf_derived_{product_root.name}_inserts"
    spec = importlib.util.spec_from_file_location(mod_name, derived_script)
    if spec is None or spec.loader is None:
        return []
    mod = importlib.util.module_from_spec(spec)
    sys.modules[mod_name] = mod
    spec.loader.exec_module(mod)
    if not hasattr(mod, "build_derived_meshes"):
        return []
    result: list[dict[str, Any]] = mod.build_derived_meshes(
        product_root=product_root,
        bindings=bindings,
        semantic_frames=semantic_frames,
    )
    return result


class BrownfieldStepProvider:
    """Ingests locked designer CAD + `spec/geometry_bindings.yaml` into neutral artifacts."""

    plugin_id = "brownfield_step"
    supported_modes: tuple[GeometryMode, ...] = ("brownfield_assisted",)

    def compute_source_fingerprint(self, product_root: Path) -> dict[str, str]:
        fp: dict[str, str] = {}
        bindings_path = product_root / "spec/geometry_bindings.yaml"
        if bindings_path.is_file():
            fp["bindings_sha256"] = compute_file_sha256(bindings_path)
            bindings = load_geometry_bindings(bindings_path)
            for src in bindings.upstream_sources:
                p = product_root / src.path
                if p.is_file():
                    fp[src.path] = compute_file_sha256(p)
        derived_dir = product_root / "mcad/derived"
        if derived_dir.is_dir():
            fp["derived_source_sha256"] = compute_tree_sha256(derived_dir, pattern="*.py")
        return fp

    def build_or_ingest(
        self, product_root: Path, out_dir: Path | None = None
    ) -> tuple[dict[str, Any], list[GateIssue]]:
        import trimesh

        issues: list[GateIssue] = []
        icd, _req, s1_issues = load_and_validate_icd(
            product_root / "spec/icd.yaml", repo_root=product_root
        )
        if s1_issues:
            return {}, [
                GateIssue(2, self.plugin_id, "stage1_invalid", i.message) for i in s1_issues
            ]

        bindings_path = product_root / "spec/geometry_bindings.yaml"
        if not bindings_path.is_file():
            return {}, [
                GateIssue(
                    2,
                    self.plugin_id,
                    "missing_geometry_bindings",
                    "Brownfield product requires spec/geometry_bindings.yaml",
                )
            ]

        bindings = load_geometry_bindings(bindings_path)
        target_dir = out_dir if out_dir is not None else (product_root / "artifacts/mcad")
        target_dir.mkdir(parents=True, exist_ok=True)

        upstream_inputs: list[dict[str, Any]] = []
        source_meshes: dict[str, Any] = {}
        source_by_id: dict[str, UpstreamCadSource] = {}
        part_records: list[dict[str, Any]] = []
        brownfield_dfm: dict[str, dict[str, Any]] = {}
        glb_scene: Any = trimesh.Scene()
        links_to_meshes: dict[str, tuple[list[Any], str]] = {}

        # 1. Verify immutable upstream designer CAD hashes & ingest meshes
        for src in bindings.upstream_sources:
            source_by_id[src.id] = src
            cad_file = product_root / src.path
            if not cad_file.is_file():
                issues.append(
                    GateIssue(
                        2,
                        self.plugin_id,
                        "missing_upstream_cad",
                        f"Locked upstream CAD file not found: {src.path}",
                    )
                )
                continue

            actual_sha = compute_file_sha256(cad_file)
            if actual_sha != src.sha256:
                issues.append(
                    GateIssue(
                        2,
                        self.plugin_id,
                        "upstream_cad_drift",
                        f"Upstream CAD '{src.path}' SHA-256 ({actual_sha[:12]}) != "
                        f"pinned ({src.sha256[:12]})",
                    )
                )
            upstream_inputs.append(
                {
                    "id": src.id,
                    "path": src.path,
                    "sha256": actual_sha,
                    "role": "designer_immutable",
                    "locked": True,
                }
            )

            mesh = _load_imported_mesh(cad_file, target_dir)
            source_meshes[src.id] = mesh

            # Export normalized neutral STL (+ copy STEP if source is STEP)
            out_stl = target_dir / f"{src.id}.stl"
            mesh.export(str(out_stl))
            if cad_file.suffix.lower() in {".step", ".stp"}:
                (target_dir / f"{src.id}.step").write_bytes(cad_file.read_bytes())

            part_rec = _mesh_mass_props(
                mesh,
                name=src.id,
                link_name=src.link_name,
                material=src.material,
                density_kg_m3=src.density_kg_m3,
                provenance_role="designer_immutable",
                max_service_temp_c=src.max_service_temp_c,
                yield_strength_mpa=src.yield_strength_mpa,
            )
            part_records.append(part_rec)
            glb_scene.add_geometry(mesh, node_name=src.id, geom_name=src.id)
            links_to_meshes.setdefault(src.link_name, ([], src.collision_strategy))[0].append(mesh)

            # Stage 2B Gate 1: Shell wall-thickness check
            wall_res = check_mesh_wall_thickness(mesh, min_wall_mm=src.min_wall_thickness_mm)
            brownfield_dfm[f"wall_thickness_{src.id}"] = wall_res
            if not wall_res["passed"]:
                issues.append(
                    GateIssue(2, self.plugin_id, "thin_wall", str(wall_res["message"]))
                )

        # 2. Resolve semantic anchors (MNT_*, PORT_*, CHN_*, JNT_*) & Stage 2B gates 2-4
        semantic_frames: dict[str, dict[str, Any]] = {}
        port_centers: list[tuple[float, float, float]] = []
        for anchor in bindings.anchors:
            src_mesh = source_meshes.get(anchor.source_id)
            src_cfg = source_by_id.get(anchor.source_id)
            if src_mesh is None or src_cfg is None:
                issues.append(
                    GateIssue(
                        2,
                        self.plugin_id,
                        "unknown_anchor_source",
                        f"Anchor '{anchor.id}' references unknown source '{anchor.source_id}'",
                    )
                )
                continue

            frame, dfm_res = _resolve_anchor_frame(anchor, src_mesh, src_cfg)
            semantic_frames[anchor.id] = frame
            if anchor.kind == "external_port":
                o = frame["origin_mm"]
                port_centers.append((float(o[0]), float(o[1]), float(o[2])))
            if dfm_res is not None:
                brownfield_dfm[f"anchor_{anchor.id}"] = dfm_res
                if not dfm_res["passed"]:
                    issues.append(
                        GateIssue(
                            2,
                            self.plugin_id,
                            f"anchor_{anchor.kind}_failed",
                            f"{anchor.id}: {dfm_res['message']}",
                        )
                    )

        # 3. Execute optional non-destructive derived inserts (`mcad/derived/inserts.py`)
        derived_items = _run_derived_insert_script(product_root, bindings, semantic_frames)
        for item in derived_items:
            d_mesh = item["mesh"]
            d_name = str(item["name"])
            d_link = str(item.get("link_name", "base"))
            d_mat = str(item.get("material", "PETG_GF"))
            d_rho = float(item.get("density_kg_m3", 1270.0))
            d_mesh.export(str(target_dir / f"{d_name}.stl"))
            part_records.append(
                _mesh_mass_props(
                    d_mesh,
                    name=d_name,
                    link_name=d_link,
                    material=d_mat,
                    density_kg_m3=d_rho,
                    provenance_role="factory_generated",
                    max_service_temp_c=item.get("max_service_temp_c"),
                )
            )
            glb_scene.add_geometry(d_mesh, node_name=d_name, geom_name=d_name)
            links_to_meshes.setdefault(d_link, ([], "convex_hull"))[0].append(d_mesh)

            # Stage 2B Gate 5: Exterior Class-A zero-bleedthrough check for modified shell copies
            if item.get("derived_from_source_id") in source_meshes:
                master_m = source_meshes[str(item["derived_from_source_id"])]
                ca_res = check_exterior_class_a_preservation(
                    master_m, d_mesh, allowed_port_centers_mm=port_centers
                )
                brownfield_dfm[f"class_a_{d_name}"] = ca_res
                if not ca_res["passed"]:
                    issues.append(
                        GateIssue(
                            2,
                            self.plugin_id,
                            "exterior_class_a_bleedthrough",
                            str(ca_res["message"]),
                        )
                    )

        # 4. Export assembly GLB, collision meshes (concavity-preserving for hollow shells!), & JSON
        pid = icd.product_metadata.id
        glb_scene.export(str(target_dir / f"{pid}_assembly.glb"))
        # Write assembly STEP marker/copy (from primary upstream STEP when present)
        primary_src = bindings.upstream_sources[0]
        primary_cad = product_root / primary_src.path
        asm_step_name = f"{pid}_assembly.step"
        if primary_cad.is_file() and primary_cad.suffix.lower() in {".step", ".stp"}:
            (target_dir / asm_step_name).write_bytes(primary_cad.read_bytes())
        else:
            # Neutral fallback assembly STL if designer dropped STL-only mesh
            combined_asm: Any = trimesh.util.concatenate(
                [m for ms, _ in links_to_meshes.values() for m in ms]
            )
            asm_step_name = f"{pid}_assembly.stl"
            combined_asm.export(str(target_dir / asm_step_name))

        col_prefix = icd.mechanical_interfaces.link_parameters.collision_hull_prefix
        col_files: dict[str, str] = {}
        for link_name, (meshes, strat) in sorted(links_to_meshes.items()):
            col_stl = target_dir / f"{col_prefix}{link_name}.stl"
            comb: Any = trimesh.util.concatenate(meshes)
            if strat == "concave_decomposition":
                comb.export(str(col_stl))
            else:
                comb.convex_hull.export(str(col_stl))
            col_files[link_name] = col_stl.name

        if part_records:
            all_mins = np.array([r["bbox_min_mm"] for r in part_records], dtype=float)
            all_maxs = np.array([r["bbox_max_mm"] for r in part_records], dtype=float)
            asm_min = all_mins.min(axis=0)
            asm_max = all_maxs.max(axis=0)
            asm_size = asm_max - asm_min
        else:
            asm_min = np.zeros(3)
            asm_max = np.zeros(3)
            asm_size = np.zeros(3)

        electronics_allowance_kg = 0.06
        structural_kg = sum(float(r["mass_kg"]) for r in part_records)
        total_dry_mass_kg = structural_kg + electronics_allowance_kg

        joint_frames = {
            j.cad_frame: {
                "joint_id": j.id,
                "parent_link": j.parent_link,
                "child_link": j.child_link,
                "origin_mm": list(j.origin_mm),
                "axis": list(j.axis),
            }
            for j in icd.kinematic_chain.joints
        }

        manifest: dict[str, Any] = {
            "schema_version": "cpf.mass_properties/v0.2",
            "product_id": pid,
            "product_version": icd.product_metadata.version,
            "geometry_mode": "brownfield_assisted",
            "mcad_ownership_mode": icd.product_metadata.mcad_ownership_mode,
            "source_icd_sha256": compute_sha256(product_root / "spec/icd.yaml"),
            "bindings_sha256": compute_file_sha256(bindings_path),
            "mcad_source_sha256": compute_tree_sha256(product_root / "mcad/derived", "*.py"),
            "canonical_units": {
                "length": "mm",
                "mass": "kg",
                "angle": "deg",
                "inertia": "kg*m^2",
            },
            "assembly_step": asm_step_name,
            "enclosure_part": primary_src.id,
            "assembly_bbox_mm": {
                "min": [round(float(v), 4) for v in asm_min],
                "max": [round(float(v), 4) for v in asm_max],
                "size": {
                    "x": round(float(asm_size[0]), 4),
                    "y": round(float(asm_size[1]), 4),
                    "z": round(float(asm_size[2]), 4),
                },
            },
            "envelope_budget_mm": icd.mechanical_interfaces.envelope_mm.model_dump(),
            "structural_and_motors_mass_kg": round(structural_kg, 6),
            "electronics_and_fasteners_allowance_kg": electronics_allowance_kg,
            "total_dry_mass_kg": round(total_dry_mass_kg, 6),
            "mass_budget_kg": icd.mechanical_interfaces.mass_budget_kg,
            "joint_frames": joint_frames,
            "semantic_frames": semantic_frames,
            "upstream_inputs": upstream_inputs,
            "brownfield_dfm": brownfield_dfm,
            "collision_hulls": col_files,
            "interferences": [],
            "parts": part_records,
        }
        (target_dir / "mass_properties.json").write_text(
            json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        return manifest, issues
