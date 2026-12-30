"""CLI entrypoint for the Cyber-Physical Product Factory (`factory`)."""

from __future__ import annotations

from pathlib import Path
from typing import Annotated

import typer
from rich.console import Console
from rich.table import Table

from factory import __version__
from factory.ecad_checks.breadboard_builder import build_breadboard_artifacts
from factory.ecad_checks.release import export_manufacturing_release
from factory.ecad_checks.sch_builder import build_kicad_schematic
from factory.ecad_checks.verify import verify_stage4_ecad
from factory.hil.hil_runner import HilBenchConfig, run_hil_bench_suite
from factory.icd.compiler import compile_stage1
from factory.icd.validator import compute_sha256, load_and_validate_icd
from factory.iterate.engine import (
    IterationApprovalRequiredError,
    diff_product_icd,
    run_product_iteration,
)
from factory.mcad_checks.verify import verify_stage2_mcad
from factory.plugins.profiles import resolve_domain_profile, resolve_geometry_provider_id
from factory.plugins.registry import get_default_registry
from factory.scaffold import TopologyKind, scaffold_product
from factory.sim.calibrate import run_calibration_from_file
from factory.sim.dynamics_and_fea import (
    run_linear_static_fea,
    run_workspace_and_inverse_dynamics,
    verify_stage3_sim,
)
from factory.software_checks.verify import verify_stage5_software
from factory.workspace import (
    ProductContext,
    discover_products,
    resolve_product,
)

app = typer.Typer(
    name="factory",
    help="Cyber-Physical Product Factory CLI (cpf.factory/v0.3 — Multi-Product).",
    no_args_is_help=True,
)
mcad_app = typer.Typer(help="Stage 2 parametric build123d MCAD commands.", no_args_is_help=True)
sim_app = typer.Typer(
    help="Stage 3 MuJoCo kinematics/dynamics & CalculiX FEA.",
    no_args_is_help=True,
)
ecad_app = typer.Typer(help="Stage 4 KiCad schematic & release commands.", no_args_is_help=True)
twin_app = typer.Typer(help="Interactive Viser 3D digital twin & MCAP tools.", no_args_is_help=True)
eval_app = typer.Typer(help="Stage 6 SiL and HIL evaluation runners.", no_args_is_help=True)
app.add_typer(mcad_app, name="mcad")
app.add_typer(sim_app, name="sim")
app.add_typer(ecad_app, name="ecad")
app.add_typer(twin_app, name="twin")
app.add_typer(eval_app, name="eval")
console = Console()


def _ctx(repo_root: Path | None, product: str | None) -> ProductContext:
    root = (repo_root or Path.cwd()).resolve()
    return resolve_product(root, product_id=product)


@app.command("products")
def list_products(
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """List all cyber-physical products discovered under `products/<id>/`."""
    root = (repo_root or Path.cwd()).resolve()
    pids = discover_products(root)
    table = Table(title=f"Physical Factory v{__version__} — Product Catalog")
    table.add_column("Product ID", style="cyan")
    table.add_column("Version")
    table.add_column("DOFs")
    table.add_column("MCU")
    table.add_column("Mass Budget (kg)")
    table.add_column("ICD SHA-256")
    for pid in pids:
        ctx = resolve_product(root, pid)
        icd, _, issues = load_and_validate_icd(ctx.icd_path, repo_root=ctx.product_root)
        status_sha = compute_sha256(ctx.icd_path)[:12]
        if issues:
            status_sha += f" ({len(issues)} err)"
        table.add_row(
            pid,
            icd.product_metadata.version,
            str(icd.kinematic_chain.degrees_of_freedom),
            icd.electrical_architecture.pin_assignments.mcu,
            f"{icd.mechanical_interfaces.mass_budget_kg:.2f}",
            status_sha,
        )
    console.print(table)


@app.command("init")
def init_cmd(
    product_id: Annotated[str, typer.Argument(help="New snake_case product ID (e.g. rover_v01).")],
    topology: Annotated[
        str,
        typer.Option("--topology", help="Starter topology: revolute_2dof | prismatic_1dof"),
    ] = "revolute_2dof",
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Scaffold a new Stage-1-valid product workspace under `products/<product_id>/`."""
    root = (repo_root or Path.cwd()).resolve()
    topo: TopologyKind = (
        "prismatic_1dof" if topology == "prismatic_1dof" else "revolute_2dof"
    )
    created = scaffold_product(root, product_id=product_id, topology=topo)
    console.print(
        f"[green]Scaffolded product[/green] `{product_id}` at "
        f"`{created.relative_to(root)}` (Stage 1 compiled & validated)."
    )


@app.command()
def info(
    product: Annotated[
        str | None, typer.Option("-p", "--product", help="Target product ID under products/.")
    ] = None,
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Display product ICD metadata, canonical units, and SHA-256 hash."""
    ctx = _ctx(repo_root, product)
    icd, _req, issues = load_and_validate_icd(
        ctx.icd_path, ctx.requirements_path, repo_root=ctx.product_root
    )

    table = Table(title=f"Physical Factory v{__version__} — {icd.product_metadata.id}")
    table.add_column("Field", style="cyan")
    table.add_column("Value")
    table.add_row("Product Root", str(ctx.product_root))
    table.add_row("Product Name", icd.product_metadata.name)
    table.add_row("Version", icd.product_metadata.version)
    table.add_row("MCAD Ownership", icd.product_metadata.mcad_ownership_mode)
    table.add_row("MCU", icd.electrical_architecture.pin_assignments.mcu)
    table.add_row("DOFs", str(icd.kinematic_chain.degrees_of_freedom))
    table.add_row("Mass Budget", f"{icd.mechanical_interfaces.mass_budget_kg:.2f} kg")
    payload_kg = icd.kinematic_chain.payload_profile.nominal_mass_kg
    table.add_row("Payload Nominal", f"{payload_kg:.2f} kg")
    table.add_row("ICD SHA-256", compute_sha256(ctx.icd_path))
    table.add_row("Conflict Issues", str(len(issues)))
    console.print(table)
    if issues:
        for issue in issues:
            console.print(f"[red]x [{issue.category}][/red] {issue.message}")
        raise typer.Exit(code=1)


@app.command()
def validate(
    product: Annotated[
        str | None, typer.Option("-p", "--product", help="Target product ID under products/.")
    ] = None,
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Validate spec/icd.yaml, spec/requirements.yaml, pin/bus rules, and proto contract."""
    ctx = _ctx(repo_root, product)
    icd, _req, issues = load_and_validate_icd(
        ctx.icd_path, ctx.requirements_path, repo_root=ctx.product_root
    )
    if issues:
        console.print(f"[red]Validation failed with {len(issues)} issue(s):[/red]")
        for issue in issues:
            console.print(f"  - [{issue.category}] {issue.message}")
        raise typer.Exit(code=1)
    console.print(
        f"[green]OK[/green] {icd.product_metadata.id} v{icd.product_metadata.version}: "
        "0 schema errors, 0 pin/bus/derating conflicts."
    )


@app.command("compile")
def compile_cmd(
    product: Annotated[
        str | None, typer.Option("-p", "--product", help="Target product ID under products/.")
    ] = None,
    check_diff: Annotated[
        bool,
        typer.Option("--check-diff", help="Fail if generated files drift from spec/icd.yaml."),
    ] = False,
    require_proto: Annotated[
        bool,
        typer.Option("--require-proto", help="Fail if protoc/grpcio-tools is unavailable."),
    ] = False,
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Run Stage 1 (`1_spec_and_contract_compile`): validate ICD & generate contracts."""
    ctx = _ctx(repo_root, product)
    result, issues = compile_stage1(
        repo_root=ctx.product_root,
        check_diff=check_diff,
        require_proto=require_proto,
    )
    if issues or result is None:
        console.print(f"[red]Stage 1 ({ctx.product_id}) failed with {len(issues)} issue(s):[/red]")
        for issue in issues:
            console.print(f"  - [{issue.category}] {issue.message}")
        raise typer.Exit(code=1)

    if check_diff:
        if result.drifted_files:
            console.print(
                f"[red]Stage 1 ({ctx.product_id}) diff check failed — stale files:[/red]"
            )
            for path in result.drifted_files:
                console.print(f"  - {path.relative_to(ctx.product_root)}")
            raise typer.Exit(code=1)
        console.print(f"[green]Stage 1 PASS ({ctx.product_id}):[/green] 0 errors, clean diff.")
        return

    console.print(
        f"[green]Stage 1 compiled[/green] {result.icd.product_metadata.id} "
        f"(sha256: {result.icd_sha256[:12]}...):"
    )
    for path in result.written_files:
        console.print(f"  - {path.relative_to(ctx.product_root)}")
    if not result.proto_compiled and result.proto_note:
        console.print(f"[yellow]Note:[/yellow] {result.proto_note}")


@app.command("diff")
def diff_cmd(
    product: Annotated[
        str | None, typer.Option("-p", "--product", help="Target product ID under products/.")
    ] = None,
    baseline: Annotated[
        Path | None,
        typer.Option("--baseline", help="Optional baseline ICD YAML to diff against."),
    ] = None,
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Inspect changed ICD sections, impacted stages (1-6), and triggered HITL gates."""
    ctx = _ctx(repo_root, product)
    rep = diff_product_icd(ctx.product_root, repo_root=ctx.repo_root, baseline_icd_path=baseline)

    table = Table(title=f"ICD Impact Diff — {ctx.product_id}")
    table.add_column("Field Path", style="cyan")
    table.add_column("Before")
    table.add_column("After")
    for ch in rep.changed_fields:
        table.add_row(ch.path, str(ch.before), str(ch.after))
    if rep.changed_fields:
        console.print(table)
    else:
        console.print(f"[green]No uncommitted ICD changes detected for {ctx.product_id}.[/green]")
    console.print(f"Impacted stages: [bold]{rep.impacted_stages}[/bold]")
    if rep.triggered_hitl_gates:
        console.print(
            f"[yellow]Triggered HITL governance gate(s):[/yellow] {rep.triggered_hitl_gates}"
        )


@app.command("iterate")
def iterate_cmd(
    product: Annotated[
        str | None, typer.Option("-p", "--product", help="Target product ID under products/.")
    ] = None,
    note: Annotated[
        str,
        typer.Option("--note", "-m", help="Human engineering rationale / requirement change note."),
    ] = "Iterative spec update",
    author: Annotated[
        str, typer.Option("--author", help="Human/engineer author name.")
    ] = "engineer",
    approve_gate: Annotated[
        list[str] | None,
        typer.Option("--approve-gate", help="Explicit HITL gate approval(s)."),
    ] = None,
    baseline: Annotated[
        Path | None,
        typer.Option("--baseline", help="Optional baseline ICD YAML for diffing."),
    ] = None,
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Cascade ICD/human-input changes across impacted stages, show deltas & log ledger."""
    ctx = _ctx(repo_root, product)
    try:
        res = run_product_iteration(
            product_root=ctx.product_root,
            human_input_note=note,
            author=author,
            human_approvals=approve_gate or [],
            strict_hitl=True,
            repo_root=ctx.repo_root,
            baseline_icd_path=baseline,
            run_pipeline=True,
            record_ledger=True,
        )
    except IterationApprovalRequiredError as exc:
        console.print(f"[red]HITL Approval Gate Blocked:[/red] {exc}")
        raise typer.Exit(code=2) from exc

    delta_tbl = Table(
        title=f"Iteration {res['iteration_id']} ({ctx.product_id}) — Before / After Delta"
    )
    delta_tbl.add_column("Metric", style="cyan")
    delta_tbl.add_column("Before")
    delta_tbl.add_column("After")
    delta_tbl.add_column("Delta")
    for k, vals in res["metric_deltas"].items():
        d_str = f"{vals['delta']:+.4f}" if isinstance(vals["delta"], float) else "—"
        delta_tbl.add_row(k, str(vals["before"]), str(vals["after"]), d_str)
    console.print(delta_tbl)

    for st_num, st_res in sorted(res["stage_results"].items()):
        color = "green" if st_res["passed"] else "red"
        status = "PASS" if st_res["passed"] else "FAIL"
        console.print(f"[{color}]Stage {st_num} {status}[/{color}]")
        for msg in st_res["issues"]:
            console.print(f"  - {msg}")

    console.print(
        f"Recorded `[cyan]{res['iteration_id']}[/cyan]` in "
        f"`products/{ctx.product_id}/spec/iterations.yaml`."
    )
    if not res["all_stages_passed"]:
        raise typer.Exit(code=1)


@mcad_app.command("build")
def mcad_build(
    product: Annotated[
        str | None, typer.Option("-p", "--product", help="Target product ID under products/.")
    ] = None,
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Build or ingest product MCAD via the product's resolved Stage 2 `GeometryProvider`."""
    ctx = _ctx(repo_root, product)
    icd, _, s1_issues = load_and_validate_icd(ctx.icd_path, repo_root=ctx.product_root)
    if s1_issues:
        console.print(f"[red]Stage 1 invalid:[/red] {s1_issues[0].message}")
        raise typer.Exit(code=1)

    provider_id = resolve_geometry_provider_id(icd)
    provider = get_default_registry().get_geometry(provider_id)
    try:
        manifest, geo_issues = provider.build_or_ingest(ctx.product_root)
    except ImportError as exc:
        console.print(
            f"[red]Geometry provider '{provider_id}' missing dependency:[/red] {exc}\n"
            "Run inside the Verification Docker container or install `--extra mcad`."
        )
        raise typer.Exit(code=1) from exc

    if geo_issues:
        console.print(f"[red]MCAD ({provider_id}) reported {len(geo_issues)} issue(s):[/red]")
        for item in geo_issues:
            console.print(f"  - [{item.category}] {item.message}")
        raise typer.Exit(code=1)

    console.print(
        f"[green]MCAD built ({provider_id})[/green] {manifest['product_id']}: "
        f"{len(manifest['parts'])} parts, dry_mass={manifest['total_dry_mass_kg']:.3f} kg "
        f"(budget {manifest['mass_budget_kg']:.2f} kg), "
        f"interferences={len(manifest['interferences'])}."
    )


@sim_app.command("run")
def sim_run(
    product: Annotated[
        str | None, typer.Option("-p", "--product", help="Target product ID under products/.")
    ] = None,
    skip_fea: Annotated[
        bool,
        typer.Option("--skip-fea", help="Skip CalculiX FEA backend."),
    ] = False,
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Run all Stage 3 `PhysicsBackendPlugin` analyses active for the product's DomainProfile."""
    ctx = _ctx(repo_root, product)
    icd, _, s1_issues = load_and_validate_icd(ctx.icd_path, repo_root=ctx.product_root)
    if s1_issues:
        console.print(f"[red]Stage 1 invalid:[/red] {s1_issues[0].message}")
        raise typer.Exit(code=1)

    profile = resolve_domain_profile(icd)
    reg = get_default_registry()
    for backend_id in profile.physics_backend_ids:
        if skip_fea and backend_id == "calculix_linear_fea":
            continue
        if backend_id == "mujoco_kinematics":
            sizing = run_workspace_and_inverse_dynamics(ctx.product_root)
            ws = sizing["workspace_check"]
            console.print(
                f"[green]MuJoCo Sim complete ({ctx.product_id}):[/green] "
                f"reachability={ws['reachability_pct']:.1f}% "
                f"(collisions={ws['self_collision_count']}), "
                f"max_effort_util={sizing['max_torque_utilization_pct']:.1f}%, "
                f"peak_power={sizing['power_estimate']['peak_electrical_w']:.1f} W."
            )
        elif backend_id == "calculix_linear_fea":
            fea = run_linear_static_fea(ctx.product_root)
            console.print(
                f"[green]CalculiX FEA complete ({ctx.product_id}):[/green] {fea['part']} "
                f"max_vm={fea['max_von_mises_mpa']:.2f} MPa, "
                f"max_disp={fea['max_displacement_mm']:.4f} mm, "
                f"SF={fea['safety_factor']:.2f} (target >= {fea['target_min_safety_factor']:.1f})."
            )
        elif backend_id in reg.physics_backends:
            rep = reg.get_physics(backend_id).run_analysis(ctx.product_root, icd)
            if not rep.passed:
                for gi in rep.issues:
                    console.print(f"[red]  - [{gi.category}][/red] {gi.message}")
                raise typer.Exit(code=1)
            console.print(f"[green]Physics backend '{backend_id}' PASS ({ctx.product_id}).[/green]")


@sim_app.command("calibrate")
def sim_calibrate(
    log_file: Annotated[Path, typer.Argument(help="JSON bench sweep telemetry log path.")],
    product: Annotated[
        str | None, typer.Option("-p", "--product", help="Target product ID under products/.")
    ] = None,
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Fit physical joint damping & Coulomb friction from bench logs (`R-09`)."""
    ctx = _ctx(repo_root, product)
    report = run_calibration_from_file(ctx.product_root, log_file)
    console.print(
        f"[green]Calibration complete ({ctx.product_id}):[/green] "
        "artifacts/sim/calibration_report.json"
    )
    for jid, vals in report["calibrated_joints"].items():
        console.print(
            f"  - {jid}: damping={vals['estimated_damping_nm_s_rad']:.5f} Nm*s/rad, "
            f"friction={vals['estimated_friction_nm']:.5f} Nm (RMSE={vals['rmse_nm']:.5f} Nm)"
        )


@ecad_app.command("build-sch")
def ecad_build_sch(
    product: Annotated[
        str | None, typer.Option("-p", "--product", help="Target product ID under products/.")
    ] = None,
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Generate KiCad 9.x schematic from product ICD."""
    ctx = _ctx(repo_root, product)
    out_path = build_kicad_schematic(ctx.product_root)
    console.print(
        f"[green]KiCad schematic generated ({ctx.product_id}):[/green] "
        f"{out_path.relative_to(ctx.product_root)}"
    )


@ecad_app.command("build-breadboard")
def ecad_build_breadboard(
    product: Annotated[
        str | None, typer.Option("-p", "--product", help="Target product ID under products/.")
    ] = None,
    open_browser: Annotated[
        bool,
        typer.Option("--open", help="Open the interactive HTML wiring viewer in your browser."),
    ] = False,
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Generate interactive HTML bench wiring viewer, Markdown guide & WireViz YAML."""
    ctx = _ctx(repo_root, product)
    res = build_breadboard_artifacts(ctx.product_root, compile_wireviz=True)
    console.print(
        f"[green]Breadboard guide generated ({ctx.product_id}):[/green]\n"
        f"  - {res.viewer_html.relative_to(ctx.product_root)} (interactive browser viewer)\n"
        f"  - {res.guide_md.relative_to(ctx.product_root)}\n"
        f"  - {res.wireviz_yml.relative_to(ctx.product_root)}"
    )
    if res.compiled_svg is not None:
        console.print(f"  - {res.compiled_svg.relative_to(ctx.product_root)} (WireViz compiled)")
    if open_browser:
        import webbrowser

        webbrowser.open(res.viewer_html.as_uri())


@ecad_app.command("release")
def ecad_release(
    product: Annotated[
        str | None, typer.Option("-p", "--product", help="Target product ID under products/.")
    ] = None,
    human_approved: Annotated[
        bool,
        typer.Option("--human-approved", help="Explicit human approval attestation (HITL gate)."),
    ] = False,
    approver: Annotated[
        str,
        typer.Option("--approver", help="Human approver name for manufacturing release."),
    ] = "",
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Export HITL-gated manufacturing release package (Gerbers, drill, BOM, STEP)."""
    ctx = _ctx(repo_root, product)
    manifest = export_manufacturing_release(
        repo_root=ctx.product_root,
        human_approved=human_approved,
        approver=approver,
    )
    console.print(
        f"[green]Manufacturing release exported ({ctx.product_id})[/green] "
        f"(approved by {manifest['approved_by']}): {len(manifest['files'])} file(s)."
    )


@twin_app.command("run")
def twin_run(
    product: Annotated[
        str | None, typer.Option("-p", "--product", help="Target product ID under products/.")
    ] = None,
    host: Annotated[str, typer.Option("--host", help="Bind host for Viser UI.")] = "127.0.0.1",
    port: Annotated[int, typer.Option("--port", help="Bind port for Viser UI.")] = 8080,
    record_mcap: Annotated[
        Path | None,
        typer.Option("--record-mcap", help="Optional .mcap file path for Lichtblick replay."),
    ] = None,
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Launch the interactive Viser 3D digital twin (`P2-D01` Option A)."""
    from cloud.twin.viser_twin import run_viser_digital_twin

    ctx = _ctx(repo_root, product)
    console.print(
        f"[green]Launching Viser 3D Digital Twin ({ctx.product_id})[/green] at "
        f"http://{host}:{port} (Ctrl+C to stop)..."
    )
    run_viser_digital_twin(ctx.product_root, host=host, port=port, record_mcap=record_mcap)


@eval_app.command("sil")
def eval_sil(
    product: Annotated[
        str | None, typer.Option("-p", "--product", help="Target product ID under products/.")
    ] = None,
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Run Stage 6 closed-loop SiL evaluation suite via the product's `EvalRunnerPlugin`."""
    ctx = _ctx(repo_root, product)
    icd, _, s1_issues = load_and_validate_icd(ctx.icd_path, repo_root=ctx.product_root)
    if s1_issues:
        console.print(f"[red]Stage 1 invalid:[/red] {s1_issues[0].message}")
        raise typer.Exit(code=1)
    profile = resolve_domain_profile(icd)
    runner = get_default_registry().get_eval(profile.eval_runner_id)
    rep = runner.run_sil_suite(ctx.product_root, icd)
    if not rep.passed:
        console.print(
            f"[red]Stage 6 SiL ({ctx.product_id}) failed with {len(rep.issues)} issue(s):[/red]"
        )
        for item in rep.issues:
            console.print(f"  - [{item.category}] {item.message}")
        raise typer.Exit(code=1)
    console.print(
        f"[green]Stage 6 SiL PASS ({ctx.product_id}):[/green] "
        f"{rep.metrics.get('scenarios_passed', 0)}/{rep.metrics.get('scenarios_total', 0)} "
        "nominal & fault scenarios passed."
    )


@eval_app.command("hil")
def eval_hil(
    product: Annotated[
        str | None, typer.Option("-p", "--product", help="Target product ID under products/.")
    ] = None,
    dry_run: Annotated[
        bool,
        typer.Option("--dry-run", help="Run mock-CAN loopback mode without physical bench."),
    ] = False,
    human_approved_hil: Annotated[
        bool,
        typer.Option("--human-approved-hil", help="Explicit human sign-off for live HIL motion."),
    ] = False,
    can_channel: Annotated[str, typer.Option("--can-channel")] = "can0",
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Run Stage 6 local HIL bench suite (`D-06` Option A, HITL-gated)."""
    ctx = _ctx(repo_root, product)
    cfg = HilBenchConfig(
        can_channel=can_channel,
        dry_run=dry_run,
        human_approved_hil=human_approved_hil,
    )
    report = run_hil_bench_suite(ctx.product_root, cfg)
    if not report["all_passed"]:
        console.print(f"[red]HIL ({ctx.product_id}) failed:[/red] {report['checks']}")
        raise typer.Exit(code=1)
    console.print(
        f"[green]HIL PASS ({ctx.product_id}, {report['mode']}):[/green] "
        f"{len(report['checks'])} checks OK."
    )


def _verify_single_product(
    ctx: ProductContext,
    stage: int | None,
    no_rebuild: bool,
) -> None:
    if stage is None or stage == 1:
        compile_cmd(
            product=ctx.product_id,
            check_diff=True,
            require_proto=False,
            repo_root=ctx.repo_root,
        )
        if stage == 1:
            return
    if stage is None or stage == 2:
        manifest, mcad_issues = verify_stage2_mcad(
            repo_root=ctx.product_root,
            rebuild_check=not no_rebuild,
        )
        if mcad_issues or manifest is None:
            console.print(
                f"[red]Stage 2 ({ctx.product_id}) failed with {len(mcad_issues)} issue(s):[/red]"
            )
            for issue in mcad_issues:
                console.print(f"  - [{issue.category}] {issue.message}")
            raise typer.Exit(code=1)
        dry_mass = manifest["total_dry_mass_kg"]
        budget = manifest["mass_budget_kg"]
        console.print(
            f"[green]Stage 2 PASS ({ctx.product_id}):[/green] {len(manifest['parts'])} watertight "
            f"parts, dry_mass={dry_mass:.3f} kg <= {budget:.2f} kg, 0 interferences, 0 drift."
        )
        if stage == 2:
            return
    if stage is None or stage == 3:
        sim_res, sim_issues = verify_stage3_sim(repo_root=ctx.product_root)
        if sim_issues:
            console.print(
                f"[red]Stage 3 ({ctx.product_id}) failed with {len(sim_issues)} issue(s):[/red]"
            )
            for sim_issue in sim_issues:
                console.print(f"  - [{sim_issue.category}] {sim_issue.message}")
            raise typer.Exit(code=1)
        if "sizing" in sim_res and "fea" in sim_res:
            sz = sim_res["sizing"]
            fea = sim_res["fea"]
            console.print(
                f"[green]Stage 3 PASS ({ctx.product_id}):[/green] 100% workspace reachable "
                f"(0 collisions), effort_util={sz['max_torque_utilization_pct']:.1f}%, "
                f"FEA SF={fea['safety_factor']:.2f}."
            )
        elif "thermal" in sim_res:
            th = sim_res["thermal"]
            console.print(
                f"[green]Stage 3 PASS ({ctx.product_id}):[/green] enclosed thermal "
                f"T_wall={th['estimated_shell_temp_c']:.1f} C <= "
                f"{th['max_allowed_temp_c']:.1f} C (P_diss={th['total_dissipated_w']:.2f} W)."
            )
        else:
            console.print(f"[green]Stage 3 PASS ({ctx.product_id}).[/green]")
        if stage == 3:
            return
    if stage is None or stage == 4:
        ecad_summary, ecad_issues = verify_stage4_ecad(
            repo_root=ctx.product_root, run_kicad_cli=True
        )
        if ecad_issues:
            console.print(
                f"[red]Stage 4 ({ctx.product_id}) failed with {len(ecad_issues)} issue(s):[/red]"
            )
            for ecad_issue in ecad_issues:
                console.print(f"  - [{ecad_issue.category}] {ecad_issue.message}")
            raise typer.Exit(code=1)
        console.print(
            f"[green]Stage 4 PASS ({ctx.product_id}):[/green] "
            f"{ecad_summary['verified_icd_pins']}/{ecad_summary['verified_icd_pins']} ICD pins "
            "matched, 0 derating violations, WireViz ampacity OK."
        )
        if stage == 4:
            return
    if stage is None or stage == 5:
        sw_summary, sw_issues = verify_stage5_software(repo_root=ctx.product_root)
        if sw_issues:
            console.print(
                f"[red]Stage 5 ({ctx.product_id}) failed with {len(sw_issues)} issue(s):[/red]"
            )
            for sw_issue in sw_issues:
                console.print(f"  - [{sw_issue.category}] {sw_issue.message}")
            raise typer.Exit(code=1)
        console.print(
            f"[green]Stage 5 PASS ({ctx.product_id}):[/green] HAL isolated, native SiL built "
            f"({sw_summary['native_sil_lib']}), firmware<->cloud Protobuf contract verified."
        )
        if stage == 5:
            return
    if stage is None or stage == 6:
        icd, _, _ = load_and_validate_icd(ctx.icd_path, repo_root=ctx.product_root)
        profile = resolve_domain_profile(icd)
        runner = get_default_registry().get_eval(profile.eval_runner_id)
        rep = runner.run_sil_suite(ctx.product_root, icd)
        if not rep.passed:
            console.print(
                f"[red]Stage 6 ({ctx.product_id}) failed with {len(rep.issues)} issue(s):[/red]"
            )
            for sil_issue in rep.issues:
                console.print(f"  - [{sil_issue.category}] {sil_issue.message}")
            raise typer.Exit(code=1)
        console.print(
            f"[green]Stage 6 PASS ({ctx.product_id}):[/green] "
            f"{rep.metrics.get('scenarios_passed', 0)}/{rep.metrics.get('scenarios_total', 0)} "
            "SiL nominal & fault-injection evals passed."
        )


@app.command()
def verify(
    product: Annotated[
        str | None, typer.Option("-p", "--product", help="Target product ID under products/.")
    ] = None,
    all_products: Annotated[
        bool,
        typer.Option("--all", help="Verify every discovered product under products/."),
    ] = False,
    stage: Annotated[
        int | None,
        typer.Option("--stage", min=1, max=6, help="Run a single verification stage (1-6)."),
    ] = None,
    no_rebuild: Annotated[
        bool,
        typer.Option("--no-rebuild", help="Skip fresh build123d rebuild check in Stage 2."),
    ] = False,
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Run deterministic Verification Plane gates for one or all products."""
    root = (repo_root or Path.cwd()).resolve()
    if all_products:
        pids = discover_products(root)
        if not pids:
            console.print("[red]No products found under products/.[/red]")
            raise typer.Exit(code=1)
        for pid in pids:
            console.rule(f"[bold cyan]Verifying product: {pid}[/bold cyan]")
            _verify_single_product(resolve_product(root, pid), stage=stage, no_rebuild=no_rebuild)
        return

    ctx = resolve_product(root, product_id=product)
    _verify_single_product(ctx, stage=stage, no_rebuild=no_rebuild)


if __name__ == "__main__":
    app()
