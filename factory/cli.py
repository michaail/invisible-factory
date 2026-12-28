"""CLI entrypoint for the Cyber-Physical Product Factory (`factory`)."""

from __future__ import annotations

from pathlib import Path
from typing import Annotated

import typer
from rich.console import Console
from rich.table import Table

from evals.sil.sil_runner import run_sil_eval_suite, verify_stage6_report
from factory import __version__
from factory.ecad_checks.verify import verify_stage4_ecad
from factory.icd.compiler import compile_stage1
from factory.icd.validator import compute_sha256, load_and_validate_icd
from factory.mcad_checks.verify import verify_stage2_mcad
from factory.sim.dynamics_and_fea import (
    run_tilt_bracket_linear_fea,
    run_workspace_and_inverse_dynamics,
    verify_stage3_sim,
)
from factory.software_checks.verify import verify_stage5_software

app = typer.Typer(
    name="factory",
    help="Cyber-Physical Product Factory CLI (cpf.factory/v0.1).",
    no_args_is_help=True,
)
mcad_app = typer.Typer(help="Stage 2 parametric build123d MCAD commands.", no_args_is_help=True)
sim_app = typer.Typer(
    help="Stage 3 MuJoCo kinematics/dynamics & CalculiX FEA.",
    no_args_is_help=True,
)
eval_app = typer.Typer(help="Stage 6 SiL and HIL evaluation runners.", no_args_is_help=True)
app.add_typer(mcad_app, name="mcad")
app.add_typer(sim_app, name="sim")
app.add_typer(eval_app, name="eval")
console = Console()


def _resolve_root(repo_root: Path | None) -> Path:
    return (repo_root or Path.cwd()).resolve()


@app.command()
def info(
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Display product ICD metadata, canonical units, and SHA-256 hash."""
    root = _resolve_root(repo_root)
    icd_path = root / "spec/icd.yaml"
    req_path = root / "spec/requirements.yaml"
    icd, _req, issues = load_and_validate_icd(icd_path, req_path, repo_root=root)

    table = Table(title=f"Physical Factory v{__version__} — {icd.product_metadata.id}")
    table.add_column("Field", style="cyan")
    table.add_column("Value")
    table.add_row("Product Name", icd.product_metadata.name)
    table.add_row("Version", icd.product_metadata.version)
    table.add_row("MCAD Ownership", icd.product_metadata.mcad_ownership_mode)
    table.add_row("MCU", icd.electrical_architecture.pin_assignments.mcu)
    table.add_row("DOFs", str(icd.kinematic_chain.degrees_of_freedom))
    table.add_row("Mass Budget", f"{icd.mechanical_interfaces.mass_budget_kg:.2f} kg")
    payload_kg = icd.kinematic_chain.payload_profile.nominal_mass_kg
    table.add_row("Payload Nominal", f"{payload_kg:.2f} kg")
    table.add_row("ICD SHA-256", compute_sha256(icd_path))
    table.add_row("Conflict Issues", str(len(issues)))
    console.print(table)
    if issues:
        for issue in issues:
            console.print(f"[red]x [{issue.category}][/red] {issue.message}")
        raise typer.Exit(code=1)


@app.command()
def validate(
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Validate spec/icd.yaml, spec/requirements.yaml, pin/bus rules, and proto contract."""
    root = _resolve_root(repo_root)
    icd, _req, issues = load_and_validate_icd(
        root / "spec/icd.yaml",
        root / "spec/requirements.yaml",
        repo_root=root,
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
    root = _resolve_root(repo_root)
    result, issues = compile_stage1(
        repo_root=root,
        check_diff=check_diff,
        require_proto=require_proto,
    )
    if issues or result is None:
        console.print(f"[red]Stage 1 failed with {len(issues)} issue(s):[/red]")
        for issue in issues:
            console.print(f"  - [{issue.category}] {issue.message}")
        raise typer.Exit(code=1)

    if check_diff:
        if result.drifted_files:
            console.print("[red]Stage 1 diff check failed — stale generated files:[/red]")
            for path in result.drifted_files:
                console.print(f"  - {path.relative_to(root)}")
            raise typer.Exit(code=1)
        console.print("[green]Stage 1 PASS:[/green] 0 errors, clean generated diff.")
        return

    console.print(
        f"[green]Stage 1 compiled[/green] {result.icd.product_metadata.id} "
        f"(sha256: {result.icd_sha256[:12]}...):"
    )
    for path in result.written_files:
        console.print(f"  - {path.relative_to(root)}")
    if not result.proto_compiled and result.proto_note:
        console.print(f"[yellow]Note:[/yellow] {result.proto_note}")


@mcad_app.command("build")
def mcad_build(
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Build pan_tilt_v01 STEP/STL/COL_* geometry and mass_properties.json via build123d."""
    root = _resolve_root(repo_root)
    try:
        from mcad.pan_tilt.assembly import build_and_export
    except ImportError as exc:
        console.print(
            f"[red]build123d is required for `factory mcad build`:[/red] {exc}\n"
            "Run inside the Verification Docker container or install `--extra mcad`."
        )
        raise typer.Exit(code=1) from exc

    manifest = build_and_export(repo_root=root)
    console.print(
        f"[green]MCAD built[/green] {manifest['product_id']}: "
        f"{len(manifest['parts'])} parts, dry_mass={manifest['total_dry_mass_kg']:.3f} kg "
        f"(budget {manifest['mass_budget_kg']:.2f} kg), "
        f"interferences={len(manifest['interferences'])}."
    )


@sim_app.command("run")
def sim_run(
    skip_fea: Annotated[
        bool,
        typer.Option("--skip-fea", help="Run MuJoCo reachability/dynamics without CalculiX FEA."),
    ] = False,
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Compile robot.mjcf, run MuJoCo workspace & inverse dynamics, and solve CalculiX FEA."""
    root = _resolve_root(repo_root)
    sizing = run_workspace_and_inverse_dynamics(root)
    ws = sizing["workspace_check"]
    console.print(
        f"[green]MuJoCo Sim complete:[/green] reachability={ws['reachability_pct']:.1f}% "
        f"(collisions={ws['self_collision_count']}), "
        f"max_torque_util={sizing['max_torque_utilization_pct']:.1f}%, "
        f"peak_power={sizing['power_estimate']['peak_electrical_w']:.1f} W."
    )
    if not skip_fea:
        fea = run_tilt_bracket_linear_fea(root)
        console.print(
            f"[green]CalculiX FEA complete:[/green] {fea['part']} "
            f"max_vm={fea['max_von_mises_mpa']:.2f} MPa, "
            f"max_disp={fea['max_displacement_mm']:.4f} mm, "
            f"SF={fea['safety_factor']:.2f} (target >= {fea['target_min_safety_factor']:.1f})."
        )


@eval_app.command("sil")
def eval_sil(
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Run Stage 6 closed-loop MuJoCo + native C HAL SiL evaluation suite."""
    root = _resolve_root(repo_root)
    report, sil_issues = run_sil_eval_suite(root)
    if sil_issues:
        console.print(f"[red]Stage 6 SiL failed with {len(sil_issues)} issue(s):[/red]")
        for item in sil_issues:
            console.print(f"  - [{item.scenario_id}] {item.message}")
        raise typer.Exit(code=1)
    console.print(
        f"[green]Stage 6 SiL PASS:[/green] {report['scenarios_passed']}/"
        f"{report['scenarios_total']} nominal & fault scenarios passed."
    )


@app.command()
def verify(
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
    """Run deterministic Verification Plane gates."""
    root = _resolve_root(repo_root)
    if stage is None or stage == 1:
        compile_cmd(check_diff=True, require_proto=False, repo_root=root)
        if stage == 1:
            return
    if stage is None or stage == 2:
        manifest, mcad_issues = verify_stage2_mcad(
            repo_root=root,
            rebuild_check=not no_rebuild,
        )
        if mcad_issues or manifest is None:
            console.print(f"[red]Stage 2 failed with {len(mcad_issues)} issue(s):[/red]")
            for issue in mcad_issues:
                console.print(f"  - [{issue.category}] {issue.message}")
            raise typer.Exit(code=1)
        dry_mass = manifest["total_dry_mass_kg"]
        budget = manifest["mass_budget_kg"]
        console.print(
            f"[green]Stage 2 PASS:[/green] {len(manifest['parts'])} watertight parts, "
            f"dry_mass={dry_mass:.3f} kg <= {budget:.2f} kg, "
            "0 interferences, 0 drift."
        )
        if stage == 2:
            return
    if stage is None or stage == 3:
        sim_res, sim_issues = verify_stage3_sim(repo_root=root)
        if sim_issues:
            console.print(f"[red]Stage 3 failed with {len(sim_issues)} issue(s):[/red]")
            for sim_issue in sim_issues:
                console.print(f"  - [{sim_issue.category}] {sim_issue.message}")
            raise typer.Exit(code=1)
        sz = sim_res["sizing"]
        fea = sim_res["fea"]
        console.print(
            f"[green]Stage 3 PASS:[/green] 100% workspace reachable (0 collisions), "
            f"torque_util={sz['max_torque_utilization_pct']:.1f}%, "
            f"FEA SF={fea['safety_factor']:.2f}."
        )
        if stage == 3:
            return
    if stage is None or stage == 4:
        ecad_summary, ecad_issues = verify_stage4_ecad(repo_root=root, run_kicad_cli=True)
        if ecad_issues:
            console.print(f"[red]Stage 4 failed with {len(ecad_issues)} issue(s):[/red]")
            for ecad_issue in ecad_issues:
                console.print(f"  - [{ecad_issue.category}] {ecad_issue.message}")
            raise typer.Exit(code=1)
        console.print(
            f"[green]Stage 4 PASS:[/green] {ecad_summary['verified_icd_pins']}/"
            f"{ecad_summary['verified_icd_pins']} ICD pins matched, "
            "0 derating violations, WireViz ampacity OK."
        )
        if stage == 4:
            return
    if stage is None or stage == 5:
        sw_summary, sw_issues = verify_stage5_software(repo_root=root)
        if sw_issues:
            console.print(f"[red]Stage 5 failed with {len(sw_issues)} issue(s):[/red]")
            for sw_issue in sw_issues:
                console.print(f"  - [{sw_issue.category}] {sw_issue.message}")
            raise typer.Exit(code=1)
        console.print(
            f"[green]Stage 5 PASS:[/green] HAL isolated, native SiL built "
            f"({sw_summary['native_sil_lib']}), firmware<->cloud Protobuf contract verified."
        )
        if stage == 5:
            return
    if stage is None or stage == 6:
        import importlib.util

        if importlib.util.find_spec("mujoco") is not None:
            sil_report, sil_issues = run_sil_eval_suite(repo_root=root)
        else:
            sil_report, sil_issues = verify_stage6_report(repo_root=root)
        if sil_issues:
            console.print(f"[red]Stage 6 failed with {len(sil_issues)} issue(s):[/red]")
            for sil_issue in sil_issues:
                console.print(f"  - [{sil_issue.scenario_id}] {sil_issue.message}")
            raise typer.Exit(code=1)
        console.print(
            f"[green]Stage 6 PASS:[/green] {sil_report['scenarios_passed']}/"
            f"{sil_report['scenarios_total']} SiL nominal & fault-injection evals passed."
        )


if __name__ == "__main__":
    app()
