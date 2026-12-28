"""CLI entrypoint for the Cyber-Physical Product Factory (`factory`)."""

from __future__ import annotations

from pathlib import Path
from typing import Annotated

import typer
from rich.console import Console
from rich.table import Table

from factory import __version__
from factory.icd.compiler import compile_stage1
from factory.icd.validator import compute_sha256, load_and_validate_icd

app = typer.Typer(
    name="factory",
    help="Cyber-Physical Product Factory CLI (cpf.factory/v0.1).",
    no_args_is_help=True,
)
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


@app.command()
def verify(
    stage: Annotated[
        int | None,
        typer.Option("--stage", min=1, max=6, help="Run a single verification stage (1-6)."),
    ] = None,
    repo_root: Annotated[Path | None, typer.Option("--root", help="Repository root path")] = None,
) -> None:
    """Run deterministic Verification Plane gates (Stage 1 implemented in Phase 0)."""
    root = _resolve_root(repo_root)
    if stage is None or stage == 1:
        compile_cmd(check_diff=True, require_proto=False, repo_root=root)
        if stage == 1:
            return
    if stage is not None and stage > 1:
        console.print(
            f"[yellow]Stage {stage}[/yellow] verification gate is scheduled for Phase 1 bring-up."
        )


if __name__ == "__main__":
    app()
