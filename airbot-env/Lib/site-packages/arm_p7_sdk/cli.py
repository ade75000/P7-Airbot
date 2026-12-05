from __future__ import annotations

import importlib.util
import pkgutil
from importlib import import_module
from importlib.metadata import PackageNotFoundError, version as pkg_version
from pathlib import Path

import typer

# ----------------------------------------------------------------------
# Typer app setup
# ----------------------------------------------------------------------

app = typer.Typer(
    add_completion=True,
    help="Airbot Arm SDK (gRPC) - CLI tools.",
    context_settings={
        "help_option_names": ["-h", "--help"],
    },
)

examples_app = typer.Typer(help="Run bundled examples.")

app.add_typer(examples_app, name="examples")


def _dist_version() -> str:
    """Get installed package version."""
    try:
        return pkg_version("arm-p7-sdk")
    except PackageNotFoundError:
        return "0.0.0"


def _list_examples() -> list[str]:
    """Discover available example modules."""
    import arm_p7_sdk.example as ex_pkg

    return sorted(
        m.name
        for m in pkgutil.iter_modules(ex_pkg.__path__)
        if not m.name.startswith("_")
    )


def _example_source_path(name: str) -> Path:
    """Return the source path for a bundled example without executing it."""
    if name not in _list_examples():
        typer.echo(f"Example '{name}' not found.", err=True)
        raise typer.Exit(code=1)

    spec = importlib.util.find_spec(f"arm_p7_sdk.example.{name}")
    if spec is None or spec.origin is None:
        typer.echo(f"Example '{name}' source not found.", err=True)
        raise typer.Exit(code=1)

    path = Path(spec.origin)
    if not path.is_file():
        typer.echo(f"Example '{name}' source not found.", err=True)
        raise typer.Exit(code=1)

    return path


def _example_name_completion(
    ctx: typer.Context,
    incomplete: str,
) -> list[str]:
    """Shell completion for example names."""
    try:
        names = _list_examples()
    except Exception:
        return []

    incomplete = incomplete.lower()
    return [n for n in names if n.lower().startswith(incomplete)]


@examples_app.command("list")
def examples_list() -> None:
    """
    List available example modules.
    """
    for name in _list_examples():
        typer.echo(name)


@examples_app.command("show")
def examples_show(
    name: str = typer.Argument(
        ...,
        help="Example module name",
        autocompletion=_example_name_completion,
    ),
    line_numbers: bool = typer.Option(
        False,
        "--line-numbers",
        "-n",
        help="Print source with line numbers.",
    ),
    path_only: bool = typer.Option(
        False,
        "--path",
        help="Print only the source file path.",
    ),
) -> None:
    """
    Show the source code for a bundled example.
    """
    path = _example_source_path(name)
    if path_only:
        typer.echo(str(path))
        return

    source = path.read_text(encoding="utf-8")
    if line_numbers:
        for idx, line in enumerate(source.splitlines(), start=1):
            typer.echo(f"{idx:4d}: {line}")
        if source.endswith("\n"):
            typer.echo()
        return

    typer.echo(source, nl=not source.endswith("\n"))


@examples_app.command(
    "run",
    context_settings={
        "allow_extra_args": True,
        "ignore_unknown_options": True,
    },
    add_help_option=False,
)
def examples_run(
    ctx: typer.Context,
    name: str = typer.Argument(
        ...,
        help="Example module name",
        autocompletion=_example_name_completion,
    ),
) -> None:
    """
    Run an example. All extra arguments are forwarded to the example.
    """
    full = f"arm_p7_sdk.example.{name}"

    try:
        module = import_module(full)
    except ModuleNotFoundError:
        typer.echo(f"Example '{name}' not found.", err=True)
        raise typer.Exit(code=1)

    if not hasattr(module, "main"):
        typer.echo(
            f"Example '{name}' has no main(argv) entry point.",
            err=True,
        )
        raise typer.Exit(code=1)

    module.main(list(ctx.args))


@app.command()
def version() -> None:
    """
    Show package version.
    """
    typer.echo(_dist_version())


def main() -> None:
    app()
