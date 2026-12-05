from __future__ import annotations

import inspect
from typing import Callable

import typer

from arm_p7_sdk import AirbotClient, Controller, JointMoveOptions

EXAMPLE_BLOCKING_TIMEOUT_MS = 10000


def make_example_client(
    *,
    host: str = "localhost",
    port: int = 50071,
    backend: str = "grpc",
    domain_id: int = 0,
    side: str = "none",
    participant_name: str = "",
    use_shared_memory: bool = True,
    use_udp: bool = True,
    default_timeout_ms: int = 3000,
    shutdown_on_close: bool = False,
    source_name: str = "default",
    client_name: str | None = None,
) -> AirbotClient:
    """Create an AirbotClient from the common example transport options."""
    return AirbotClient(
        host=host,
        port=port,
        backend=backend,
        domain_id=domain_id,
        side=side,
        participant_name=participant_name or None,
        use_shared_memory=use_shared_memory,
        use_udp=use_udp,
        default_timeout_ms=default_timeout_ms,
        shutdown_on_close=shutdown_on_close,
        source_name=source_name,
        client_name=client_name,
    )


def make_example_client_from_options(
    options: dict[str, object],
    *,
    host_key: str = "host",
    port_key: str = "port",
    side_key: str = "side",
    participant_name_key: str = "participant_name",
) -> AirbotClient:
    """Create a client from a run() function's local option dictionary."""
    return make_example_client(
        host=str(options.get(host_key, "localhost")),
        port=int(options.get(port_key, 50071)),
        backend=str(options.get("backend", "grpc")),
        domain_id=int(options.get("domain_id", 0)),
        side=str(options.get(side_key, "none")),
        participant_name=str(options.get(participant_name_key, "")),
        use_shared_memory=bool(options.get("use_shared_memory", True)),
        use_udp=bool(options.get("use_udp", True)),
        default_timeout_ms=int(options.get("default_timeout_ms", 3000)),
        shutdown_on_close=bool(options.get("shutdown_on_close", False)),
    )


def servo_return_zero_before_planning(
    client: AirbotClient,
    *,
    timeout_ms: int = EXAMPLE_BLOCKING_TIMEOUT_MS,
) -> None:
    if not client.switch_controller(Controller.servo_control, timeout_ms=timeout_ms):
        raise RuntimeError("Failed to switch to servo_control")

    options = JointMoveOptions(blocking=True)
    if not client.move_joint([0.0] * 7, options, timeout_ms=timeout_ms):
        raise RuntimeError("Failed to servo return to zero")

    if not client.switch_controller(Controller.planning_control, timeout_ms=timeout_ms):
        raise RuntimeError("Failed to switch to planning_control")


def simple_example(*, help: str) -> Callable:
    """
    Decorator to turn a function into a standard Airbot example CLI.
    The module will expose a `main(argv)` entrypoint.
    """

    def decorator(func: Callable) -> Callable:
        app = typer.Typer(
            help=help,
            context_settings={
                "help_option_names": ["-h", "--help"],
            },
        )

        app.callback(invoke_without_command=True)(func)

        module = inspect.getmodule(func)
        if not module:
            return lambda: 1
        module_name = module.__name__.split(".")[-1]

        prog_name = f"arm-p7-sdk examples run {module_name}"

        def main(argv=None):
            app(
                prog_name=prog_name,
                args=argv,
            )

        setattr(module, "main", main)

        setattr(module, "__example_app__", app)
        setattr(module, "__example_func__", func)

        return func

    return decorator
