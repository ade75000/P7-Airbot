from arm_p7_sdk import AirbotClient, Controller
from ._entry import (
    EXAMPLE_BLOCKING_TIMEOUT_MS,
    make_example_client_from_options,
    simple_example,
)


@simple_example(help="Return the Airbot arm to zero position.")
def run(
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
    motion_timeout_ms: int = EXAMPLE_BLOCKING_TIMEOUT_MS,
):
    client_arm = make_example_client_from_options(locals())
    controller_switched = False

    try:
        ok = client_arm.acquire_control()
        if not ok:
            raise RuntimeError(
                "Failed to acquire control (another client may be controlling)."
            )

        controller_switched = True
        res = client_arm.return_zero(timeout_ms=motion_timeout_ms)
        print("Return zero result:", res)

    finally:
        if controller_switched:
            try:
                client_arm.switch_controller(
                    Controller.idle,
                    timeout_ms=motion_timeout_ms,
                )
            except Exception:
                pass
        client_arm.close()
