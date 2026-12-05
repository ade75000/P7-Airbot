from arm_p7_sdk import AirbotClient, Controller
import time
from ._entry import make_example_client_from_options, simple_example


@simple_example(help="Example of gravity compensation.")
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
    duration_s: float = 0.0,
):
    client = make_example_client_from_options(locals())

    try:
        ok = client.acquire_control()
        if not ok:
            raise RuntimeError(
                "Failed to acquire control (another client may be controlling)."
            )

        res = client.enter_gravity_compensation_mode()
        if not res:
            raise RuntimeError("Failed to enter gravity compensation mode")

        if duration_s > 0.0:
            time.sleep(duration_s)
        else:
            while True:
                time.sleep(1.0)

    except KeyboardInterrupt:
        pass
    finally:
        try:
            client.switch_controller(Controller.idle)
        except Exception:
            pass
        client.close()
