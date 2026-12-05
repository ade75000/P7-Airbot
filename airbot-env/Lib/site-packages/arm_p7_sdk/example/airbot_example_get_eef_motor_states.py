from arm_p7_sdk import AirbotClient
import time
from ._entry import make_example_client_from_options, simple_example


@simple_example(help="Example of getting eef motor states.")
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
    hz: float = 20.0,
    duration_s: float = 0.0,
):
    client_arm = make_example_client_from_options(locals())
    dt = 1.0 / max(hz, 1.0)

    try:
        t0 = time.time()

        while True:
            if duration_s > 0.0 and (time.time() - t0) >= duration_s:
                break

            states = client_arm.get_eef_motor_state()
            print("--------------------------------------------------------")
            if states is None:
                print("eef_motor_temp <unavailable>")
                print("eef_error_id <unavailable>")
            else:
                print("eef_motor_temp", states.eef_motor_temp)
                print("eef_error_id", states.eef_error_id)

            time.sleep(dt)

    except KeyboardInterrupt:
        pass
    finally:
        client_arm.close()
