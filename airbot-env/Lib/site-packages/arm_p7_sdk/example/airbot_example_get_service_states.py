from arm_p7_sdk import AirbotClient
import time
from ._entry import make_example_client_from_options, simple_example


@simple_example(help="Example of getting service states.")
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
    hz: float = 10.0,
    duration_s: float = 0.0,
):
    client_arm = make_example_client_from_options(locals())
    dt = 1.0 / max(hz, 1.0)

    try:
        t0 = time.time()

        while True:
            if duration_s > 0.0 and (time.time() - t0) >= duration_s:
                break

            states = client_arm.get_service_state()
            print("--------------------------------------------------------")
            if states is None:
                print("service_state <unavailable>")
                print("fsm_state <unavailable>")
                print("controller_state <unavailable>")
            else:
                print("service_state", states.service_state)
                print("fsm_state", states.fsm_state)
                print("controller_state", states.controller_state)

            time.sleep(dt)

    except KeyboardInterrupt:
        pass
    finally:
        client_arm.close()
