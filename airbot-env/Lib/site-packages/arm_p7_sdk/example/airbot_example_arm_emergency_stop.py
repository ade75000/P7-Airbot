from arm_p7_sdk import AirbotClient
import time
from ._entry import make_example_client_from_options, simple_example


@simple_example(help="Example of using emergency stop.")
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
):
    client_arm = make_example_client_from_options(locals())

    try:
        result = client_arm.set_arm_emergency_stop(mode=True)
        print("Set Emergency Stop:", result)

        time.sleep(3)

        result = client_arm.set_arm_emergency_stop(mode=False)
        print("Clear Emergency Stop:", result)

    finally:
        client_arm.close()
