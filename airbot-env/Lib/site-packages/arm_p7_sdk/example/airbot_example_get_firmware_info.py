from arm_p7_sdk import AirbotClient
from ._entry import make_example_client_from_options, simple_example


@simple_example(help="Example of getting firmware information.")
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
        states = client_arm.get_firmware_info()
        print(states)

    except KeyboardInterrupt:
        pass
    finally:
        client_arm.close()
