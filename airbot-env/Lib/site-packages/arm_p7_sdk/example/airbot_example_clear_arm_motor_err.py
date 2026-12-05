from ._entry import make_example_client_from_options, simple_example


@simple_example(help="Clear arm motor errors.")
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
    retry: bool = True,
):
    client = make_example_client_from_options(locals())
    try:
        accepted = client.clear_arm_motor_err(retry=retry)
        print("Clear arm motor error request accepted:", accepted)
    finally:
        client.close()
