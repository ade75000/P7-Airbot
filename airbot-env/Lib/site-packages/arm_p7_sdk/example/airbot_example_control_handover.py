from __future__ import annotations

from ._entry import make_example_client, simple_example


@simple_example(
    help="Demonstrate authority preemption and explicit handback without motion commands."
)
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
    low_source: str = "default",
    high_source: str = "teleoperation",
):
    """Exercise only control ownership; no FSM mode or motion command is sent."""
    common_options = dict(
        host=host,
        port=port,
        backend=backend,
        domain_id=domain_id,
        side=side,
        participant_name=participant_name,
        use_shared_memory=use_shared_memory,
        use_udp=use_udp,
        default_timeout_ms=default_timeout_ms,
        shutdown_on_close=shutdown_on_close,
    )
    low = make_example_client(
        **common_options,
        source_name=low_source,
        client_name="handover-demo-low",
    )
    high = make_example_client(
        **common_options,
        source_name=high_source,
        client_name="handover-demo-high",
    )

    with low, high:
        if not low.acquire_control():
            raise RuntimeError("low-priority demo client could not acquire an idle arm")
        print("low client lease acquired; no motion command was sent")

        if not high.acquire_control(preempt=True):
            raise RuntimeError(
                "preemption failed; ensure high_source is configured above low_source"
            )
        print("high client preempted the lease; FSM state was not changed")

        if not high.handover_to_previous():
            raise RuntimeError("no valid previous registered client was available")
        print("authority handed control back with a fresh lease")

        if not low.acquire_control():
            raise RuntimeError("restored client could not observe its handback lease")
        print("low client resumed lease renewal; still no motion command was sent")
        low.release_control()
