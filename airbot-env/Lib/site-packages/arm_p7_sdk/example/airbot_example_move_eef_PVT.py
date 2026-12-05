from arm_p7_sdk import AirbotClient, EEFMoveOptions, EEFControlMode
import time
from ._entry import make_example_client_from_options, simple_example


def parse_float_list(value: str) -> list[float]:
    items = [x.strip() for x in value.split(",") if x.strip()]
    if not items:
        return []
    return [float(x) for x in items]


@simple_example(help="Example of moving eef using PVT method.")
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
    pos: str = "",
    eff: str = "",
    hold_time_s: float = 1.0,
):
    pos_list = parse_float_list(pos) if pos.strip() else [0.0]
    eff_list = parse_float_list(eff) if eff.strip() else [5.0]

    client = make_example_client_from_options(locals())
    eef_mode_switched = False

    try:
        ok = client.acquire_control()
        if not ok:
            raise RuntimeError(
                "Failed to acquire control (another client may be controlling)."
            )

        sw_ok = client.switch_eef_control_mode(EEFControlMode.csp)
        if not sw_ok:
            raise RuntimeError("Failed to switch EEF control mode to PVT")
        eef_mode_switched = True

        spd = 200.0
        client.set_eef_speed(spd)

        options = EEFMoveOptions(
            eff=eff_list,
            blocking=False,
        )

        res = client.move_eef(pos_list, options)
        print("Move result:", res)

        if hold_time_s > 0.0:
            time.sleep(hold_time_s)

    finally:
        if eef_mode_switched:
            try:
                client.switch_eef_control_mode(EEFControlMode.idle)
            except Exception:
                pass
        client.close()
