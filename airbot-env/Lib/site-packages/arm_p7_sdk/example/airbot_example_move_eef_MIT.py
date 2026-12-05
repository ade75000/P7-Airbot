from arm_p7_sdk import AirbotClient, EEFControlMode, EEFMoveOptions
import time
from ._entry import make_example_client_from_options, simple_example


def parse_float_list(value: str) -> list[float]:
    items = [x.strip() for x in value.split(",") if x.strip()]
    if not items:
        return []
    return [float(x) for x in items]


@simple_example(help="Example of moving eef using MIT method.")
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
    torque: str = "",
    kd: str = "",
    kp: str = "",
    hold_time_s: float = 1.0,
):
    pos_list = parse_float_list(pos) if pos.strip() else [70.0]
    torque_list = parse_float_list(torque) if torque.strip() else [10.0]
    kd_list = parse_float_list(kd) if kd.strip() else [0.0]
    kp_list = parse_float_list(kp) if kp.strip() else [0.0]

    client = make_example_client_from_options(locals())
    eef_mode_switched = False

    try:
        ok = client.acquire_control()
        if not ok:
            raise RuntimeError(
                "Failed to acquire control (another client may be controlling)."
            )

        spd = 200.0

        sw_ok = client.switch_eef_control_mode(EEFControlMode.mit)
        if not sw_ok:
            raise RuntimeError("Failed to switch EEF control mode to MIT")
        eef_mode_switched = True
        mode_desc = "EEFControlMode.mit"

        client.set_eef_speed(spd)

        options = EEFMoveOptions(
            torque=torque_list,
            kd=kd_list,
            kp=kp_list,
            blocking=False,
        )

        print(
            "\n!!!!!!!!!!!!! WARNING: You are about to SEND an EEF-MIT control command. !!!!!!!!!!!!!"
        )
        print(
            "MIT mode can cause violent motion and may damage the robot or cause injury."
        )
        print("Make sure the robot is in a safe area and E-Stop is reachable.\n")

        print("Command will be sent with parameters:")
        print(f"  host            = {host}")
        print(f"  port            = {port}")
        print(f"  mode            = {mode_desc}")
        print(f"  pos             = {pos_list}")
        print(f"  torque          = {torque_list}")
        print(f"  kp              = {kp_list}")
        print(f"  kd              = {kd_list}")
        print(f"  hold_time       = {hold_time_s}s\n")

        confirm = input("Type 'yes i am sure' to continue: ").strip().lower()
        if confirm != "yes i am sure":
            print("Aborted by user. No MIT command was sent.")
            return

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
