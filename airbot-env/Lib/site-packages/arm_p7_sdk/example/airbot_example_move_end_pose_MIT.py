from arm_p7_sdk import (
    AirbotClient,
    Controller,
    CartesianMoveOptions,
    CartesianPose,
)
import time
import math
from ._entry import make_example_client_from_options, simple_example


def parse_float_list(value: str) -> list[float]:
    """
    Parse a comma-separated float list.

    Examples:
        "0,0,0,0,0,0"
        "0.0, 0.0, 0.0"
    """
    items = [x.strip() for x in value.split(",") if x.strip()]
    if not items:
        return []
    return [float(x) for x in items]


@simple_example(help="Example of moving end pose in MIT mode.")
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
    position: tuple[float, float, float] = (0.3, 0.0, 0.3),
    orientation: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0),
    torque: str = "",
    kp: str = "",
    kd: str = "",
    hold_time_s: float = 1.0,
):
    torque_list = parse_float_list(torque) if torque.strip() else [0.0] * 7
    kp_list = parse_float_list(kp) if kp.strip() else [0.0] * 7
    kd_list = parse_float_list(kd) if kd.strip() else [0.0] * 7

    if len(torque_list) != 7:
        raise ValueError("torque input must be 7-dimensional")
    if len(kp_list) != 7:
        raise ValueError("kp input must be 7-dimensional")
    if len(kd_list) != 7:
        raise ValueError("kd input must be 7-dimensional")

    client = make_example_client_from_options(locals())
    controller_switched = False

    try:
        ok = client.acquire_control()
        if not ok:
            raise RuntimeError(
                "Failed to acquire control (another client may be controlling)."
            )

        sw_ok = client.switch_controller(Controller.mit_control)
        if not sw_ok:
            raise RuntimeError("Failed to switch to mit_control")
        controller_switched = True

        spd = math.pi / 3
        client.set_arm_speed([spd] * 7)

        pose = CartesianPose(position=position, orientation=orientation)

        options = CartesianMoveOptions(
            torque=list(torque_list),
            kp=list(kp_list),
            kd=list(kd_list),
            blocking=False,
        )

        print(
            "\n!!!!!!!!!!!!! WARNING: You are about to SEND an EEF-MIT control command. !!!!!!!!!!!!!"
        )
        print(
            "MIT mode can cause violent motion and may damage the robot or cause injury."
        )
        print("Make sure the robot is in a safe area and E-Stop is reachable.\n")
        print("Note: The default value is a free-drive demo")

        print("Command will be sent with parameters:")
        print(f"  host            = {host}")
        print(f"  port            = {port}")
        print(f"  controller      = {Controller.mit_control}")
        print(f"  position        = {position}")
        print(f"  orientation     = {orientation}")
        print(f"  torque          = {tuple(torque_list)}")
        print(f"  kp              = {tuple(kp_list)}")
        print(f"  kd              = {tuple(kd_list)}")
        print(f"  hold_time       = {hold_time_s}s\n")

        confirm = input("Type 'yes i am sure' to continue: ").strip().lower()
        if confirm != "yes i am sure":
            print("Aborted by user. No MIT command was sent.")
            return

        res = client.move_end_pose(pose, options)
        print("Move result:", res)

        if hold_time_s > 0.0:
            time.sleep(hold_time_s)

    finally:
        if controller_switched:
            try:
                client.switch_controller(Controller.idle)
            except Exception:
                pass
        client.close()
