from arm_p7_sdk import (
    AirbotClient,
    Controller,
    CartesianMoveOptions,
    CartesianPose,
)
import time
import math
from ._entry import (
    EXAMPLE_BLOCKING_TIMEOUT_MS,
    make_example_client_from_options,
    simple_example,
)


def parse_float_list(value: str) -> list[float]:
    """
    Parse a comma-separated float list.

    Examples:
        "8,8,8,8,8,8"
        "8.0, 8.0, 8.0"
    """
    items = [x.strip() for x in value.split(",") if x.strip()]
    if not items:
        return []
    return [float(x) for x in items]


@simple_example(help="Example of moving end pose in RRT_CONNECT mode.")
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
    eff: str = "",
    sampling_time: float = 0.01,
    allow_planning_time: float = 5.0,
    velocity_scaling_factor: float = 0.1,
    acceleration_scaling_factor: float = 1.0,
    motion_timeout_ms: int = EXAMPLE_BLOCKING_TIMEOUT_MS,
    hold_time_s: float = 0.0,
):
    if eff.strip():
        eff_list = parse_float_list(eff)
    else:
        eff_list = [8.0] * 7

    if len(eff_list) != 7:
        raise ValueError("eff input must be 7-dimensional")

    client = make_example_client_from_options(locals())
    controller_switched = False

    try:
        ok = client.acquire_control()
        if not ok:
            raise RuntimeError(
                "Failed to acquire control (another client may be controlling)."
            )

        sw_ok = client.switch_controller(
            Controller.planning_control,
            timeout_ms=motion_timeout_ms,
        )
        if not sw_ok:
            raise RuntimeError("Failed to switch to planning_control")
        controller_switched = True

        spd = math.pi / 3
        client.set_arm_speed([spd] * 7)

        pose = CartesianPose(position=position, orientation=orientation)

        options = CartesianMoveOptions(
            eff=list(eff_list),
            motion_type="ompl",
            ompl_planner_type="rrt_connect",
            sampling_time=sampling_time,
            allow_planning_time=allow_planning_time,
            velocity_scaling_factor=velocity_scaling_factor,
            acceleration_scaling_factor=acceleration_scaling_factor,
            blocking=True,
        )

        res = client.move_end_pose(pose, options, timeout_ms=motion_timeout_ms)
        print("Move result:", res)

        if hold_time_s > 0.0:
            time.sleep(hold_time_s)

    finally:
        if controller_switched:
            try:
                client.switch_controller(Controller.idle, timeout_ms=motion_timeout_ms)
            except Exception:
                pass
        client.close()
