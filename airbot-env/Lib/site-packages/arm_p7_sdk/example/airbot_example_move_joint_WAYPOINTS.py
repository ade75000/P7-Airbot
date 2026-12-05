from arm_p7_sdk import (
    AirbotClient,
    Controller,
    JointWaypointsMoveOptions,
)
import time
import math
from typing import Literal
from ._entry import (
    EXAMPLE_BLOCKING_TIMEOUT_MS,
    make_example_client_from_options,
    simple_example,
)


def parse_float_list(value: str) -> list[float]:
    """
    Parse a comma-separated float list.

    Examples:
        "1,-1,1,0,0,0"
        "0,-1,1,0,0,0"
    """
    items = [x.strip() for x in value.split(",") if x.strip()]
    if not items:
        return []
    return [float(x) for x in items]


@simple_example(help="Move arm joints using mixed WAYPOINT mode.")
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
    waypoint1: str = "",
    waypoint2: str = "",
    waypoint3: str = "",
    sampling_time: float = 0.01,
    min_blend_radius: float = 0.005,
    allow_planning_time: float = 5.0,
    velocity_scaling_factor: float = 0.1,
    acceleration_scaling_factor: float = 1.0,
    motion_timeout_ms: int = EXAMPLE_BLOCKING_TIMEOUT_MS,
    hold_time_s: float = 0.0,
):
    waypoint1_list = (
        parse_float_list(waypoint1)
        if waypoint1.strip()
        else [1.0, 0.2, 0.5, 0.0, 0.0, 0.0, 0.2]
    )
    waypoint2_list = (
        parse_float_list(waypoint2)
        if waypoint2.strip()
        else [0.0, -0.3, 0.1, -0.2, 0.1, 0.0, -0.2]
    )
    waypoint3_list = (
        parse_float_list(waypoint3)
        if waypoint3.strip()
        else [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    )

    if len(waypoint1_list) != 7:
        raise ValueError("waypoint1 input must be 7-dimensional")
    if len(waypoint2_list) != 7:
        raise ValueError("waypoint2 input must be 7-dimensional")
    if len(waypoint3_list) != 7:
        raise ValueError("waypoint3 input must be 7-dimensional")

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

        waypoints = [
            list(waypoint1_list),
            list(waypoint2_list),
            list(waypoint3_list),
        ]

        options = JointWaypointsMoveOptions(
            motion_type="ptp",
            sampling_time=sampling_time,
            min_blend_radius=min_blend_radius,
            velocity_scaling_factor=velocity_scaling_factor,
            acceleration_scaling_factor=acceleration_scaling_factor,
            allow_planning_time=allow_planning_time,
            blocking=True,
            segments=[
                JointWaypointsMoveOptions(
                    motion_type="ptp",
                    sampling_time=sampling_time,
                    min_blend_radius=min_blend_radius,
                    velocity_scaling_factor=velocity_scaling_factor,
                    acceleration_scaling_factor=acceleration_scaling_factor,
                    allow_planning_time=allow_planning_time,
                    blocking=True,
                ),
                JointWaypointsMoveOptions(
                    motion_type="ptp",
                    sampling_time=sampling_time,
                    min_blend_radius=min_blend_radius,
                    velocity_scaling_factor=velocity_scaling_factor,
                    acceleration_scaling_factor=acceleration_scaling_factor,
                    allow_planning_time=allow_planning_time,
                    blocking=True,
                ),
            ],
        )

        res = client.move_joint_waypoints(
            waypoints,
            options,
            timeout_ms=motion_timeout_ms,
        )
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
