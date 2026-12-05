from arm_p7_sdk import (
    AirbotClient,
    Controller,
    CartesianPose,
    CartesianWaypointsMoveOptions,
)
import time
import math
from typing import Literal
from ._entry import (
    EXAMPLE_BLOCKING_TIMEOUT_MS,
    make_example_client_from_options,
    simple_example,
)


@simple_example(help="Example of moving end pose in mixed WAYPOINT mode.")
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
    waypoint1_position: tuple[float, float, float] = (0.4, 0.0, 0.3),
    waypoint1_orientation: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0),
    waypoint2_position: tuple[float, float, float] = (0.4, 0.0, 0.1),
    waypoint2_orientation: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0),
    waypoint3_position: tuple[float, float, float] = (0.4, 0.0, 0.5),
    waypoint3_orientation: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0),
    segment1_motion_type: Literal["ptp", "lin"] = "ptp",
    segment2_motion_type: Literal["ptp", "lin"] = "lin",
    sampling_time: float = 0.01,
    min_blend_radius: float = 0.005,
    allow_planning_time: float = 5.0,
    velocity_scaling_factor: float = 0.1,
    acceleration_scaling_factor: float = 1.0,
    motion_timeout_ms: int = EXAMPLE_BLOCKING_TIMEOUT_MS,
    hold_time_s: float = 0.0,
):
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
            CartesianPose(
                position=waypoint1_position,
                orientation=waypoint1_orientation,
            ),
            CartesianPose(
                position=waypoint2_position,
                orientation=waypoint2_orientation,
            ),
            CartesianPose(
                position=waypoint3_position,
                orientation=waypoint3_orientation,
            ),
        ]

        options = CartesianWaypointsMoveOptions(
            motion_type=segment1_motion_type,
            sampling_time=sampling_time,
            min_blend_radius=min_blend_radius,
            velocity_scaling_factor=velocity_scaling_factor,
            acceleration_scaling_factor=acceleration_scaling_factor,
            allow_planning_time=allow_planning_time,
            blocking=True,
            segments=[
                CartesianWaypointsMoveOptions(
                    motion_type=segment1_motion_type,
                    sampling_time=sampling_time,
                    min_blend_radius=min_blend_radius,
                    velocity_scaling_factor=velocity_scaling_factor,
                    acceleration_scaling_factor=acceleration_scaling_factor,
                    allow_planning_time=allow_planning_time,
                    blocking=True,
                ),
                CartesianWaypointsMoveOptions(
                    motion_type=segment2_motion_type,
                    sampling_time=sampling_time,
                    min_blend_radius=min_blend_radius,
                    velocity_scaling_factor=velocity_scaling_factor,
                    acceleration_scaling_factor=acceleration_scaling_factor,
                    allow_planning_time=allow_planning_time,
                    blocking=True,
                ),
            ],
        )

        res = client.move_end_pose_waypoints(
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
