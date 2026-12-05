from arm_p7_sdk import AirbotClient, Controller, JointMoveOptions
import time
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
        "8,8,8,8,8,8"
    """
    items = [x.strip() for x in value.split(",") if x.strip()]
    if not items:
        return []
    return [float(x) for x in items]


@simple_example(help="Move arm joints using RRT_CONNECT mode.")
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
    sampling_time: float = 0.01,
    allow_planning_time: float = 5.0,
    velocity_scaling_factor: float = 0.1,
    acceleration_scaling_factor: float = 1.0,
    motion_timeout_ms: int = EXAMPLE_BLOCKING_TIMEOUT_MS,
    hold_time_s: float = 0.0,
):
    pos_list = parse_float_list(pos) if pos.strip() else [0.0] * 7
    eff_list = parse_float_list(eff) if eff.strip() else [8.0] * 7

    if len(pos_list) != 7:
        raise ValueError("pos input must be 7-dimensional")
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

        options = JointMoveOptions(
            motion_type="ompl",
            ompl_planner_type="rrt_connect",
            eff=list(eff_list),
            sampling_time=sampling_time,
            allow_planning_time=allow_planning_time,
            velocity_scaling_factor=velocity_scaling_factor,
            acceleration_scaling_factor=acceleration_scaling_factor,
            blocking=True,
        )

        res = client.move_joint(list(pos_list), options, timeout_ms=motion_timeout_ms)
        print("Move result:", res)

        if hold_time_s > 0.0:
            time.sleep(hold_time_s)

    except KeyboardInterrupt:
        pass
    finally:
        if controller_switched:
            try:
                client.switch_controller(Controller.idle, timeout_ms=motion_timeout_ms)
            except Exception:
                pass
        client.close()
