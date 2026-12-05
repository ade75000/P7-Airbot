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
    servo_return_zero_before_planning,
    simple_example,
)

ARM_DOF = 7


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


def offset_pose(
    pose: CartesianPose, offset: tuple[float, float, float]
) -> CartesianPose:
    return CartesianPose(
        position=tuple(p + d for p, d in zip(pose.position, offset)),
        orientation=pose.orientation,
    )


@simple_example(help="Example of moving end pose in CIRCLE mode.")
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
    start_position: tuple[float, float, float] = (
        0.23418866689694243,
        -0.4371593614086427,
        0.17386167918932444,
    ),
    start_orientation: tuple[float, float, float, float] = (
        -0.40481481355587906,
        0.5687505045050638,
        -0.10157714452428095,
        0.7087523644131618,
    ),
    path_position: tuple[float, float, float] = (
        0.4074634331640592,
        -0.003085720148581516,
        0.13887622030812496,
    ),
    path_orientation: tuple[float, float, float, float] = (
        -0.5653234296238938,
        0.3978173184260318,
        0.390659332541122,
        0.607894799268035,
    ),
    target_position: tuple[float, float, float] = (
        0.1905078218141803,
        0.4454027506917877,
        0.20594751173211467,
    ),
    target_orientation: tuple[float, float, float, float] = (
        0.6859937139246385,
        0.10557380017524072,
        -0.6038567149775417,
        -0.3919488039897195,
    ),
    use_current_start: bool = True,
    path_offset: tuple[float, float, float] = (0.1, 0.1, 0.0),
    target_offset: tuple[float, float, float] = (0.1, 0.0, 0.0),
    use_current_joint_seed: bool = True,
    eff: str = "",
    sampling_time: float = 0.01,
    allow_planning_time: float = 5.0,
    velocity_scaling_factor: float = 0.1,
    acceleration_scaling_factor: float = 0.1,
    max_retry_attempts: int = 5,
    circ_is_center: bool = False,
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

        spd = math.pi / 3
        client.set_arm_speed([spd] * 7)
        controller_switched = True
        servo_return_zero_before_planning(client, timeout_ms=motion_timeout_ms)

        if use_current_start:
            start = client.get_end_pose()
            if start is None:
                raise RuntimeError("Failed to read current end pose")
            path = offset_pose(start, path_offset)
            target = offset_pose(start, target_offset)
        else:
            start = CartesianPose(
                position=start_position, orientation=start_orientation
            )
            path = CartesianPose(position=path_position, orientation=path_orientation)
            target = CartesianPose(
                position=target_position,
                orientation=target_orientation,
            )

        seed: list[float] = []
        if use_current_start and use_current_joint_seed:
            joint_state = client.get_arm_joint_state()
            if joint_state is not None and len(joint_state.angles) == ARM_DOF:
                seed = list(joint_state.angles)

        options = CartesianMoveOptions(
            eff=list(eff_list),
            sampling_time=sampling_time,
            allow_planning_time=allow_planning_time,
            velocity_scaling_factor=velocity_scaling_factor,
            acceleration_scaling_factor=acceleration_scaling_factor,
            max_retry_attempts=max_retry_attempts,
            circ_is_center=circ_is_center,
            has_seed_start=bool(seed),
            seed_start=seed,
            has_seed_goal=bool(seed),
            seed_goal=seed,
            blocking=True,
        )

        res = client.move_end_pose_circle(
            start,
            path,
            target,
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
