from __future__ import annotations

import math

from dataclasses import dataclass, field
from enum import Enum
from typing import Final, Literal

from ._internal._utils import (
    ValidatedDataclass,
    choice,
    scalar,
    vec,
    _fmt_float,
    _fmt_seq,
)

_MAX_PHYS_SPD: Final = 2.5 * math.pi + 1e-3  # rad/s
"""Maximum allowed physical speed used by SDK-side validation."""

_MIN_PHYS_SPD: Final = 0.17507044 * math.pi - 1e-4  # rad/s
"""Minimum allowed physical speed used by SDK-side validation."""

_EEF_LINEAR_MM_TO_M: Final = 0.001
"""Conversion factor for public EEF linear command inputs from millimeters to meters."""

_MAX_G2_PHYS_SPD: Final = 1000.00  # mm/s, no margin
"""Maximum allowed physical linear speed for g2-series end effector used by SDK-side validation."""

_MIN_G2_PHYS_SPD: Final = 10.00  # mm/s, no margin
"""Minimum allowed physical linear speed for g2-series end effector used by SDK-side validation."""

ARM_JOINT_LIMIT_MARGIN: Final = 4e-3  # rad
"""Safety margin applied inside raw arm joint limits for commanded positions."""

ARM_JOINT_RAW_LIMITS_V3: Final[tuple[tuple[float, float], ...]] = (
    (-2.9669, 2.9669),
    (-2.5831, 0.83775),
    (-2.9669, 2.9669),
    (-2.4435, 0.17452),
    (-2.9669, 2.9669),
    (-0.78539, 0.78539),
    (-1.5708, 1.2217),
)
"""Raw P7C V3 arm joint limits, in radians."""

ARM_JOINT_RAW_LIMITS_V4: Final[tuple[tuple[float, float], ...]] = (
    (-2.9669, 2.9669),
    (-2.5831, 0.83775),
    (-2.9669, 2.9669),
    (-2.5307, 0.08726),
    (-2.9669, 2.9669),
    (-0.78539, 0.78539),
    (-1.5708, 1.2217),
)
"""Raw P7C V4 arm joint limits, in radians."""

ARM_JOINT_RAW_LIMITS_V4_5_WX: Final[tuple[tuple[float, float], ...]] = (
    (-2.9496, 2.9496),
    (-2.5656, 0.8203),
    (-2.9496, 2.9496),
    (-2.5133, 0.06981),
    (-2.9496, 2.9496),
    (-0.76794, 0.76794),
    (-1.5533, 1.2043),
)
"""Raw P7C V4.5 Wuxi arm joint limits, in radians."""

ARM_JOINT_RAW_LIMITS_V4_5_SZ: Final[tuple[tuple[float, float], ...]] = (
    (-2.9496, 2.9496),
    (-2.8623, 0.8203),
    (-2.9496, 2.9496),
    (-2.5133, 0.06981),
    (-2.9496, 2.9496),
    (-0.76794, 0.76794),
    (-1.5533, 1.2043),
)
"""Raw P7C V4.5 Shenzhen arm joint limits, in radians."""


def _apply_arm_joint_limit_margin(
    raw_limits: tuple[tuple[float, float], ...],
) -> tuple[tuple[float, float], ...]:
    return tuple(
        (min_v + ARM_JOINT_LIMIT_MARGIN, max_v - ARM_JOINT_LIMIT_MARGIN)
        for min_v, max_v in raw_limits
    )


ARM_JOINT_LIMITS_V3: Final[
    tuple[tuple[float, float], ...]
] = _apply_arm_joint_limit_margin(ARM_JOINT_RAW_LIMITS_V3)
"""P7C V3 command limits after applying the SDK safety margin."""

ARM_JOINT_LIMITS_V4: Final[
    tuple[tuple[float, float], ...]
] = _apply_arm_joint_limit_margin(ARM_JOINT_RAW_LIMITS_V4)
"""P7C V4 command limits after applying the SDK safety margin."""

ARM_JOINT_LIMITS_V4_5_WX: Final[
    tuple[tuple[float, float], ...]
] = _apply_arm_joint_limit_margin(ARM_JOINT_RAW_LIMITS_V4_5_WX)
"""P7C V4.5 Wuxi command limits after applying the SDK safety margin."""

ARM_JOINT_LIMITS_V4_5_SZ: Final[
    tuple[tuple[float, float], ...]
] = _apply_arm_joint_limit_margin(ARM_JOINT_RAW_LIMITS_V4_5_SZ)
"""P7C V4.5 Shenzhen command limits after applying the SDK safety margin."""

# Preserve the original public constants as V3 aliases. V3 is also the
# upstream fallback when the arm SN is absent or does not match a known rule.
ARM_JOINT_RAW_LIMITS: Final[tuple[tuple[float, float], ...]] = ARM_JOINT_RAW_LIMITS_V3
ARM_JOINT_LIMITS: Final[tuple[tuple[float, float], ...]] = ARM_JOINT_LIMITS_V3


def _arm_joint_limits_for_sn(
    arm_sn: str,
) -> tuple[tuple[float, float], ...]:
    normalized_sn = arm_sn.strip().upper()
    if len(normalized_sn) < 6:
        return ARM_JOINT_LIMITS_V3

    revision_code = normalized_sn[2:4]
    family_code = normalized_sn[4:6]
    if revision_code == "10" and family_code in {"CW", "CS"}:
        return ARM_JOINT_LIMITS_V4
    if revision_code == "11" and family_code == "CW":
        return ARM_JOINT_LIMITS_V4_5_WX
    if revision_code == "11" and family_code == "CS":
        return ARM_JOINT_LIMITS_V4_5_SZ

    return ARM_JOINT_LIMITS_V3


ARM_JOINT_EFFORT_LIMITS: Final[tuple[tuple[float, float], ...]] = (
    (0, 70.0),
    (0, 70.0),
    (0, 40.0),
    (0, 40.0),
    (0, 12.0),
    (0, 12.0),
    (0, 12.0),
)
"""Arm joint effort/current-threshold limits by motor type."""

ARM_JOINT_DEFAULT_EFFORTS: Final[tuple[float, ...]] = tuple(
    max(abs(min_v), abs(max_v)) for min_v, max_v in ARM_JOINT_EFFORT_LIMITS
)
"""Default arm joint effort/current-threshold values by motor type."""


class Controller(Enum):
    """
    Arm controller mode.

    Use this enum with :meth:`AirbotClient.switch_controller` to select how
    subsequent arm motion commands should be interpreted.
    """

    idle = 0
    """No arm motion commands are executed."""

    # Deprecated: arm direct-control/PVT mode is no longer exposed by the SDK.
    # direct_control = 1
    # """Execute direct position-style commands without full trajectory planning."""

    servo_control = 2
    """Execute real-time servo commands for joint or Cartesian tracking."""

    planning_control = 3
    """Execute planned motion requests, including single moves and waypoint paths."""

    mit_control = 4
    """Execute low-level force-style commands with torque, `kp`, and `kd` terms."""


@dataclass(frozen=True)
class ArmJointState:
    """
    Snapshot of the current arm joint state.
    """

    angles: tuple[float, ...]
    """Current joint positions in radians."""

    velocities: tuple[float, ...]
    """Current joint velocities, typically in radians per second."""

    efforts: tuple[float, ...]
    """Current effort-like feedback for each joint."""

    def __str__(self) -> str:
        n_d = 4
        max_len = 10
        return (
            "ArmJointState("
            f"angles={_fmt_seq(self.angles, n_d, max_len)}, "
            f"velocities={_fmt_seq(self.velocities, n_d, max_len)}, "
            f"efforts={_fmt_seq(self.efforts, n_d, max_len)})"
        )


@dataclass(frozen=True)
class ArmFirmwareInfo:
    """
    Hardware identity and firmware information reported by the service.
    """

    arm_sn: str
    """Arm serial number."""

    base_board_sn: str
    """Base-board serial number."""

    end_board_sn: str
    """End-board serial number."""

    arm_firmware_version: list[str]
    """Firmware versions for arm-side components."""

    arm_motor_type: list[str]
    """Motor type names for the arm joints."""

    eef_type: str
    """End-effector type name."""

    eef_firmware_version: str
    """End-effector firmware version."""

    end_board_firmware_version: str
    """End-board firmware version."""

    def __str__(self) -> str:
        n_d = 4
        max_len = 10
        return (
            "ArmFirmwareInfo(\n"
            f"arm_sn='{self.arm_sn}',\n"
            f"base_board_sn='{self.base_board_sn}',\n"
            f"end_board_sn='{self.end_board_sn}',\n"
            f"arm_motor_type={_fmt_seq(self.arm_motor_type, n_d, max_len)},\n"
            f"eef_type='{self.eef_type}',\n"
            f"arm_firmware_version={_fmt_seq(self.arm_firmware_version, n_d, max_len)},\n"
            f"eef_firmware_version='{self.eef_firmware_version}',\n"
            f"end_board_firmware_version='{self.end_board_firmware_version}'\n"
            ")"
        )


@dataclass(frozen=True)
class ArmMotorState:
    """
    Snapshot of arm motor telemetry.
    """

    motor_temperatures: tuple[float, ...]
    """Motor temperatures."""

    error_ids: tuple[int, ...]
    """Error identifiers for each motor."""

    def __str__(self) -> str:
        n_d = 2
        max_len = 10
        return (
            "ArmMotorState("
            f"motor_temperatures={_fmt_seq(self.motor_temperatures, n_d, max_len)}, "
            f"error_ids={_fmt_seq(self.error_ids, n_d=0, max_len=max_len)})"
        )


@dataclass(frozen=True)
class EEFJointState:
    """
    Snapshot of the current end-effector joint state.
    """

    eef_pos: tuple[float, ...]
    """Current linear end-effector positions in millimeters."""

    eef_vel: tuple[float, ...]
    """Current linear end-effector velocities in millimeters per second."""

    eef_eff: tuple[float, ...]
    """Raw effort/current-like feedback reported by the end-effector driver."""

    def __str__(self) -> str:
        n_d = 4
        return (
            "EEFJointState("
            f"eef_pos={_fmt_seq(self.eef_pos, n_d)}, "
            f"eef_vel={_fmt_seq(self.eef_vel, n_d)}, "
            f"eef_eff={_fmt_seq(self.eef_eff, n_d)})"
        )


@dataclass(frozen=True)
class EEFMotorState:
    """
    Snapshot of end-effector motor telemetry.
    """

    eef_motor_temp: tuple[float, ...]
    """End-effector motor temperatures."""

    eef_error_id: tuple[int, ...]
    """End-effector motor error identifiers."""

    def __str__(self) -> str:
        n_d = 2
        return (
            "EEFMotorState("
            f"eef_motor_temp={_fmt_seq(self.eef_motor_temp, n_d)}, "
            f"eef_error_id={_fmt_seq(self.eef_error_id, n_d=0)})"
        )


class EEFControlMode(Enum):
    """
    End-effector control mode.

    Use this enum with :meth:`AirbotClient.switch_eef_control_mode` before
    sending end-effector commands with :meth:`AirbotClient.move_eef`.
    """

    idle = 0
    """Do not execute end-effector control commands."""

    mit = 1
    """Accept force-style commands with torque, `kp`, and `kd` terms."""

    csp = 2
    """Accept position-style commands with current-threshold limits."""


@dataclass(frozen=True)
class ServiceState:
    """
    Snapshot of service availability and control state.
    """

    service_state: bool
    """Whether the service appears reachable and running."""

    fsm_state: str
    """Current high-level state as a human-readable string."""

    controller_state: str
    """Current controller state as a human-readable string."""

    valid: bool
    """Whether this snapshot is considered fresh by the SDK cache policy."""

    def __str__(self) -> str:
        return (
            "ServiceState("
            f"service_state={self.service_state}, "
            f"fsm_state={self.fsm_state!r}, "
            f"controller_state={self.controller_state!r}, "
            f"valid={self.valid})"
        )


@dataclass(frozen=True)
class ImuState:
    """
    Snapshot of IMU readings.
    """

    angular_velocity: tuple[float, ...]
    """Angular velocity as `(x, y, z)`."""

    linear_acceleration: tuple[float, ...]
    """Linear acceleration as `(x, y, z)`."""

    def __str__(self) -> str:
        n_d = 4
        return (
            "ImuState("
            f"angular_velocity={_fmt_seq(self.angular_velocity, n_d)}, "
            f"linear_acceleration={_fmt_seq(self.linear_acceleration, n_d)})"
        )


@dataclass(frozen=True)
class CartesianPose:
    """
    Cartesian pose expressed as position plus quaternion orientation.
    """

    position: tuple[float, float, float]
    """Position as `(x, y, z)`."""

    orientation: tuple[float, float, float, float]
    """Quaternion orientation as `(qx, qy, qz, qw)`."""

    def __str__(self) -> str:
        n_d = 4
        x, y, z = self.position
        qx, qy, qz, qw = self.orientation
        return (
            "CartesianPose("
            f"xyz=({_fmt_float(x, n_d)}, {_fmt_float(y, n_d)}, {_fmt_float(z, n_d)}), "
            f"xyzw=({_fmt_float(qx, n_d)}, {_fmt_float(qy, n_d)}, "
            f"{_fmt_float(qz, n_d)}, {_fmt_float(qw, n_d)}))"
        )


@dataclass
class JointMoveOptions(ValidatedDataclass):
    """
    Options for :meth:`AirbotClient.move_joint`.
    """

    eff: list[float] = vec(
        lambda: list(ARM_JOINT_DEFAULT_EFFORTS),
        elem_limits=ARM_JOINT_EFFORT_LIMITS,
        doc="Joint effort / current threshold.",
    )
    """Effort or current threshold for each arm joint."""

    torque: list[float] = vec(
        lambda: [3.50] * 7,
        elem_min=-2.00,
        elem_max=7.00,
        doc="Joint torque command.",
    )
    """Torque command for each arm joint."""

    kp: list[float] = vec(
        lambda: [0.1] * 7,
        elem_min=0.0,
        elem_max=5000.0,
        doc="Joint kp.",
    )
    """Proportional gain for each arm joint."""

    kd: list[float] = vec(
        lambda: [0.1] * 7,
        elem_min=0.0,
        elem_max=5000.0,
        doc="Joint kd.",
    )
    """Derivative gain for each arm joint."""

    motion_type: Literal["ptp", "ompl"] = choice(
        "ptp",
        values=("ptp", "ompl"),
    )
    """Joint planning motion type. Cartesian linear motion is not supported here."""

    use_collision: bool = False
    """Whether to enable collision-aware planning."""

    velocity_scaling_factor: float = scalar(0.4, min=0.01, max=1.0)
    """Velocity scaling factor for planned motion."""

    acceleration_scaling_factor: float = scalar(0.3, min=0.01, max=1.0)
    """Acceleration scaling factor for planned motion."""

    sampling_time: float = scalar(0.01, min=0.01, max=0.5)
    """Sampling time used by planning and interpolation."""

    allow_planning_time: float = scalar(0.5, min=0.01, max=60.0)
    """Maximum planning time in seconds."""

    circ_is_center: bool = False
    """Whether the circular reference should be interpreted as a center point."""

    max_retry_attempts: int = scalar(1, min=1, max=1000)
    """Maximum number of planning retry attempts."""

    ompl_planner_type: Literal["rrt_connect", "rrt_star", "prm", "est"] = choice(
        "rrt_connect",
        values=("rrt_connect", "rrt_star", "prm", "est"),
    )
    """OMPL planner type."""

    ompl_longest_valid_segment_fraction: float = scalar(0.01, min=1e-6, max=1.0)
    """OMPL longest valid segment fraction."""

    ompl_optimization_objective: str = "path_length"
    """OMPL optimization objective name."""

    ompl_simplify_solutions: bool = True
    """Whether to simplify OMPL solutions after planning."""

    ompl_interpolate: bool = True
    """Whether to interpolate OMPL solutions after planning."""

    ompl_minimum_waypoint_count: int = scalar(64, min=2, max=100000)
    """Minimum waypoint count for OMPL-interpolated output."""

    has_seed_start: bool = False
    """Whether `seed_start` should be used."""

    has_seed_goal: bool = False
    """Whether `seed_goal` should be used."""

    seed_start: list[float] = field(default_factory=list)
    """Joint seed for the start state."""

    seed_goal: list[float] = field(default_factory=list)
    """Joint seed for the goal state."""

    blocking: bool = False
    """Whether the call should wait for completion before returning."""


@dataclass
class EEFMoveOptions(ValidatedDataclass):
    """
    Options for :meth:`AirbotClient.move_eef`.
    """

    eff: list[float] = vec(
        lambda: [8.0],
        elem_min=0.0,
        elem_max=100.0,
        match_dof=False,
        doc="Raw end-effector current threshold in driver-native units.",
    )
    """Raw current threshold for each end-effector actuator in driver-native units."""

    torque: list[float] = vec(
        lambda: [10.00],
        elem_min=-30.00,
        elem_max=30.00,
        match_dof=False,
        doc="Raw end-effector torque command in driver-native units.",
    )
    """Raw torque command for each end-effector actuator in driver-native units."""

    kp: list[float] = vec(
        lambda: [0.1],
        elem_min=0.0,
        elem_max=5000.0,
        match_dof=False,
        doc="End-effector proportional gain.",
    )
    """Driver-native proportional gain for each end-effector actuator."""

    kd: list[float] = vec(
        lambda: [0.1],
        elem_min=0.0,
        elem_max=5000.0,
        match_dof=False,
        doc="End-effector derivative gain.",
    )
    """Driver-native derivative gain for each end-effector actuator."""

    blocking: bool = False
    """Whether the call should wait for completion before returning."""


@dataclass
class CartesianMoveOptions(ValidatedDataclass):
    """
    Options for :meth:`AirbotClient.move_end_pose`.
    """

    eff: list[float] = vec(
        lambda: list(ARM_JOINT_DEFAULT_EFFORTS),
        elem_limits=ARM_JOINT_EFFORT_LIMITS,
        doc="Joint effort / current threshold.",
    )
    """Effort or current threshold for each arm joint."""

    torque: list[float] = vec(
        lambda: [3.50] * 7,
        elem_min=-7.00,
        elem_max=7.00,
        doc="Joint torque command.",
    )
    """Torque command for each arm joint."""

    kp: list[float] = vec(
        lambda: [0.1] * 7,
        elem_min=0.0,
        elem_max=5000.0,
        doc="Joint kp.",
    )
    """Proportional gain for each arm joint."""

    kd: list[float] = vec(
        lambda: [0.1] * 7,
        elem_min=0.0,
        elem_max=5000.0,
        doc="Joint kd.",
    )
    """Derivative gain for each arm joint."""

    motion_type: Literal["ptp", "lin", "ompl"] = choice(
        "ptp",
        values=("ptp", "lin", "ompl"),
    )
    """Planning motion type to use when planning is enabled."""

    use_collision: bool = False
    """Whether to enable collision-aware planning."""

    velocity_scaling_factor: float = scalar(0.4, min=0.01, max=1.0)
    """Velocity scaling factor for planned motion."""

    acceleration_scaling_factor: float = scalar(0.3, min=0.01, max=1.0)
    """Acceleration scaling factor for planned motion."""

    sampling_time: float = scalar(0.01, min=0.01, max=0.5)
    """Sampling time used by planning and interpolation."""

    allow_planning_time: float = scalar(0.5, min=0.01, max=60.0)
    """Maximum planning time in seconds."""

    circ_is_center: bool = False
    """Whether the circular reference should be interpreted as a center point."""

    max_retry_attempts: int = scalar(1, min=1, max=1000)
    """Maximum number of planning retry attempts."""

    ompl_planner_type: Literal["rrt_connect", "rrt_star", "prm", "est"] = choice(
        "rrt_connect",
        values=("rrt_connect", "rrt_star", "prm", "est"),
    )
    """OMPL planner type."""

    ompl_longest_valid_segment_fraction: float = scalar(0.01, min=1e-6, max=1.0)
    """OMPL longest valid segment fraction."""

    ompl_optimization_objective: str = "path_length"
    """OMPL optimization objective name."""

    ompl_simplify_solutions: bool = True
    """Whether to simplify OMPL solutions after planning."""

    ompl_interpolate: bool = True
    """Whether to interpolate OMPL solutions after planning."""

    ompl_minimum_waypoint_count: int = scalar(64, min=2, max=100000)
    """Minimum waypoint count for OMPL-interpolated output."""

    has_seed_start: bool = False
    """Whether `seed_start` should be used."""

    has_seed_goal: bool = False
    """Whether `seed_goal` should be used."""

    seed_start: list[float] = field(default_factory=list)
    """Joint seed for the start state."""

    seed_goal: list[float] = field(default_factory=list)
    """Joint seed for the goal state."""

    blocking: bool = False
    """Whether the call should wait for completion before returning."""


@dataclass
class JointWaypointsMoveOptions(ValidatedDataclass):
    """
    Options for :meth:`AirbotClient.move_joint_waypoints`.
    """

    eff: list[float] = vec(
        lambda: list(ARM_JOINT_DEFAULT_EFFORTS),
        elem_limits=ARM_JOINT_EFFORT_LIMITS,
        doc="Joint effort / current threshold.",
    )
    """Effort or current threshold for the planned waypoint motion."""

    motion_type: Literal["ptp", "ompl"] = choice(
        "ptp",
        values=("ptp", "ompl"),
    )
    """Default motion type for each segment."""

    sampling_time: float = scalar(0.01, min=0.01, max=0.5)
    """Sampling time used by waypoint planning and interpolation."""

    min_blend_radius: float = scalar(0.005, min=0.0, max=10.0)
    """Minimum blend radius between adjacent segments."""

    velocity_scaling_factor: float = scalar(0.4, min=0.01, max=1.0)
    """Velocity scaling factor for each segment."""

    acceleration_scaling_factor: float = scalar(0.3, min=0.01, max=1.0)
    """Acceleration scaling factor for each segment."""

    allow_planning_time: float = scalar(0.5, min=0.01, max=60.0)
    """Maximum planning time for each segment."""

    enable_blend: bool = True
    """Whether blending is enabled between adjacent segments."""

    use_collision: bool = False
    """Whether to enable collision-aware planning for each segment."""

    circ_is_center: bool = False
    """Whether the circular reference should be interpreted as a center point."""

    max_retry_attempts: int = scalar(1, min=1, max=1000)
    """Maximum planning retry attempts for each segment."""

    ompl_planner_type: Literal["rrt_connect", "rrt_star", "prm", "est"] = choice(
        "rrt_connect",
        values=("rrt_connect", "rrt_star", "prm", "est"),
    )
    """OMPL planner type for each segment."""

    ompl_longest_valid_segment_fraction: float = scalar(0.01, min=1e-6, max=1.0)
    """OMPL longest valid segment fraction for each segment."""

    ompl_optimization_objective: str = "path_length"
    """OMPL optimization objective for each segment."""

    ompl_simplify_solutions: bool = True
    """Whether to simplify OMPL solutions for each segment."""

    ompl_interpolate: bool = True
    """Whether to interpolate OMPL solutions for each segment."""

    ompl_minimum_waypoint_count: int = scalar(64, min=2, max=100000)
    """Minimum OMPL waypoint count for each segment."""

    has_seed_start: bool = False
    """Whether `seed_start` should be used."""

    has_seed_goal: bool = False
    """Whether `seed_goal` should be used."""

    seed_start: list[float] = field(default_factory=list)
    """Joint seed for the segment start state."""

    seed_goal: list[float] = field(default_factory=list)
    """Joint seed for the segment goal state."""

    segments: list[JointWaypointsMoveOptions] = field(default_factory=list)
    """Optional per-segment overrides."""

    blocking: bool = False
    """Whether the call should wait for completion before returning."""


@dataclass
class CartesianWaypointsMoveOptions(ValidatedDataclass):
    """
    Options for :meth:`AirbotClient.move_end_pose_waypoints`.
    """

    eff: list[float] = vec(
        lambda: list(ARM_JOINT_DEFAULT_EFFORTS),
        elem_limits=ARM_JOINT_EFFORT_LIMITS,
        doc="Joint effort / current threshold.",
    )
    """Effort or current threshold for the planned waypoint motion."""

    motion_type: Literal["ptp", "lin", "ompl"] = choice(
        "ptp",
        values=("ptp", "lin", "ompl"),
    )
    """Default motion type for each segment."""

    sampling_time: float = scalar(0.01, min=0.01, max=0.5)
    """Sampling time used by waypoint planning and interpolation."""

    min_blend_radius: float = scalar(0.005, min=0.0, max=10.0)
    """Minimum blend radius between adjacent segments."""

    velocity_scaling_factor: float = scalar(0.4, min=0.01, max=1.0)
    """Velocity scaling factor for each segment."""

    acceleration_scaling_factor: float = scalar(0.3, min=0.01, max=1.0)
    """Acceleration scaling factor for each segment."""

    allow_planning_time: float = scalar(0.5, min=0.01, max=60.0)
    """Maximum planning time for each segment."""

    enable_blend: bool = True
    """Whether blending is enabled between adjacent segments."""

    use_collision: bool = False
    """Whether to enable collision-aware planning for each segment."""

    circ_is_center: bool = False
    """Whether the circular reference should be interpreted as a center point."""

    max_retry_attempts: int = scalar(1, min=1, max=1000)
    """Maximum planning retry attempts for each segment."""

    ompl_planner_type: Literal["rrt_connect", "rrt_star", "prm", "est"] = choice(
        "rrt_connect",
        values=("rrt_connect", "rrt_star", "prm", "est"),
    )
    """OMPL planner type for each segment."""

    ompl_longest_valid_segment_fraction: float = scalar(0.01, min=1e-6, max=1.0)
    """OMPL longest valid segment fraction for each segment."""

    ompl_optimization_objective: str = "path_length"
    """OMPL optimization objective for each segment."""

    ompl_simplify_solutions: bool = True
    """Whether to simplify OMPL solutions for each segment."""

    ompl_interpolate: bool = True
    """Whether to interpolate OMPL solutions for each segment."""

    ompl_minimum_waypoint_count: int = scalar(64, min=2, max=100000)
    """Minimum OMPL waypoint count for each segment."""

    has_seed_start: bool = False
    """Whether `seed_start` should be used."""

    has_seed_goal: bool = False
    """Whether `seed_goal` should be used."""

    seed_start: list[float] = field(default_factory=list)
    """Joint seed for the segment start state."""

    seed_goal: list[float] = field(default_factory=list)
    """Joint seed for the segment goal state."""

    segments: list[CartesianWaypointsMoveOptions] = field(default_factory=list)
    """Optional per-segment overrides."""

    blocking: bool = False
    """Whether the call should wait for completion before returning."""
