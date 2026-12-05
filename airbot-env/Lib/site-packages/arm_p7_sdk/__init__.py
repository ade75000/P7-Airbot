"""
arm_p7_sdk

Top-level gRPC SDK for the Airbot Robot Arm series.

Examples:
    arm-p7-sdk examples run airbot_example_1f1
"""

from __future__ import annotations

from importlib.metadata import PackageNotFoundError, version

from .client import AirbotClient
from .exceptions import ClientNameConflictError, UnsupportedOperationError
from .models import (
    ARM_JOINT_LIMIT_MARGIN,
    ARM_JOINT_DEFAULT_EFFORTS,
    ARM_JOINT_EFFORT_LIMITS,
    ARM_JOINT_LIMITS,
    ARM_JOINT_LIMITS_V3,
    ARM_JOINT_LIMITS_V4,
    ARM_JOINT_LIMITS_V4_5_SZ,
    ARM_JOINT_LIMITS_V4_5_WX,
    ARM_JOINT_RAW_LIMITS,
    ARM_JOINT_RAW_LIMITS_V3,
    ARM_JOINT_RAW_LIMITS_V4,
    ARM_JOINT_RAW_LIMITS_V4_5_SZ,
    ARM_JOINT_RAW_LIMITS_V4_5_WX,
    Controller,
    ArmJointState,
    ArmFirmwareInfo,
    ArmMotorState,
    EEFJointState,
    EEFMotorState,
    ServiceState,
    ImuState,
    CartesianPose,
    JointMoveOptions,
    EEFMoveOptions,
    EEFControlMode,
    CartesianMoveOptions,
    JointWaypointsMoveOptions,
    CartesianWaypointsMoveOptions,
)

from . import utilities

__all__ = [
    "AirbotClient",
    "ClientNameConflictError",
    "UnsupportedOperationError",
    "ARM_JOINT_LIMIT_MARGIN",
    "ARM_JOINT_DEFAULT_EFFORTS",
    "ARM_JOINT_EFFORT_LIMITS",
    "ARM_JOINT_LIMITS",
    "ARM_JOINT_LIMITS_V3",
    "ARM_JOINT_LIMITS_V4",
    "ARM_JOINT_LIMITS_V4_5_SZ",
    "ARM_JOINT_LIMITS_V4_5_WX",
    "ARM_JOINT_RAW_LIMITS",
    "ARM_JOINT_RAW_LIMITS_V3",
    "ARM_JOINT_RAW_LIMITS_V4",
    "ARM_JOINT_RAW_LIMITS_V4_5_SZ",
    "ARM_JOINT_RAW_LIMITS_V4_5_WX",
    "Controller",
    "__version__",
    "ArmJointState",
    "ArmMotorState",
    "EEFJointState",
    "EEFMotorState",
    "ServiceState",
    "ImuState",
    "CartesianPose",
    "ArmFirmwareInfo",
    "JointMoveOptions",
    "EEFMoveOptions",
    "CartesianMoveOptions",
    "JointWaypointsMoveOptions",
    "CartesianWaypointsMoveOptions",
    "EEFControlMode",
    "utilities",
]

try:
    __version__ = version("arm-p7-sdk")
except PackageNotFoundError:
    __version__ = "0.0.0"
