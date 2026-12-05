"""7-DOF forward kinematics and official AIRBOT P7 joint/effort constants
(aligned with arm-p7-sdk 1.2.8 models.py)."""

from __future__ import annotations

import math
from typing import List, Tuple

NUM_JOINTS = 7

# Nominal AIRBOT P7 7-DOF link dimensions (meters)
BASE_HEIGHT = 0.145
SHOULDER_OFFSET = 0.120
UPPER_ARM = 0.280
FOREARM = 0.275
WRIST_1 = 0.085
WRIST_2 = 0.075
TOOL_LEN = 0.110

# Official P7C V3 joint limits from arm_p7_sdk.models.ARM_JOINT_RAW_LIMITS_V3 (rad)
JOINT_HARD_LOWER = [-2.9669, -2.5831, -2.9669, -2.4435, -2.9669, -0.78539, -1.5708]
JOINT_HARD_UPPER = [2.9669, 0.83775, 2.9669, 0.17452, 2.9669, 0.78539, 1.2217]

# Official P7 effort/current-threshold upper bounds from arm_p7_sdk.models.ARM_JOINT_EFFORT_LIMITS
JOINT_RATED_TORQUE = [70.0, 70.0, 40.0, 40.0, 12.0, 12.0, 12.0]

# Official SDK physical speed validation range (rad/s) for AirbotClient.set_arm_speed
SDK_MIN_PHYS_SPEED = 0.17507044 * math.pi + 0.01  # ~0.56 rad/s
SDK_MAX_PHYS_SPEED = 2.5 * math.pi - 0.01         # ~7.84 rad/s

JOINT_NAMES_FR = [
    "J1 · Base (rotation)",
    "J2 · Épaule (inclinaison)",
    "J3 · Bras supérieur (roulis)",
    "J4 · Coude (flexion)",
    "J5 · Avant-bras (roulis)",
    "J6 · Poignet (tangage)",
    "J7 · Bride / Outil (rotation)",
]


def _rot_z(a: float) -> List[List[float]]:
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def _rot_y(a: float) -> List[List[float]]:
    c, s = math.cos(a), math.sin(a)
    return [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]


def _rot_x(a: float) -> List[List[float]]:
    c, s = math.cos(a), math.sin(a)
    return [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]


def _mat_mul(a: List[List[float]], b: List[List[float]]) -> List[List[float]]:
    return [
        [sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
        for i in range(3)
    ]


def _mat_vec(m: List[List[float]], v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


def _add(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def forward_kinematics(q: List[float]) -> Tuple[List[List[float]], List[float]]:
    """Return 3D positions of 8 skeleton points (base..J7..TCP) and TCP [x, y, z] in meters."""
    q1, q2, q3, q4, q5, q6, q7 = q[:NUM_JOINTS]

    p0 = (0.0, 0.0, 0.0)
    r = _rot_z(q1)
    p1 = (0.0, 0.0, BASE_HEIGHT)

    # J2: Shoulder pitch
    r = _mat_mul(r, _rot_y(-q2))
    p2 = _add(p1, _mat_vec(r, (0.0, 0.0, SHOULDER_OFFSET)))

    # J3: Upper-arm roll
    r = _mat_mul(r, _rot_z(q3))
    p3 = _add(p2, _mat_vec(r, (0.0, 0.0, UPPER_ARM)))

    # J4: Elbow pitch (negative bends forward/down from vertical)
    r = _mat_mul(r, _rot_y(-q4))
    p4 = _add(p3, _mat_vec(r, (0.0, 0.0, FOREARM)))

    # J5: Forearm roll
    r = _mat_mul(r, _rot_z(q5))
    p5 = _add(p4, _mat_vec(r, (0.0, 0.0, WRIST_1)))

    # J6: Wrist pitch
    r = _mat_mul(r, _rot_y(q6))
    p6 = _add(p5, _mat_vec(r, (0.0, 0.0, WRIST_2)))

    # J7: Flange roll -> TCP
    r = _mat_mul(r, _rot_z(q7))
    p7 = _add(p6, _mat_vec(r, (0.0, 0.0, TOOL_LEN)))

    points = [
        [round(p[0], 4), round(p[1], 4), round(p[2], 4)]
        for p in (p0, p1, p2, p3, p4, p5, p6, p7)
    ]
    tcp = points[-1]
    return points, tcp


def gravity_torque_estimate(q: List[float]) -> List[float]:
    """Approximate static gravity torques (N·m) for the 7 joints in downward gravity."""
    _, q2, _, q4, _, q6, _ = q[:NUM_JOINTS]
    tau1 = 0.0
    tau2 = 4.2 * math.sin(-q2) + 1.8 * math.sin(-q2 - q4)
    tau3 = 0.15 * math.sin(q2)
    tau4 = 1.8 * math.sin(-q2 - q4)
    tau5 = 0.08 * math.sin(q6)
    tau6 = 0.35 * math.sin(-q2 - q4 + q6)
    tau7 = 0.0
    return [tau1, tau2, tau3, tau4, tau5, tau6, tau7]
