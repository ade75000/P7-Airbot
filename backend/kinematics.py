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
    "J1 · Base (Yaw)",
    "J2 · Shoulder (Pitch)",
    "J3 · Upper Arm (Roll)",
    "J4 · Elbow (Pitch)",
    "J5 · Forearm (Roll)",
    "J6 · Wrist (Pitch)",
    "J7 · Flange / Tool (Roll)",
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


def forward_kinematics_pose(
    q: List[float],
) -> Tuple[List[List[float]], List[float], List[float]]:
    """Return 8 skeleton points, TCP [x, y, z] (m), and TCP orientation quaternion [qx, qy, qz, qw]."""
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
    tcp = [p7[0], p7[1], p7[2]]
    quat = rot_matrix_to_quat(r)
    return points, tcp, quat


def forward_kinematics(q: List[float]) -> Tuple[List[List[float]], List[float]]:
    """Return 3D positions of 8 skeleton points (base..J7..TCP) and TCP [x, y, z] in meters."""
    points, tcp, _ = forward_kinematics_pose(q)
    return points, tcp


def quat_normalize(q: List[float]) -> List[float]:
    """Normalize a [qx, qy, qz, qw] quaternion (falls back to identity if degenerate)."""
    qx, qy, qz, qw = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-12:
        return [0.0, 0.0, 0.0, 1.0]
    return [qx / n, qy / n, qz / n, qw / n]


def rot_matrix_to_quat(r: List[List[float]]) -> List[float]:
    """Convert a 3x3 rotation matrix to unit quaternion [qx, qy, qz, qw]."""
    tr = r[0][0] + r[1][1] + r[2][2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * s
        qx = (r[2][1] - r[1][2]) / s
        qy = (r[0][2] - r[2][0]) / s
        qz = (r[1][0] - r[0][1]) / s
    elif r[0][0] > r[1][1] and r[0][0] > r[2][2]:
        s = math.sqrt(max(1e-12, 1.0 + r[0][0] - r[1][1] - r[2][2])) * 2.0
        qw = (r[2][1] - r[1][2]) / s
        qx = 0.25 * s
        qy = (r[0][1] + r[1][0]) / s
        qz = (r[0][2] + r[2][0]) / s
    elif r[1][1] > r[2][2]:
        s = math.sqrt(max(1e-12, 1.0 + r[1][1] - r[0][0] - r[2][2])) * 2.0
        qw = (r[0][2] - r[2][0]) / s
        qx = (r[0][1] + r[1][0]) / s
        qy = 0.25 * s
        qz = (r[1][2] + r[2][1]) / s
    else:
        s = math.sqrt(max(1e-12, 1.0 + r[2][2] - r[0][0] - r[1][1])) * 2.0
        qw = (r[1][0] - r[0][1]) / s
        qx = (r[0][2] + r[2][0]) / s
        qy = (r[1][2] + r[2][1]) / s
        qz = 0.25 * s
    return quat_normalize([qx, qy, qz, qw])


def quat_to_rpy(q: List[float]) -> List[float]:
    """Convert [qx, qy, qz, qw] to extrinsic XYZ (intrinsic ZYX) [roll, pitch, yaw] in radians."""
    qx, qy, qz, qw = quat_normalize(q)
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return [roll, pitch, yaw]


def rpy_to_quat(rpy: List[float]) -> List[float]:
    """Convert extrinsic XYZ (intrinsic ZYX) [roll, pitch, yaw] (rad) to [qx, qy, qz, qw]."""
    roll, pitch, yaw = float(rpy[0]), float(rpy[1]), float(rpy[2])
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return quat_normalize([qx, qy, qz, qw])


def quat_slerp_step(
    q_curr: List[float],
    q_target: List[float],
    max_angle_rad: float,
) -> Tuple[List[float], bool]:
    """Move along shortest-arc SLERP from q_curr toward q_target by at most max_angle_rad."""
    a = quat_normalize(q_curr)
    b = quat_normalize(q_target)
    dot = sum(a[i] * b[i] for i in range(4))
    if dot < 0.0:
        b = [-x for x in b]
        dot = -dot
    dot = min(1.0, max(-1.0, dot))
    angle = 2.0 * math.acos(dot)
    if angle < 1e-6 or angle <= max_angle_rad:
        return b, False
    t = max_angle_rad / angle
    if dot > 0.9995:
        out = [a[i] + t * (b[i] - a[i]) for i in range(4)]
        return quat_normalize(out), True
    theta_0 = math.acos(dot)
    sin_theta_0 = math.sin(theta_0)
    s0 = math.sin((1.0 - t) * theta_0) / sin_theta_0
    s1 = math.sin(t * theta_0) / sin_theta_0
    out = [s0 * a[i] + s1 * b[i] for i in range(4)]
    return quat_normalize(out), True


def _quat_error_rotvec(q_curr: List[float], q_target: List[float]) -> List[float]:
    """Small-angle 3D rotation vector error from q_curr to q_target in world frame."""
    a = quat_normalize(q_curr)
    b = quat_normalize(q_target)
    dot = sum(a[i] * b[i] for i in range(4))
    if dot < 0.0:
        b = [-x for x in b]
    # q_err = b * conj(a)
    ax, ay, az, aw = -a[0], -a[1], -a[2], a[3]
    bx, by, bz, bw = b[0], b[1], b[2], b[3]
    ex = bw * ax + bx * aw + by * az - bz * ay
    ey = bw * ay - bx * az + by * aw + bz * ax
    ez = bw * az + bx * ay - by * ax + bz * aw
    ew = max(-1.0, min(1.0, bw * aw - bx * ax - by * ay - bz * az))
    sin_half = math.sqrt(ex * ex + ey * ey + ez * ez)
    if sin_half < 1e-9:
        return [0.0, 0.0, 0.0]
    angle = 2.0 * math.atan2(sin_half, ew)
    scale = angle / sin_half
    return [ex * scale, ey * scale, ez * scale]


def _solve_6x6(a: List[List[float]], b: List[float]) -> List[float]:
    """Gaussian elimination with partial pivoting for a 6x6 linear system."""
    n = 6
    m = [list(a[i]) + [b[i]] for i in range(n)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(m[r][col]))
        if abs(m[piv][col]) < 1e-12:
            return [0.0] * n
        m[col], m[piv] = m[piv], m[col]
        diag = m[col][col]
        for j in range(col, n + 1):
            m[col][j] /= diag
        for r in range(n):
            if r == col:
                continue
            f = m[r][col]
            for j in range(col, n + 1):
                m[r][j] -= f * m[col][j]
    return [m[i][n] for i in range(n)]


def _det_6x6(a: List[List[float]]) -> float:
    """Determinant of a 6x6 matrix via Gaussian elimination with partial pivoting."""
    n = 6
    m = [list(a[i]) for i in range(n)]
    det = 1.0
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(m[r][col]))
        if abs(m[piv][col]) < 1e-15:
            return 0.0
        if piv != col:
            m[col], m[piv] = m[piv], m[col]
            det = -det
        diag = m[col][col]
        det *= diag
        for r in range(col + 1, n):
            f = m[r][col] / diag
            for j in range(col + 1, n):
                m[r][j] -= f * m[col][j]
    return det


def compute_jacobian(q: List[float], *, rot_weight: float = 0.35) -> List[List[float]]:
    """Numerical 6x7 task Jacobian [linear_xyz; rot_weight * angular_xyz] at joint angles q."""
    eps = 1e-4
    _, cur_pos, cur_quat = forward_kinematics_pose(q)
    jac = [[0.0] * NUM_JOINTS for _ in range(6)]
    for j in range(NUM_JOINTS):
        qp = list(q)
        qp[j] += eps
        _, p_p, q_p = forward_kinematics_pose(qp)
        dp = [(p_p[i] - cur_pos[i]) / eps for i in range(3)]
        dr = [v / eps for v in _quat_error_rotvec(cur_quat, q_p)]
        for i in range(3):
            jac[i][j] = dp[i]
            jac[3 + i][j] = rot_weight * dr[i]
    return jac


# Keep-out and warning margins (rad / m) for AIRBOT P7 kinematic singularities
ELBOW_SINGULARITY_WARN_RAD = 0.22     # ~12.6° around J4 = 0 (arm straight)
ELBOW_SINGULARITY_CRIT_RAD = 0.12     # ~6.9°
WRIST_SINGULARITY_WARN_RAD = 0.18     # ~10.3° around J6 = 0 (J5/J7 collinear)
WRIST_SINGULARITY_CRIT_RAD = 0.08     # ~4.6°
OVERHEAD_SINGULARITY_WARN_M = 0.15    # horizontal distance from J1 base axis
OVERHEAD_SINGULARITY_CRIT_M = 0.10


def assess_singularity(q: List[float]) -> dict:
    """Assess proximity to elbow, wrist, and overhead singularities plus Jacobian manipulability."""
    q7 = [float(q[i]) for i in range(NUM_JOINTS)]
    points, tcp, _ = forward_kinematics_pose(q7)
    jac = compute_jacobian(q7, rot_weight=1.0)
    jjt = [
        [sum(jac[r][k] * jac[c][k] for k in range(NUM_JOINTS)) for c in range(6)]
        for r in range(6)
    ]
    manip = math.sqrt(max(0.0, _det_6x6(jjt)))

    q4_abs = abs(q7[3])
    q6_abs = abs(q7[5])
    # Wrist center (p5) horizontal radius from base axis J1
    wrist_xy = math.hypot(points[5][0], points[5][1])
    tcp_xy = math.hypot(tcp[0], tcp[1])
    min_xy = min(wrist_xy, tcp_xy) if points[5][2] > BASE_HEIGHT + 0.12 else 1.0

    reasons: List[str] = []
    near_elbow = q4_abs < ELBOW_SINGULARITY_WARN_RAD
    near_wrist = q6_abs < WRIST_SINGULARITY_WARN_RAD
    near_shoulder = min_xy < OVERHEAD_SINGULARITY_WARN_M

    crit = False
    warn = False

    if q4_abs < ELBOW_SINGULARITY_CRIT_RAD:
        crit = True
        reasons.append(f"Elbow singularity (J4={math.degrees(q7[3]):+.1f}° near 0°)")
    elif near_elbow:
        warn = True
        reasons.append(f"Approaching elbow singularity (J4={math.degrees(q7[3]):+.1f}°)")

    if q6_abs < WRIST_SINGULARITY_CRIT_RAD:
        crit = True
        reasons.append(f"Wrist singularity (J6={math.degrees(q7[5]):+.1f}° near 0°)")
    elif near_wrist:
        warn = True
        reasons.append(f"Approaching wrist singularity (J6={math.degrees(q7[5]):+.1f}°)")

    if min_xy < OVERHEAD_SINGULARITY_CRIT_M:
        crit = True
        reasons.append(f"Overhead shoulder singularity (r={min_xy * 100:.1f} cm from base axis)")
    elif near_shoulder:
        warn = True
        reasons.append(f"Approaching overhead singularity (r={min_xy * 100:.1f} cm)")

    if manip < 0.004:
        crit = True
        if not reasons:
            reasons.append(f"Low manipulability (w={manip:.4f})")
    elif manip < 0.012:
        warn = True
        if not reasons:
            reasons.append(f"Reduced manipulability (w={manip:.4f})")

    if crit:
        risk = "critical"
        vel_scale = 0.35
        damping = 0.18
    elif warn:
        risk = "warning"
        vel_scale = 0.65
        damping = 0.10
    else:
        risk = "ok"
        vel_scale = 1.0
        damping = 0.04

    return {
        "manipulability": round(manip, 5),
        "risk": risk,
        "velocity_scale": vel_scale,
        "damping": damping,
        "near_elbow": near_elbow,
        "near_wrist": near_wrist,
        "near_shoulder": near_shoulder,
        "reasons": reasons,
    }


def solve_cartesian_ik_step(
    q_curr: List[float],
    target_pos: List[float],
    target_quat: List[float],
    lower: List[float],
    upper: List[float],
    *,
    damping: float = 0.05,
    max_dq: float = 0.15,
    iterations: int = 1,
    avoid_singularities: bool = True,
) -> List[float]:
    """Damped least-squares (DLS) 6-DOF IK solver with adaptive damping and null-space singularity avoidance."""
    q = list(q_curr)
    for _ in range(max(1, int(iterations))):
        _, cur_pos, cur_quat = forward_kinematics_pose(q)
        pos_err = [target_pos[i] - cur_pos[i] for i in range(3)]
        rot_err = _quat_error_rotvec(cur_quat, target_quat)
        err6 = [
            pos_err[0],
            pos_err[1],
            pos_err[2],
            0.35 * rot_err[0],
            0.35 * rot_err[1],
            0.35 * rot_err[2],
        ]
        if sum(e * e for e in err6) < 1e-8:
            break

        jac = compute_jacobian(q, rot_weight=0.35)
        eff_damping = damping
        if avoid_singularities:
            sing = assess_singularity(q)
            eff_damping = max(damping, float(sing["damping"]))

        jjt = [[0.0] * 6 for _ in range(6)]
        for r in range(6):
            for c in range(6):
                jjt[r][c] = sum(jac[r][k] * jac[c][k] for k in range(NUM_JOINTS))
            jjt[r][r] += eff_damping * eff_damping

        y = _solve_6x6(jjt, err6)
        dq = [sum(jac[r][j] * y[r] for r in range(6)) for j in range(NUM_JOINTS)]

        # 7-DOF null-space projection to steer elbow (J4) and wrist (J6) away from singularities
        if avoid_singularities:
            q_null = [0.0] * NUM_JOINTS
            # Gentle centering away from hard joint limits
            for j in range(NUM_JOINTS):
                mid = 0.5 * (lower[j] + upper[j])
                span = max(upper[j] - lower[j], 1e-3)
                q_null[j] = 0.04 * (mid - q[j]) / span
            # Push J4 (elbow) away from 0 toward bent posture (-0.9 rad)
            if abs(q[3]) < 0.35:
                pref_dir = -1.0 if q[3] <= 0.0 else 1.0
                q_null[3] += pref_dir * 0.18 * (0.35 - abs(q[3]))
            # Push J6 (wrist) away from 0
            if abs(q[5]) < 0.25:
                pref_dir = 1.0 if q[5] >= 0.0 else -1.0
                q_null[5] += pref_dir * 0.15 * (0.25 - abs(q[5]))

            j_qnull = [sum(jac[r][k] * q_null[k] for k in range(NUM_JOINTS)) for r in range(6)]
            y_null = _solve_6x6(jjt, j_qnull)
            proj_qnull = [sum(jac[r][j] * y_null[r] for r in range(6)) for j in range(NUM_JOINTS)]
            for j in range(NUM_JOINTS):
                dq[j] += q_null[j] - proj_qnull[j]

        max_step = max(abs(x) for x in dq)
        if max_step > max_dq:
            s = max_dq / max_step
            dq = [x * s for x in dq]

        old_cost = sum(e * e for e in err6)
        step_scale = 1.0
        accepted = False
        for _ in range(4):
            q_cand = [
                min(max(q[i] + dq[i] * step_scale, lower[i]), upper[i])
                for i in range(NUM_JOINTS)
            ]
            _, c_pos, c_quat = forward_kinematics_pose(q_cand)
            c_pe = [target_pos[i] - c_pos[i] for i in range(3)]
            c_re = _quat_error_rotvec(c_quat, target_quat)
            c_err = [
                c_pe[0],
                c_pe[1],
                c_pe[2],
                0.35 * c_re[0],
                0.35 * c_re[1],
                0.35 * c_re[2],
            ]
            if sum(e * e for e in c_err) <= old_cost + 1e-9:
                q = q_cand
                accepted = True
                break
            step_scale *= 0.5
        if not accepted:
            break
    return q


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
