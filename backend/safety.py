"""7-DOF safety supervision layer for AIRBOT P7:
- Per-joint torque/effort ceilings (`eff` in JointMoveOptions + MIT error clamping)
- Per-joint velocity & acceleration clamping (rate-limited smooth trajectories)
- Automatic collision / over-torque stop
- Virtual table floor (Z min) protection
- Software Emergency Stop & explicit control-arming gate (read-only on connect)
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple
import math
import time

from .kinematics import (
    ELBOW_SINGULARITY_CRIT_RAD,
    JOINT_HARD_LOWER,
    JOINT_HARD_UPPER,
    JOINT_RATED_TORQUE,
    NUM_JOINTS,
    OVERHEAD_SINGULARITY_CRIT_M,
    WRIST_SINGULARITY_CRIT_RAD,
    assess_singularity,
    forward_kinematics,
    quat_normalize,
    quat_slerp_step,
)


@dataclass
class SafetyProfile:
    id: str
    name: str
    description: str
    max_vel: List[float]          # rad/s per joint (7)
    max_acc: List[float]          # rad/s^2 per joint (7)
    max_torque: List[float]       # effort / torque ceiling per joint (7)
    mit_kp: List[float]           # MIT stiffness gains (7)
    mit_kd: List[float]           # MIT damping gains (7)
    vel_scaling_ptp: float        # velocity_scaling_factor for PTP planning
    z_min_m: float                # Virtual table floor (meters)
    collision_margin: float       # Trip at collision_margin * max_torque
    contact_delta_torque: List[float] = field(default_factory=lambda: [2.2, 2.8, 2.0, 1.8, 1.0, 1.0, 0.8])
    max_linear_vel_m_s: float = 0.06     # Max Cartesian tool linear speed (m/s)
    max_angular_vel_rad_s: float = 0.22  # Max Cartesian tool angular speed (rad/s)


SAFETY_PROFILES: Dict[str, SafetyProfile] = {
    "debutant": SafetyProfile(
        id="debutant",
        name="Beginner · Ultra-Soft",
        description="Very low speed (≤ 20°/s) and ultra-sensitive contact detection: stops on light touch.",
        max_vel=[0.30, 0.30, 0.30, 0.35, 0.40, 0.40, 0.45],
        max_acc=[0.50, 0.50, 0.50, 0.60, 0.80, 0.80, 0.90],
        max_torque=[14.0, 18.0, 12.0, 10.0, 4.0, 4.0, 3.0],
        mit_kp=[18.0, 25.0, 18.0, 22.0, 8.0, 8.0, 6.0],
        mit_kd=[1.8, 2.0, 1.6, 1.8, 0.35, 0.35, 0.25],
        vel_scaling_ptp=0.08,
        z_min_m=0.08,
        collision_margin=0.85,
        contact_delta_torque=[2.2, 2.8, 2.0, 1.8, 1.0, 1.0, 0.8],
        max_linear_vel_m_s=0.06,
        max_angular_vel_rad_s=0.22,
    ),
    "collaboratif": SafetyProfile(
        id="collaboratif",
        name="Collaborative · Near People",
        description="Suited for working near people and fragile equipment (bounded effort and speed).",
        max_vel=[0.60, 0.60, 0.65, 0.70, 0.85, 0.85, 0.95],
        max_acc=[1.00, 1.00, 1.10, 1.20, 1.60, 1.60, 1.80],
        max_torque=[18.0, 24.0, 16.0, 14.0, 5.5, 5.5, 4.0],
        mit_kp=[35.0, 45.0, 35.0, 40.0, 12.0, 12.0, 10.0],
        mit_kd=[1.6, 1.8, 1.5, 1.6, 0.30, 0.30, 0.22],
        vel_scaling_ptp=0.15,
        z_min_m=0.06,
        collision_margin=0.88,
        contact_delta_torque=[3.5, 4.5, 3.0, 2.8, 1.5, 1.5, 1.2],
        max_linear_vel_m_s=0.14,
        max_angular_vel_rad_s=0.45,
    ),
    "atelier": SafetyProfile(
        id="atelier",
        name="Workshop Standard",
        description="Moderate speed and torque for a clear workspace, always safety-clamped.",
        max_vel=[1.05, 1.05, 1.15, 1.20, 1.40, 1.40, 1.60],
        max_acc=[1.80, 1.80, 2.00, 2.10, 2.60, 2.60, 2.80],
        max_torque=[24.0, 24.0, 16.0, 16.0, 6.5, 6.5, 5.5],
        mit_kp=[55.0, 70.0, 55.0, 65.0, 18.0, 18.0, 15.0],
        mit_kd=[1.4, 1.5, 1.4, 1.4, 0.25, 0.25, 0.20],
        vel_scaling_ptp=0.25,
        z_min_m=0.04,
        collision_margin=0.92,
        contact_delta_torque=[5.5, 6.5, 4.5, 4.0, 2.2, 2.2, 1.8],
        max_linear_vel_m_s=0.25,
        max_angular_vel_rad_s=0.75,
    ),
}


@dataclass
class SafetyLimits:
    profile_id: str = "debutant"
    speed_scale: float = 1.0          # 0.1 .. 1.0 multiplier on max_vel
    torque_scale: float = 1.0         # 0.2 .. 1.0 multiplier on max_torque
    stiffness_scale: float = 1.0      # 0.2 .. 1.0 multiplier on mit_kp
    max_vel: List[float] = field(default_factory=lambda: list(SAFETY_PROFILES["debutant"].max_vel))
    max_acc: List[float] = field(default_factory=lambda: list(SAFETY_PROFILES["debutant"].max_acc))
    max_torque: List[float] = field(default_factory=lambda: list(SAFETY_PROFILES["debutant"].max_torque))
    mit_kp: List[float] = field(default_factory=lambda: list(SAFETY_PROFILES["debutant"].mit_kp))
    mit_kd: List[float] = field(default_factory=lambda: list(SAFETY_PROFILES["debutant"].mit_kd))
    joint_lower: List[float] = field(default_factory=lambda: list(JOINT_HARD_LOWER))
    joint_upper: List[float] = field(default_factory=lambda: list(JOINT_HARD_UPPER))
    z_min_m: float = 0.08
    soft_margin_rad: float = 0.04
    collision_stop_enabled: bool = True
    singularity_avoidance_enabled: bool = True
    collision_margin: float = 0.85
    contact_sensitivity: float = 1.3  # 0.5 .. 2.0 (higher = more sensitive to sudden torque spikes)
    contact_delta_torque: List[float] = field(
        default_factory=lambda: list(SAFETY_PROFILES["debutant"].contact_delta_torque)
    )
    watchdog_timeout_s: float = 2.0
    max_linear_vel_m_s: float = 0.06
    max_angular_vel_rad_s: float = 0.22

    def effective_max_linear_vel(self) -> float:
        return round(self.max_linear_vel_m_s * self.speed_scale, 4)

    def effective_max_angular_vel(self) -> float:
        return round(self.max_angular_vel_rad_s * self.speed_scale, 4)

    def effective_max_vel(self) -> List[float]:
        return [round(v * self.speed_scale, 4) for v in self.max_vel]

    def effective_max_torque(self) -> List[float]:
        return [
            round(min(t * self.torque_scale, JOINT_RATED_TORQUE[i] * 0.65), 4)
            for i, t in enumerate(self.max_torque)
        ]

    def effective_contact_delta_torque(self) -> List[float]:
        """Torque deviation threshold (N·m) above resting/smooth baseline that trips contact stop."""
        sens = max(0.5, min(2.0, float(self.contact_sensitivity)))
        return [
            round(max(0.35, (d * self.torque_scale) / sens), 3)
            for d in self.contact_delta_torque
        ]

    def effective_kp(self) -> List[float]:
        return [round(k * self.stiffness_scale, 3) for k in self.mit_kp]

    def effective_kd(self) -> List[float]:
        return list(self.mit_kd)

    def soft_lower(self) -> List[float]:
        return [self.joint_lower[i] + self.soft_margin_rad for i in range(NUM_JOINTS)]

    def soft_upper(self) -> List[float]:
        return [self.joint_upper[i] - self.soft_margin_rad for i in range(NUM_JOINTS)]

    def to_dict(self) -> dict:
        return {
            "profile_id": self.profile_id,
            "speed_scale": self.speed_scale,
            "torque_scale": self.torque_scale,
            "stiffness_scale": self.stiffness_scale,
            "max_vel": self.max_vel,
            "effective_max_vel": self.effective_max_vel(),
            "max_acc": self.max_acc,
            "max_torque": self.max_torque,
            "effective_max_torque": self.effective_max_torque(),
            "mit_kp": self.effective_kp(),
            "mit_kd": self.effective_kd(),
            "z_min_m": self.z_min_m,
            "soft_lower": [round(x, 3) for x in self.soft_lower()],
            "soft_upper": [round(x, 3) for x in self.soft_upper()],
            "collision_stop_enabled": self.collision_stop_enabled,
            "singularity_avoidance_enabled": self.singularity_avoidance_enabled,
            "collision_margin": self.collision_margin,
            "contact_sensitivity": self.contact_sensitivity,
            "effective_contact_delta_torque": self.effective_contact_delta_torque(),
            "watchdog_timeout_s": self.watchdog_timeout_s,
        }


@dataclass
class SafeCommand:
    """Output of the safety supervisor at each 50 Hz control tick."""
    q_cmd: List[float]
    v_cmd: List[float]
    kp: List[float]
    kd: List[float]
    torque_limit: List[float]
    clamped_velocity: bool = False
    clamped_torque_window: bool = False
    clamped_joint_bounds: bool = False
    blocked_z_floor: bool = False
    clamped_singularity: bool = False


@dataclass
class SafeCartesianCommand:
    position: List[float]
    orientation: List[float]
    torque_limit: List[float]
    clamped_velocity: bool = False
    clamped_workspace: bool = False
    blocked_z_floor: bool = False
    clamped_singularity: bool = False


class SafetySupervisor:
    """Enforces 7-DOF velocity, acceleration, torque, workspace, and collision limits."""

    def __init__(self, limits: Optional[SafetyLimits] = None) -> None:
        self.limits = limits or SafetyLimits()
        self.estop_active: bool = False
        self.collision_tripped: bool = False
        self.trip_reason: Optional[str] = None
        self.trip_joint: Optional[int] = None
        self.watchdog_tripped: bool = False
        self._last_heartbeat: float = time.monotonic()
        self._prev_v_cmd: List[float] = [0.0] * NUM_JOINTS
        self._torque_baseline: Optional[List[float]] = None
        self._delta_exceed_streak: List[int] = [0] * NUM_JOINTS

    def sync_torque_baseline(self, measured_torque: List[float]) -> None:
        """Align the dynamic contact-detection baseline with the arm's current gravity/resting torque."""
        if len(measured_torque) >= NUM_JOINTS:
            self._torque_baseline = [float(measured_torque[i]) for i in range(NUM_JOINTS)]
        self._delta_exceed_streak = [0] * NUM_JOINTS

    def apply_profile(self, profile_id: str) -> SafetyProfile:
        if profile_id not in SAFETY_PROFILES:
            raise ValueError(f"Unknown profile: {profile_id}")
        p = SAFETY_PROFILES[profile_id]
        self.limits.profile_id = p.id
        self.limits.max_vel = list(p.max_vel)
        self.limits.max_acc = list(p.max_acc)
        self.limits.max_torque = list(p.max_torque)
        self.limits.mit_kp = list(p.mit_kp)
        self.limits.mit_kd = list(p.mit_kd)
        self.limits.z_min_m = p.z_min_m
        self.limits.collision_margin = p.collision_margin
        self.limits.contact_delta_torque = list(p.contact_delta_torque)
        self.limits.max_linear_vel_m_s = p.max_linear_vel_m_s
        self.limits.max_angular_vel_rad_s = p.max_angular_vel_rad_s
        self.limits.speed_scale = 1.0
        self.limits.torque_scale = 1.0
        self.limits.stiffness_scale = 1.0
        return p

    def heartbeat(self) -> None:
        self._last_heartbeat = time.monotonic()
        if self.watchdog_tripped:
            self.watchdog_tripped = False

    def trigger_estop(self, reason: str = "Emergency stop triggered by operator") -> None:
        self.estop_active = True
        self.trip_reason = reason
        self._prev_v_cmd = [0.0] * NUM_JOINTS

    def reset_faults(self) -> None:
        self.estop_active = False
        self.collision_tripped = False
        self.watchdog_tripped = False
        self.trip_reason = None
        self.trip_joint = None
        self._prev_v_cmd = [0.0] * NUM_JOINTS
        self._torque_baseline = None
        self._delta_exceed_streak = [0] * NUM_JOINTS
        self._last_heartbeat = time.monotonic()

    @property
    def is_safe_to_move(self) -> bool:
        return not (self.estop_active or self.collision_tripped)

    def check_torque_and_collision(
        self,
        measured_torque: List[float],
        external_torque: Optional[List[float]] = None,
        *,
        allow_trip: bool = True,
    ) -> Tuple[bool, Optional[str], List[float]]:
        """Check measured joint efforts and sudden contact deviations against configured ceilings."""
        eff_max_t = self.limits.effective_max_torque()
        eff_delta = self.limits.effective_contact_delta_torque()
        ratios = [
            round(abs(measured_torque[i]) / max(eff_max_t[i], 1e-6), 3)
            for i in range(NUM_JOINTS)
        ]

        if not allow_trip:
            # While disarmed (read-only), smoothly track resting/gravity torque so arming starts clean
            self.sync_torque_baseline(measured_torque)
            return False, None, ratios

        if (
            not self.limits.collision_stop_enabled
            or self.collision_tripped
            or self.estop_active
        ):
            self.sync_torque_baseline(measured_torque)
            return False, None, ratios

        if self._torque_baseline is None:
            self.sync_torque_baseline(measured_torque)

        assert self._torque_baseline is not None
        for i in range(NUM_JOINTS):
            limit_i = eff_max_t[i] * self.limits.collision_margin
            ext_i = abs(external_torque[i]) if external_torque else 0.0
            ext_limit_i = min(limit_i * 0.65, eff_delta[i])
            delta_i = abs(measured_torque[i] - self._torque_baseline[i])

            # 1) Absolute torque ceiling or direct external contact sensor
            if abs(measured_torque[i]) > limit_i or ext_i > ext_limit_i:
                self.collision_tripped = True
                self.trip_joint = i
                self.trip_reason = (
                    f"Over-torque / contact detected on J{i + 1} "
                    f"({abs(measured_torque[i]):.2f} N·m > limit {limit_i:.2f} N·m) "
                    "— safety stop"
                )
                self._prev_v_cmd = [0.0] * NUM_JOINTS
                self._delta_exceed_streak = [0] * NUM_JOINTS
                return True, self.trip_reason, ratios

            # 2) Sensitive dynamic contact detection: sudden deviation from gravity/smooth baseline
            if delta_i > eff_delta[i]:
                self._delta_exceed_streak[i] += 1
                if self._delta_exceed_streak[i] >= 2 or delta_i > eff_delta[i] * 1.35:
                    self.collision_tripped = True
                    self.trip_joint = i
                    self.trip_reason = (
                        f"Contact detected on J{i + 1} "
                        f"(Δ{delta_i:.2f} N·m > sensitivity threshold {eff_delta[i]:.2f} N·m) "
                        "— safety stop"
                    )
                    self._prev_v_cmd = [0.0] * NUM_JOINTS
                    self._delta_exceed_streak = [0] * NUM_JOINTS
                    return True, self.trip_reason, ratios
            else:
                self._delta_exceed_streak[i] = 0
                # Slow EMA tracks smooth gravity changes during motion without masking impacts
                self._torque_baseline[i] += 0.06 * (measured_torque[i] - self._torque_baseline[i])

        return False, None, ratios

    def compute_safe_position_command(
        self,
        q_curr: List[float],
        q_goal: List[float],
        dt: float,
        *,
        enforce_z_floor: bool = True,
    ) -> SafeCommand:
        """Compute velocity-, acceleration-, workspace-, and torque-window-clamped command."""
        eff_vel = self.limits.effective_max_vel()
        eff_torque = self.limits.effective_max_torque()
        eff_kp = self.limits.effective_kp()
        eff_kd = self.limits.effective_kd()
        lower = self.limits.soft_lower()
        upper = self.limits.soft_upper()

        clamped_bounds = False
        clamped_vel = False
        clamped_torque_win = False
        blocked_z = False
        clamped_sing = False

        if not self.is_safe_to_move or dt <= 0.0:
            self._prev_v_cmd = [0.0] * NUM_JOINTS
            return SafeCommand(
                q_cmd=list(q_curr),
                v_cmd=[0.0] * NUM_JOINTS,
                kp=[k * 0.25 for k in eff_kp],
                kd=eff_kd,
                torque_limit=eff_torque,
            )

        if self.limits.singularity_avoidance_enabled:
            sing = assess_singularity(q_curr)
            v_scale = float(sing["velocity_scale"])
            if v_scale < 0.999:
                eff_vel = [v * v_scale for v in eff_vel]
                clamped_sing = True

        q_bounded = []
        for i in range(NUM_JOINTS):
            g = q_goal[i]
            if g < lower[i]:
                g = lower[i]
                clamped_bounds = True
            elif g > upper[i]:
                g = upper[i]
                clamped_bounds = True
            if self.limits.singularity_avoidance_enabled and i in (3, 5):
                margin = ELBOW_SINGULARITY_CRIT_RAD if i == 3 else WRIST_SINGULARITY_CRIT_RAD
                g, hit = self._guard_singular_joint(q_curr[i], g, margin)
                if hit:
                    clamped_sing = True
            q_bounded.append(g)

        q_next = list(q_curr)
        v_next = [0.0] * NUM_JOINTS
        for i in range(NUM_JOINTS):
            err = q_bounded[i] - q_curr[i]
            a_max = self.limits.max_acc[i]
            v_des = err / max(dt, 1e-3)
            v_brake = math.sqrt(2.0 * a_max * abs(err))
            v_cap = min(eff_vel[i], v_brake) if abs(err) < 0.25 else eff_vel[i]

            if abs(v_des) > v_cap:
                v_des = math.copysign(v_cap, v_des)
                if abs(err / max(dt, 1e-3)) > eff_vel[i]:
                    clamped_vel = True

            dv = v_des - self._prev_v_cmd[i]
            max_dv = a_max * dt
            if abs(dv) > max_dv:
                v_des = self._prev_v_cmd[i] + math.copysign(max_dv, dv)

            if abs(v_des) > eff_vel[i]:
                v_des = math.copysign(eff_vel[i], v_des)
                clamped_vel = True

            v_next[i] = v_des
            q_step = q_curr[i] + v_des * dt

            # Torque-limiting error window: Kp * |q_cmd - q_curr| <= eff_torque[i]
            max_err_for_torque = eff_torque[i] / max(eff_kp[i], 1e-3)
            step_err = q_step - q_curr[i]
            if abs(step_err) > max_err_for_torque:
                q_step = q_curr[i] + math.copysign(max_err_for_torque, step_err)
                clamped_torque_win = True

            q_next[i] = min(max(q_step, lower[i]), upper[i])
            if self.limits.singularity_avoidance_enabled and i in (3, 5):
                margin = ELBOW_SINGULARITY_CRIT_RAD if i == 3 else WRIST_SINGULARITY_CRIT_RAD
                q_safe, hit = self._guard_singular_joint(q_curr[i], q_next[i], margin)
                if hit:
                    q_next[i] = q_safe
                    v_next[i] = (q_next[i] - q_curr[i]) / max(dt, 1e-3)
                    clamped_sing = True

        if enforce_z_floor:
            _, curr_tcp = forward_kinematics(q_curr)
            _, next_tcp = forward_kinematics(q_next)
            if next_tcp[2] < self.limits.z_min_m and next_tcp[2] < curr_tcp[2]:
                q_next = list(q_curr)
                v_next = [0.0] * NUM_JOINTS
                blocked_z = True

        self._prev_v_cmd = list(v_next)
        return SafeCommand(
            q_cmd=q_next,
            v_cmd=v_next,
            kp=eff_kp,
            kd=eff_kd,
            torque_limit=eff_torque,
            clamped_velocity=clamped_vel,
            clamped_torque_window=clamped_torque_win,
            clamped_joint_bounds=clamped_bounds,
            blocked_z_floor=blocked_z,
            clamped_singularity=clamped_sing,
        )

    @staticmethod
    def _guard_singular_joint(q_curr_i: float, q_goal_i: float, margin: float) -> Tuple[float, bool]:
        """Prevent moving deeper into or crossing a joint singularity (q=0) while always allowing escape."""
        if abs(q_curr_i) >= margin:
            # Outside keep-out band: do not enter (-margin, +margin) or cross 0
            if abs(q_goal_i) < margin or (q_goal_i * q_curr_i < 0.0):
                return math.copysign(margin, q_curr_i), True
            return q_goal_i, False
        # Already inside keep-out band: block moving closer to 0, allow moving away
        if abs(q_goal_i) < abs(q_curr_i) - 1e-6:
            return q_curr_i, True
        return q_goal_i, False

    def compute_safe_velocity_command(
        self,
        q_curr: List[float],
        v_target: List[float],
        dt: float,
        *,
        enforce_z_floor: bool = True,
    ) -> SafeCommand:
        """Velocity-controlled jog mode with strict velocity, accel, joint-limit, and Z-floor clamps."""
        eff_vel = self.limits.effective_max_vel()
        eff_torque = self.limits.effective_max_torque()
        eff_kp = self.limits.effective_kp()
        eff_kd = self.limits.effective_kd()
        lower = self.limits.soft_lower()
        upper = self.limits.soft_upper()

        clamped_vel = False
        clamped_bounds = False
        blocked_z = False
        clamped_sing = False

        if not self.is_safe_to_move or dt <= 0.0:
            self._prev_v_cmd = [0.0] * NUM_JOINTS
            return SafeCommand(
                q_cmd=list(q_curr),
                v_cmd=[0.0] * NUM_JOINTS,
                kp=[0.0] * NUM_JOINTS,
                kd=eff_kd,
                torque_limit=eff_torque,
            )

        if self.limits.singularity_avoidance_enabled:
            sing = assess_singularity(q_curr)
            v_scale = float(sing["velocity_scale"])
            if v_scale < 0.999:
                eff_vel = [v * v_scale for v in eff_vel]
                clamped_sing = True

        v_next = [0.0] * NUM_JOINTS
        q_next = list(q_curr)
        for i in range(NUM_JOINTS):
            v_des = v_target[i]
            if abs(v_des) > eff_vel[i]:
                v_des = math.copysign(eff_vel[i], v_des)
                clamped_vel = True

            max_dv = self.limits.max_acc[i] * dt
            dv = v_des - self._prev_v_cmd[i]
            if abs(dv) > max_dv:
                v_des = self._prev_v_cmd[i] + math.copysign(max_dv, dv)

            if (q_curr[i] <= lower[i] and v_des < 0) or (q_curr[i] >= upper[i] and v_des > 0):
                v_des = 0.0
                clamped_bounds = True

            q_cand = min(max(q_curr[i] + v_des * dt, lower[i]), upper[i])
            if self.limits.singularity_avoidance_enabled and i in (3, 5):
                margin = ELBOW_SINGULARITY_CRIT_RAD if i == 3 else WRIST_SINGULARITY_CRIT_RAD
                q_safe, hit = self._guard_singular_joint(q_curr[i], q_cand, margin)
                if hit:
                    q_cand = q_safe
                    v_des = (q_cand - q_curr[i]) / max(dt, 1e-3)
                    clamped_sing = True

            v_next[i] = v_des
            q_next[i] = q_cand

        if enforce_z_floor:
            _, curr_tcp = forward_kinematics(q_curr)
            _, next_tcp = forward_kinematics(q_next)
            if next_tcp[2] < self.limits.z_min_m and next_tcp[2] < curr_tcp[2]:
                q_next = list(q_curr)
                v_next = [0.0] * NUM_JOINTS
                blocked_z = True

        self._prev_v_cmd = list(v_next)
        return SafeCommand(
            q_cmd=q_next,
            v_cmd=v_next,
            kp=eff_kp,
            kd=eff_kd,
            torque_limit=eff_torque,
            clamped_velocity=clamped_vel,
            clamped_joint_bounds=clamped_bounds,
            blocked_z_floor=blocked_z,
            clamped_singularity=clamped_sing,
        )

    def compute_safe_cartesian_command(
        self,
        curr_pos: List[float],
        curr_quat: List[float],
        goal_pos: List[float],
        goal_quat: List[float],
        dt: float,
        *,
        enforce_z_floor: bool = True,
        q_curr: Optional[List[float]] = None,
    ) -> SafeCartesianCommand:
        """Rate-limited Cartesian pose step (XYZ + quaternion SLERP) with workspace, singularity & effort ceilings."""
        eff_torque = self.limits.effective_max_torque()
        c_pos = [float(curr_pos[i]) for i in range(3)]
        c_quat = quat_normalize(curr_quat)

        if not self.is_safe_to_move or dt <= 0.0:
            return SafeCartesianCommand(
                position=c_pos,
                orientation=c_quat,
                torque_limit=eff_torque,
            )

        # Workspace reach bounds (m)
        g_pos = [
            min(max(float(goal_pos[0]), -0.85), 0.85),
            min(max(float(goal_pos[1]), -0.85), 0.85),
            min(max(float(goal_pos[2]), -0.35), 1.05),
        ]
        clamped_ws = any(abs(g_pos[i] - float(goal_pos[i])) > 1e-6 for i in range(3))
        clamped_sing = False

        max_reach = 0.78 if self.limits.singularity_avoidance_enabled else 0.90
        curr_reach = math.sqrt(c_pos[0] ** 2 + c_pos[1] ** 2 + (c_pos[2] - 0.145) ** 2)
        goal_reach = math.sqrt(g_pos[0] ** 2 + g_pos[1] ** 2 + (g_pos[2] - 0.145) ** 2)
        # Prevent full-extension elbow singularity (never trap if already outside)
        if goal_reach > max_reach and goal_reach >= curr_reach - 1e-6:
            cap_reach = max(max_reach, curr_reach) if curr_reach > max_reach else max_reach
            scale = cap_reach / max(goal_reach, 1e-9)
            g_pos = [
                g_pos[0] * scale,
                g_pos[1] * scale,
                0.145 + (g_pos[2] - 0.145) * scale,
            ]
            clamped_ws = True
            if self.limits.singularity_avoidance_enabled:
                clamped_sing = True

        # Prevent overhead shoulder singularity (inner cylinder around J1 base axis)
        if self.limits.singularity_avoidance_enabled and g_pos[2] > 0.25:
            min_r = max(OVERHEAD_SINGULARITY_CRIT_M + 0.02, 0.12)
            curr_xy = math.hypot(c_pos[0], c_pos[1])
            goal_xy = math.hypot(g_pos[0], g_pos[1])
            if goal_xy < min_r and goal_xy < curr_xy - 1e-6:
                ref_x = g_pos[0] if goal_xy > 1e-6 else (c_pos[0] if curr_xy > 1e-6 else 1.0)
                ref_y = g_pos[1] if goal_xy > 1e-6 else (c_pos[1] if curr_xy > 1e-6 else 0.0)
                ref_n = max(math.hypot(ref_x, ref_y), 1e-9)
                target_r = min(min_r, curr_xy) if curr_xy < min_r else min_r
                g_pos[0] = (ref_x / ref_n) * target_r
                g_pos[1] = (ref_y / ref_n) * target_r
                clamped_sing = True
                clamped_ws = True

        sing_vel_scale = 1.0
        if self.limits.singularity_avoidance_enabled and q_curr is not None:
            sing = assess_singularity(q_curr)
            sing_vel_scale = float(sing["velocity_scale"])
            if sing_vel_scale < 0.999:
                clamped_sing = True

        # Linear velocity clamp
        dx = [g_pos[i] - c_pos[i] for i in range(3)]
        dist = math.sqrt(dx[0] ** 2 + dx[1] ** 2 + dx[2] ** 2)
        max_lin_step = self.limits.effective_max_linear_vel() * sing_vel_scale * dt
        clamped_vel = False
        if dist > max_lin_step and dist > 1e-9:
            s = max_lin_step / dist
            next_pos = [c_pos[i] + dx[i] * s for i in range(3)]
            clamped_vel = True
        else:
            next_pos = list(g_pos)

        # Angular velocity clamp via shortest-arc quaternion SLERP
        max_ang_step = self.limits.effective_max_angular_vel() * sing_vel_scale * dt
        next_quat, ang_clamped = quat_slerp_step(c_quat, goal_quat, max_ang_step)
        clamped_vel = clamped_vel or ang_clamped

        blocked_z = False
        if enforce_z_floor and next_pos[2] < self.limits.z_min_m and next_pos[2] < c_pos[2]:
            next_pos[2] = max(c_pos[2], self.limits.z_min_m)
            blocked_z = True

        return SafeCartesianCommand(
            position=next_pos,
            orientation=next_quat,
            torque_limit=eff_torque,
            clamped_velocity=clamped_vel,
            clamped_workspace=clamped_ws,
            blocked_z_floor=blocked_z,
            clamped_singularity=clamped_sing,
        )
