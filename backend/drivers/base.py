"""Abstract base class for 7-DOF AIRBOT P7 robot drivers (Simulation & arm-p7-sdk 1.2.8)."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import List, Optional

from ..kinematics import NUM_JOINTS


@dataclass
class RobotState:
    q: List[float] = field(default_factory=lambda: [0.0] * NUM_JOINTS)
    v: List[float] = field(default_factory=lambda: [0.0] * NUM_JOINTS)
    torque: List[float] = field(default_factory=lambda: [0.0] * NUM_JOINTS)
    external_torque: List[float] = field(default_factory=lambda: [0.0] * NUM_JOINTS)
    temperature: List[float] = field(default_factory=lambda: [30.0] * NUM_JOINTS)
    error_codes: List[int] = field(default_factory=lambda: [0] * NUM_JOINTS)
    # End-effector (gripper) telemetry
    eef_detected: bool = True
    eef_dof: int = 1
    eef_mode: str = "idle"
    gripper_mm: float = 0.0
    gripper_ratio: float = 0.0
    gripper_vel_mms: float = 0.0
    gripper_effort: float = 0.0
    gripper_temp: float = 29.0
    gripper_error: int = 0
    # Service & metadata
    fsm_state: str = "IDLE"
    controller_state: str = "idle"
    service_valid: bool = True
    arm_sn: str = ""
    eef_type: str = ""
    tcp_measured: Optional[List[float]] = None
    tcp_orientation_measured: Optional[List[float]] = None


class RobotDriver(ABC):
    """Common interface implemented by SimDriver and AirbotP7Driver."""

    driver_type: str = "base"

    @abstractmethod
    def connect(self) -> None:
        """Connect in READ-ONLY / IDLE mode. Must NEVER move the arm or acquire control."""

    @abstractmethod
    def disconnect(self) -> None:
        """Release control (if held) and cleanly disconnect."""

    @abstractmethod
    def acquire_control(self) -> bool:
        """Explicitly acquire control lease & enable safe servo mode."""

    @abstractmethod
    def release_control(self) -> None:
        """Switch arm and EEF back to IDLE and release control lease."""

    @abstractmethod
    def read_state(self) -> RobotState:
        """Read current 7-DOF joint + EEF state (safe in read-only mode)."""

    @abstractmethod
    def apply_speed_limits(self, max_vel: List[float]) -> None:
        """Push per-joint speed limits to the robot SDK (if armed)."""

    @abstractmethod
    def send_servo_joint(
        self,
        q_target: List[float],
        v_target: List[float],
        kp: List[float],
        kd: List[float],
        torque_limit: List[float],
    ) -> None:
        """Send a single safety-clamped 7-DOF servo/effort-limited joint command."""

    def send_servo_cartesian(
        self,
        position: List[float],
        orientation: List[float],
        torque_limit: List[float],
    ) -> None:
        """Send a single safety-clamped Cartesian end-effector pose command (XYZ + quaternion XYZW)."""
        raise NotImplementedError("Cartesian servo mode not implemented by this driver.")

    @abstractmethod
    def enter_gravity_compensation(self) -> None:
        """Enable gravity compensation (hand-guiding) mode."""

    @abstractmethod
    def exit_gravity_compensation(self) -> None:
        """Return from gravity compensation to safe servo control."""

    def enter_ptp_mode(self) -> None:
        """Switch controller to planned point-to-point (planning_control) mode."""
        return None

    def exit_ptp_mode(self) -> None:
        """Return from planning_control to safe servo_control mode."""
        return None

    def send_ptp_joint(
        self,
        q_target: List[float],
        torque_limit: List[float],
        velocity_scaling: float = 0.1,
        acceleration_scaling: float = 0.15,
    ) -> None:
        """Dispatch a single planned PTP joint trajectory with effort & speed scaling limits."""
        raise NotImplementedError("PTP mode not implemented by this driver.")

    @abstractmethod
    def set_gripper(
        self,
        ratio: float,
        effort_limit: float = 3.0,
        speed_mms: float = 50.0,
    ) -> None:
        """Set end-effector opening [0.0=closed .. 1.0=open] with effort & speed limits."""

    def set_gripper_idle(self) -> None:
        """Switch EEF back to idle (no active gripping force)."""
        return None

    def clear_gripper_error(self) -> None:
        """Clear EEF motor error if supported."""
        return None

    @abstractmethod
    def emergency_stop(self) -> None:
        """Immediately halt arm and EEF motion."""

    @abstractmethod
    def reset_error(self) -> None:
        """Clear E-Stop / motor error state without automatically moving."""

    def reset_to_idle(self, preempt_source: str = "teleoperation") -> dict:
        """Safe zero-motion recovery: clear faults and switch controller back to IDLE."""
        self.reset_error()
        self.release_control()
        st = self.read_state()
        is_idle = st.fsm_state.upper() == "IDLE"
        return {
            "ok": is_idle,
            "switched_to_idle": is_idle,
            "preempted": False,
            "needs_physical_reboot": not is_idle,
            "fsm_state": st.fsm_state,
            "controller_state": st.controller_state,
            "message": f"État après reset : FSM={st.fsm_state}, contrôleur={st.controller_state}.",
        }

    def inject_obstacle(self, joint_index: Optional[int], torque_nm: float) -> None:
        """Simulation-only helper to test collision / over-torque detection."""
        raise NotImplementedError("Obstacle injection is only available in Simulation mode.")
