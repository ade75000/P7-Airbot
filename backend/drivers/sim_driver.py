"""Realistic 7-DOF physics simulator for AIRBOT P7 + G2P gripper safe control testing."""

from __future__ import annotations

import time
from typing import List, Optional

from ..kinematics import (
    JOINT_HARD_LOWER,
    JOINT_HARD_UPPER,
    NUM_JOINTS,
    gravity_torque_estimate,
)
from .base import RobotDriver, RobotState


class SimDriver(RobotDriver):
    """Simulates a 7-DOF AIRBOT P7 collaborative arm + effort/speed-limited gripper."""

    driver_type = "simulation"

    INERTIA = [0.24, 0.28, 0.16, 0.20, 0.06, 0.05, 0.03]
    VISCOUS = [0.45, 0.55, 0.35, 0.42, 0.14, 0.12, 0.08]
    GRIPPER_MAX_MM = 70.0

    def __init__(self) -> None:
        self._q = [0.0, -0.45, 0.0, -0.95, 0.0, 0.35, 0.0]
        self._v = [0.0] * NUM_JOINTS
        self._tau = gravity_torque_estimate(self._q)
        self._ext_tau = [0.0] * NUM_JOINTS
        self._temp = [31.5, 33.0, 31.8, 32.2, 29.8, 29.5, 28.9]
        self._err = [0] * NUM_JOINTS

        # Gripper simulation state
        self._gripper_mm = 0.0
        self._gripper_target_mm = 0.0
        self._gripper_vel_mms = 0.0
        self._gripper_effort = 0.0
        self._gripper_effort_limit = 3.0
        self._gripper_speed_mms = 50.0
        self._gripper_temp = 29.2
        self._gripper_error = 0
        self._eef_mode = "idle"

        self._control_acquired = False
        self._gravity_comp = False
        self._estop = False
        self._fsm_state = "IDLE"
        self._controller_state = "idle"
        self._obstacle_joint: Optional[int] = None
        self._obstacle_torque: float = 0.0
        self._obstacle_until: float = 0.0
        self._last_t = time.monotonic()

    def connect(self) -> None:
        self._last_t = time.monotonic()

    def disconnect(self) -> None:
        self._control_acquired = False
        self._eef_mode = "idle"
        self._fsm_state = "IDLE"
        self._controller_state = "idle"

    def acquire_control(self) -> bool:
        self._control_acquired = True
        self._fsm_state = "RUNNING"
        self._controller_state = "servo_control"
        return True

    def release_control(self) -> None:
        self._control_acquired = False
        self._gravity_comp = False
        self._eef_mode = "idle"
        self._gripper_vel_mms = 0.0
        self._gripper_effort = 0.0
        self._fsm_state = "IDLE"
        self._controller_state = "idle"

    def apply_speed_limits(self, max_vel: List[float]) -> None:
        return None

    def _step_physics(self, motor_torques: List[float], dt: float) -> None:
        dt = min(max(dt, 0.001), 0.05)
        now = time.monotonic()

        if self._obstacle_joint is not None and now > self._obstacle_until:
            self._obstacle_joint = None
            self._obstacle_torque = 0.0

        grav = gravity_torque_estimate(self._q)
        self._ext_tau = [0.0] * NUM_JOINTS
        if self._obstacle_joint is not None and 0 <= self._obstacle_joint < NUM_JOINTS:
            self._ext_tau[self._obstacle_joint] = self._obstacle_torque

        for i in range(NUM_JOINTS):
            if self._estop or not self._control_acquired:
                self._v[i] *= max(0.0, 1.0 - 25.0 * dt)
                self._tau[i] = grav[i] * 0.25 + self._ext_tau[i]
            elif self._gravity_comp:
                acc = (-self.VISCOUS[i] * 2.0 * self._v[i] + self._ext_tau[i]) / self.INERTIA[i]
                self._v[i] += acc * dt
                self._q[i] += self._v[i] * dt
                self._tau[i] = grav[i] + self._ext_tau[i]
            else:
                tau_applied = motor_torques[i]
                acc = (tau_applied - self.VISCOUS[i] * self._v[i] - self._ext_tau[i]) / self.INERTIA[i]
                self._v[i] += acc * dt
                self._q[i] += self._v[i] * dt
                self._tau[i] = grav[i] * 0.45 + tau_applied + self._ext_tau[i]

            if self._q[i] < JOINT_HARD_LOWER[i]:
                self._q[i] = JOINT_HARD_LOWER[i]
                self._v[i] = max(0.0, self._v[i])
            elif self._q[i] > JOINT_HARD_UPPER[i]:
                self._q[i] = JOINT_HARD_UPPER[i]
                self._v[i] = min(0.0, self._v[i])

            ambient = 28.0
            heat = 0.03 * (self._tau[i] ** 2)
            self._temp[i] += (heat - 0.08 * (self._temp[i] - ambient)) * dt
            self._temp[i] = min(max(self._temp[i], 25.0), 75.0)

        # Gripper physics (respects speed_mms and effort_limit)
        if self._estop or not self._control_acquired or self._eef_mode == "idle":
            self._gripper_vel_mms = 0.0
            self._gripper_effort *= max(0.0, 1.0 - 15.0 * dt)
        else:
            err_mm = self._gripper_target_mm - self._gripper_mm
            max_step = self._gripper_speed_mms * dt
            step = max(-max_step, min(max_step, err_mm))
            self._gripper_mm = max(0.0, min(self.GRIPPER_MAX_MM, self._gripper_mm + step))
            self._gripper_vel_mms = step / dt if abs(err_mm) > 0.05 else 0.0
            # Simulated holding/closing effort bounded by effort_limit
            motion_eff = min(self._gripper_effort_limit, abs(err_mm) * 0.15 + 0.35)
            self._gripper_effort = motion_eff if abs(err_mm) > 0.1 or self._gripper_target_mm < 2.0 else 0.15
            self._gripper_temp += (0.015 * (self._gripper_effort ** 2) - 0.08 * (self._gripper_temp - 28.5)) * dt

    def read_state(self) -> RobotState:
        return RobotState(
            q=[round(x, 5) for x in self._q],
            v=[round(x, 5) for x in self._v],
            torque=[round(x, 4) for x in self._tau],
            external_torque=[round(x, 4) for x in self._ext_tau],
            temperature=[round(x, 2) for x in self._temp],
            error_codes=list(self._err),
            eef_detected=True,
            eef_dof=1,
            eef_mode=self._eef_mode,
            gripper_mm=round(self._gripper_mm, 1),
            gripper_ratio=round(self._gripper_mm / self.GRIPPER_MAX_MM, 3),
            gripper_vel_mms=round(self._gripper_vel_mms, 1),
            gripper_effort=round(self._gripper_effort, 2),
            gripper_temp=round(self._gripper_temp, 1),
            gripper_error=self._gripper_error,
            fsm_state="ESTOP" if self._estop else self._fsm_state,
            controller_state="idle" if self._estop else self._controller_state,
            service_valid=True,
            arm_sn="SIM-P7-0001",
            eef_type="G2P-SIM",
        )

    def send_servo_joint(
        self,
        q_target: List[float],
        v_target: List[float],
        kp: List[float],
        kd: List[float],
        torque_limit: List[float],
    ) -> None:
        now = time.monotonic()
        dt = now - self._last_t
        self._last_t = now

        torques = []
        for i in range(NUM_JOINTS):
            raw_tau = kp[i] * (q_target[i] - self._q[i]) + kd[i] * (v_target[i] - self._v[i])
            cap = torque_limit[i]
            torques.append(max(-cap, min(cap, raw_tau)))

        self._step_physics(torques, dt)

    def enter_gravity_compensation(self) -> None:
        if not self._control_acquired:
            return
        self._gravity_comp = True
        self._estop = False
        self._controller_state = "gravity_compensation"

    def exit_gravity_compensation(self) -> None:
        self._gravity_comp = False
        if self._control_acquired:
            self._controller_state = "servo_control"

    def enter_ptp_mode(self) -> None:
        if not self._control_acquired:
            return
        self._gravity_comp = False
        self._controller_state = "planning_control"

    def exit_ptp_mode(self) -> None:
        if self._control_acquired:
            self._controller_state = "servo_control"

    def send_ptp_joint(
        self,
        q_target: List[float],
        torque_limit: List[float],
        velocity_scaling: float = 0.1,
        acceleration_scaling: float = 0.15,
    ) -> None:
        # Simulation executes the smooth PTP trajectory via the 50 Hz supervisor loop
        if not self._control_acquired:
            return
        self._controller_state = "planning_control"

    def set_gripper(
        self,
        ratio: float,
        effort_limit: float = 3.0,
        speed_mms: float = 50.0,
    ) -> None:
        if not self._control_acquired:
            return
        self._eef_mode = "csp"
        self._gripper_effort_limit = max(0.5, min(15.0, float(effort_limit)))
        self._gripper_speed_mms = max(10.0, min(200.0, float(speed_mms)))
        self._gripper_target_mm = round(max(0.0, min(1.0, float(ratio))) * self.GRIPPER_MAX_MM, 1)

    def set_gripper_idle(self) -> None:
        self._eef_mode = "idle"
        self._gripper_vel_mms = 0.0
        self._gripper_effort = 0.0

    def clear_gripper_error(self) -> None:
        self._gripper_error = 0

    def emergency_stop(self) -> None:
        self._estop = True
        self._v = [0.0] * NUM_JOINTS
        self._eef_mode = "idle"
        self._gripper_vel_mms = 0.0
        self._fsm_state = "ESTOP"
        self._controller_state = "idle"

    def reset_error(self) -> None:
        self._estop = False
        self._err = [0] * NUM_JOINTS
        self._gripper_error = 0
        self._obstacle_joint = None
        self._obstacle_torque = 0.0
        self._v = [0.0] * NUM_JOINTS
        self._eef_mode = "idle"
        self._fsm_state = "IDLE"
        self._controller_state = "idle"

    def reset_to_idle(self, preempt_source: str = "teleoperation") -> dict:
        self._control_acquired = False
        self._gravity_comp = False
        self.reset_error()
        return {
            "ok": True,
            "switched_to_idle": True,
            "preempted": False,
            "needs_physical_reboot": False,
            "fsm_state": self._fsm_state,
            "controller_state": self._controller_state,
            "message": "Simulateur remis en IDLE (verrouillé, aucun mouvement).",
        }

    def inject_obstacle(self, joint_index: Optional[int], torque_nm: float) -> None:
        self._obstacle_joint = joint_index if joint_index is not None else 1
        self._obstacle_torque = float(torque_nm)
        self._obstacle_until = time.monotonic() + 2.5
