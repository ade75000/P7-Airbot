"""50 Hz safety-supervised 7-DOF control loop for AIRBOT P7 (`arm-p7-sdk` 1.2.8 & Simulation)."""

from __future__ import annotations

import asyncio
from collections import deque
from dataclasses import dataclass
from datetime import datetime
import logging
import math
import os
from pathlib import Path
import secrets
import traceback
from typing import Any, Deque, Dict, List, Optional, Tuple

LOGGER = logging.getLogger("airbot_p7_ui")

from .drivers import (
    AirbotP7Driver,
    RobotDriver,
    RobotState,
    SimDriver,
)
from .kinematics import (
    ELBOW_SINGULARITY_CRIT_RAD,
    JOINT_NAMES_FR,
    NUM_JOINTS,
    WRIST_SINGULARITY_CRIT_RAD,
    assess_singularity,
    forward_kinematics,
    forward_kinematics_pose,
    quat_normalize,
    quat_to_rpy,
    rpy_to_quat,
    solve_cartesian_ik_step,
)
from .safety import SAFETY_PROFILES, SafetyLimits, SafetySupervisor


SAFE_POSES: Dict[str, Dict[str, Any]] = {
    "accueil": {
        "name": "Home (Ready)",
        "description": "High, clear position above the table",
        "q": [0.0, -0.45, 0.0, -0.95, 0.0, 0.35, 0.0],
    },
    "repos": {
        "name": "Soft Zero",
        "description": "Neutral joint posture near zero",
        "q": [0.0, -0.15, 0.0, -0.35, 0.0, 0.10, 0.0],
    },
    "observation": {
        "name": "Observation",
        "description": "Arm slightly extended toward the workspace",
        "q": [0.0, -0.75, 0.0, -1.35, 0.0, 0.45, 0.0],
    },
    "gauche": {
        "name": "Left Zone",
        "description": "Gentle rotation to the left (+30°)",
        "q": [0.52, -0.45, 0.0, -0.95, 0.0, 0.35, 0.0],
    },
    "droite": {
        "name": "Right Zone",
        "description": "Gentle rotation to the right (-30°)",
        "q": [-0.52, -0.45, 0.0, -0.95, 0.0, 0.35, 0.0],
    },
    "replie": {
        "name": "Folded (Stowed)",
        "description": "Compact posture to keep the area clear",
        "q": [0.0, -1.25, 0.0, -1.95, 0.0, -0.35, 0.0],
    },
}


@dataclass
class SafetyEvent:
    timestamp: str
    level: str  # info | warn | danger
    message: str

    def to_dict(self) -> Dict[str, str]:
        return {
            "timestamp": self.timestamp,
            "level": self.level,
            "message": self.message,
        }


class RobotController:
    """Owns the active 7-DOF RobotDriver, SafetySupervisor, arming gate, and 50 Hz loop."""

    LOOP_HZ = 50.0

    def __init__(
        self,
        driver: Optional[RobotDriver] = None,
        *,
        endpoint_label: Optional[str] = None,
    ) -> None:
        self.driver: RobotDriver = driver or SimDriver()
        self.driver.connect()
        self.supervisor = SafetySupervisor(SafetyLimits())

        # CRITICAL SAFETY RULE: ALL backends (including Simulation) ALWAYS start locked (control_armed=False)
        self.control_armed: bool = False
        self.arm_token: str = secrets.token_hex(16)

        self.control_mode: str = "position_mit"  # position_mit | velocity | gravity_comp
        default_ep = (
            "Local 7-DOF Physics Simulator (P7)"
            if self.driver.driver_type == "simulation"
            else f"AIRBOT P7 ({self.driver.driver_type})"
        )
        self.connection_info: Dict[str, Any] = {
            "driver": self.driver.driver_type,
            "endpoint": endpoint_label or default_ep,
            "connected": True,
        }

        state = self.driver.read_state()
        self.state: RobotState = state
        self.target_q: List[float] = list(state.q)
        self.target_v: List[float] = [0.0] * NUM_JOINTS
        self.target_gripper: float = state.gripper_ratio
        self.gripper_max_speed_mms: float = 50.0
        self.gripper_max_effort: float = 3.0
        self.ptp_target_q: List[float] = list(state.q)
        self.ptp_vel_scale: float = 0.10
        self.ptp_acc_scale: float = 0.15
        self.ptp_active: bool = False
        cur_pos, cur_quat = self._current_tcp_pose()
        self.target_tcp_pos: List[float] = list(cur_pos)
        self.target_tcp_quat: List[float] = list(cur_quat)
        self._cart_cmd_pos: List[float] = list(cur_pos)
        self._cart_cmd_quat: List[float] = list(cur_quat)
        self._sim_ik_q: List[float] = list(state.q)

        self.torque_ratios: List[float] = [0.0] * NUM_JOINTS
        self.velocity_ratios: List[float] = [0.0] * NUM_JOINTS
        self.active_clamps: Dict[str, bool] = {
            "velocity": False,
            "torque_window": False,
            "joint_bounds": False,
            "z_floor": False,
            "singularity": False,
        }
        self.singularity: Dict[str, Any] = assess_singularity(state.q)

        self.events: Deque[SafetyEvent] = deque(maxlen=60)
        self._last_z_warn_tick = -999
        self._last_sing_warn_tick = -999
        self._tick_count = 0
        self._running = False
        self._task: Optional[asyncio.Task] = None
        self._listeners: set = set()

        if self.driver.driver_type == "simulation":
            self.log_event(
                "info",
                "AIRBOT P7 interface ready in 7-DOF Simulation mode (profile \"Beginner · Ultra-Soft\").",
            )
        else:
            self.log_event(
                "info",
                f"Connected READ-ONLY to {self.connection_info['endpoint']} "
                f"(FSM={state.fsm_state}, controller={state.controller_state}). No active motion.",
            )

    def log_event(self, level: str, message: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        self.events.appendleft(SafetyEvent(timestamp=ts, level=level, message=message))

    async def start(self) -> None:
        if self._running:
            return
        self._running = True
        self._task = asyncio.create_task(self._loop())

    async def stop(self) -> None:
        self._running = False
        if self._task is not None:
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass
            self._task = None
        self.driver.disconnect()

    def arm_control(self, *, source: str = "direct") -> None:
        """Explicitly acquire P7 control lease and enable torque/velocity-limited motion."""
        stack = "".join(traceback.format_stack(limit=10))
        msg = (
            f"[P7-UI] arm_control() appelé | source={source} | "
            f"driver={self.driver.driver_type} | already_armed={self.control_armed}\n{stack}"
        )
        LOGGER.warning(msg)
        print(msg, flush=True)
        if not self.supervisor.is_safe_to_move:
            raise RuntimeError("Rearm safety first before enabling control.")
        if self.control_armed:
            return
        # Sync target to current position BEFORE acquiring control so there is zero jump
        self.state = self.driver.read_state()
        self.target_q = list(self.state.q)
        self.target_v = [0.0] * NUM_JOINTS
        self._sync_cartesian_target()
        self.supervisor.sync_torque_baseline(self.state.torque)

        self.driver.acquire_control()
        self.driver.apply_speed_limits(self.supervisor.limits.effective_max_vel())
        self.control_armed = True
        self.control_mode = "position_mit"
        self.log_event(
            "warn",
            "Control ENABLED (control lease acquired, velocity and torque capped). Keep the physical emergency stop within reach.",
        )

    def disarm_control(self) -> None:
        """Switch P7 back to IDLE and release control lease (read-only observation mode)."""
        self.target_v = [0.0] * NUM_JOINTS
        self.driver.release_control()
        self.control_armed = False
        self.arm_token = secrets.token_hex(16)
        self.control_mode = "position_mit"
        self.state = self.driver.read_state()
        self.target_q = list(self.state.q)
        self._sync_cartesian_target()
        self.log_event(
            "info",
            "Control released: returned to Read-Only mode (IDLE · no motion).",
        )

    def _current_tcp_pose(self) -> Tuple[List[float], List[float]]:
        """Return current TCP (position [x,y,z] m, orientation [qx,qy,qz,qw])."""
        _, fk_pos, fk_quat = forward_kinematics_pose(self.state.q)
        pos = (
            [float(x) for x in self.state.tcp_measured[:3]]
            if self.state.tcp_measured is not None and len(self.state.tcp_measured) >= 3
            else list(fk_pos)
        )
        quat = (
            quat_normalize(self.state.tcp_orientation_measured[:4])
            if self.state.tcp_orientation_measured is not None
            and len(self.state.tcp_orientation_measured) >= 4
            else list(fk_quat)
        )
        return pos, quat

    def _sync_cartesian_target(self) -> None:
        pos, quat = self._current_tcp_pose()
        self.target_tcp_pos = list(pos)
        self.target_tcp_quat = list(quat)
        self._cart_cmd_pos = list(pos)
        self._cart_cmd_quat = list(quat)
        self._sim_ik_q = list(self.state.q)

    def step_once(self, dt: float = 0.02) -> Dict[str, Any]:
        """Execute a single safety-supervised control tick."""
        self._tick_count += 1
        self.state = self.driver.read_state()
        self.singularity = assess_singularity(self.state.q)

        # STRICT READ-ONLY GATE: while disarmed (control_armed=False), only monitor
        # torque ratios for display — NEVER trip collision stop or send set_arm_emergency_stop(True)!
        tripped, reason, torque_ratios = self.supervisor.check_torque_and_collision(
            self.state.torque,
            self.state.external_torque,
            allow_trip=self.control_armed,
        )
        self.torque_ratios = torque_ratios

        eff_vel = self.supervisor.limits.effective_max_vel()
        self.velocity_ratios = [
            round(abs(self.state.v[i]) / max(eff_vel[i], 1e-6), 3) for i in range(NUM_JOINTS)
        ]

        if tripped and reason:
            self.driver.emergency_stop()
            self.control_armed = False
            self.target_q = list(self.state.q)
            self.target_v = [0.0] * NUM_JOINTS
            self.log_event("danger", reason)

        # HARD READ-ONLY GATE: if disarmed, NEVER send any motion command to the driver!
        if not self.control_armed or self.supervisor.estop_active or self.supervisor.collision_tripped:
            self.target_q = list(self.state.q)
            self.target_v = [0.0] * NUM_JOINTS
            self._sync_cartesian_target()
            if self.driver.driver_type == "simulation":
                # Keep simulator physics ticking passively for visual damping/cooling
                self.driver.send_servo_joint(
                    self.state.q,
                    [0.0] * NUM_JOINTS,
                    [0.0] * NUM_JOINTS,
                    self.supervisor.limits.effective_kd(),
                    self.supervisor.limits.effective_max_torque(),
                )
            self.active_clamps = {
                "velocity": False,
                "torque_window": False,
                "joint_bounds": False,
                "z_floor": False,
                "singularity": False,
            }
        elif self.control_mode == "gravity_comp":
            self.target_q = list(self.state.q)
            self.target_v = [0.0] * NUM_JOINTS
            if self.driver.driver_type == "simulation":
                self.driver.send_servo_joint(
                    self.state.q,
                    [0.0] * NUM_JOINTS,
                    [0.0] * NUM_JOINTS,
                    self.supervisor.limits.effective_kd(),
                    self.supervisor.limits.effective_max_torque(),
                )
            self.active_clamps = {
                "velocity": False,
                "torque_window": False,
                "joint_bounds": False,
                "z_floor": False,
                "singularity": False,
            }
        elif self.control_mode == "ptp":
            if self.driver.driver_type == "simulation":
                cmd = self.supervisor.compute_safe_position_command(
                    self.state.q, self.target_q, dt
                )
                self.driver.send_servo_joint(
                    cmd.q_cmd, cmd.v_cmd, cmd.kp, cmd.kd, cmd.torque_limit
                )
                self.active_clamps = {
                    "velocity": cmd.clamped_velocity,
                    "torque_window": cmd.clamped_torque_window,
                    "joint_bounds": cmd.clamped_joint_bounds,
                    "z_floor": cmd.blocked_z_floor,
                    "singularity": cmd.clamped_singularity,
                }
                if all(abs(self.state.q[i] - self.target_q[i]) < 0.01 for i in range(NUM_JOINTS)):
                    self.ptp_active = False
            else:
                # Real P7 executes the planned PTP trajectory onboard; we only monitor safety/telemetry
                self.active_clamps = {
                    "velocity": False,
                    "torque_window": False,
                    "joint_bounds": False,
                    "z_floor": False,
                    "singularity": self.singularity["risk"] != "ok",
                }
        elif self.control_mode == "cartesian":
            curr_pos, curr_quat = self._current_tcp_pose()
            use_z_floor = self.driver.driver_type == "simulation"
            # Bound internal Cartesian ramp setpoint near measured TCP to avoid wind-up on contact
            lag = [self._cart_cmd_pos[i] - curr_pos[i] for i in range(3)]
            lag_norm = math.sqrt(lag[0] * lag[0] + lag[1] * lag[1] + lag[2] * lag[2])
            if lag_norm > 0.04:
                s = 0.04 / lag_norm
                self._cart_cmd_pos = [curr_pos[i] + lag[i] * s for i in range(3)]

            cart_cmd = self.supervisor.compute_safe_cartesian_command(
                self._cart_cmd_pos,
                self._cart_cmd_quat,
                self.target_tcp_pos,
                self.target_tcp_quat,
                dt,
                enforce_z_floor=use_z_floor,
                q_curr=self.state.q,
            )
            self._cart_cmd_pos = list(cart_cmd.position)
            self._cart_cmd_quat = list(cart_cmd.orientation)

            if self.driver.driver_type == "simulation":
                self._sim_ik_q = solve_cartesian_ik_step(
                    self._sim_ik_q,
                    cart_cmd.position,
                    cart_cmd.orientation,
                    self.supervisor.limits.soft_lower(),
                    self.supervisor.limits.soft_upper(),
                    damping=0.04,
                    max_dq=0.20,
                    iterations=8,
                    avoid_singularities=self.supervisor.limits.singularity_avoidance_enabled,
                )
                jcmd = self.supervisor.compute_safe_position_command(
                    self.state.q, self._sim_ik_q, dt, enforce_z_floor=True
                )
                self.driver.send_servo_joint(
                    jcmd.q_cmd, jcmd.v_cmd, jcmd.kp, jcmd.kd, jcmd.torque_limit
                )
                self.target_q = list(jcmd.q_cmd)
                self.active_clamps = {
                    "velocity": cart_cmd.clamped_velocity or jcmd.clamped_velocity,
                    "torque_window": jcmd.clamped_torque_window,
                    "joint_bounds": cart_cmd.clamped_workspace or jcmd.clamped_joint_bounds,
                    "z_floor": cart_cmd.blocked_z_floor or jcmd.blocked_z_floor,
                    "singularity": cart_cmd.clamped_singularity or jcmd.clamped_singularity,
                }
            else:
                self.driver.send_servo_cartesian(
                    cart_cmd.position,
                    cart_cmd.orientation,
                    cart_cmd.torque_limit,
                )
                self.target_q = list(self.state.q)
                self.active_clamps = {
                    "velocity": cart_cmd.clamped_velocity,
                    "torque_window": False,
                    "joint_bounds": cart_cmd.clamped_workspace,
                    "z_floor": cart_cmd.blocked_z_floor,
                    "singularity": cart_cmd.clamped_singularity,
                }
            if self.active_clamps["z_floor"] and (self._tick_count - self._last_z_warn_tick) > 40:
                self._last_z_warn_tick = self._tick_count
                self.log_event(
                    "warn",
                    f"Virtual floor reached (Z ≥ {self.supervisor.limits.z_min_m * 100:.0f} cm) — downward motion blocked.",
                )
        elif self.control_mode == "velocity":
            use_fk_z_floor = self.driver.driver_type == "simulation"
            cmd = self.supervisor.compute_safe_velocity_command(
                self.state.q, self.target_v, dt, enforce_z_floor=use_fk_z_floor
            )
            self.driver.send_servo_joint(
                cmd.q_cmd, cmd.v_cmd, cmd.kp, cmd.kd, cmd.torque_limit
            )
            self.target_q = list(self.state.q)
            self.active_clamps = {
                "velocity": cmd.clamped_velocity,
                "torque_window": cmd.clamped_torque_window,
                "joint_bounds": cmd.clamped_joint_bounds,
                "z_floor": cmd.blocked_z_floor,
                "singularity": cmd.clamped_singularity,
            }
            if cmd.blocked_z_floor and (self._tick_count - self._last_z_warn_tick) > 40:
                self._last_z_warn_tick = self._tick_count
                self.log_event(
                    "warn",
                    f"Virtual floor reached (Z ≥ {self.supervisor.limits.z_min_m * 100:.0f} cm) — downward motion blocked.",
                )
        else:
            use_fk_z_floor = self.driver.driver_type == "simulation"
            cmd = self.supervisor.compute_safe_position_command(
                self.state.q, self.target_q, dt, enforce_z_floor=use_fk_z_floor
            )
            self.driver.send_servo_joint(
                cmd.q_cmd, cmd.v_cmd, cmd.kp, cmd.kd, cmd.torque_limit
            )
            self.active_clamps = {
                "velocity": cmd.clamped_velocity,
                "torque_window": cmd.clamped_torque_window,
                "joint_bounds": cmd.clamped_joint_bounds,
                "z_floor": cmd.blocked_z_floor,
                "singularity": cmd.clamped_singularity,
            }
            if cmd.blocked_z_floor and (self._tick_count - self._last_z_warn_tick) > 40:
                self._last_z_warn_tick = self._tick_count
                self.log_event(
                    "warn",
                    f"Virtual floor reached (Z ≥ {self.supervisor.limits.z_min_m * 100:.0f} cm) — target blocked to protect table.",
                )

        if (
            self.control_armed
            and self.active_clamps.get("singularity")
            and self.singularity["risk"] == "critical"
            and (self._tick_count - self._last_sing_warn_tick) > 80
        ):
            self._last_sing_warn_tick = self._tick_count
            detail = "; ".join(self.singularity["reasons"]) or "singular posture"
            self.log_event("warn", f"Singularity avoidance active: {detail} — speed reduced / motion guarded.")

        return self.get_snapshot()

    async def _loop(self) -> None:
        dt = 1.0 / self.LOOP_HZ
        while self._running:
            t0 = asyncio.get_running_loop().time()
            try:
                snapshot = self.step_once(dt)
            except Exception as exc:
                self.log_event("danger", f"Erreur boucle de contrôle : {exc}")
                snapshot = self.get_snapshot()

            if self._tick_count % 2 == 0 and self._listeners:
                dead = []
                for ws in list(self._listeners):
                    try:
                        await ws.send_json(snapshot)
                    except Exception:
                        dead.append(ws)
                for ws in dead:
                    self._listeners.discard(ws)

            elapsed = asyncio.get_running_loop().time() - t0
            await asyncio.sleep(max(0.002, dt - elapsed))

    def _ensure_armed(self) -> None:
        if not self.control_armed:
            raise RuntimeError(
                "Mode Lecture seule actif : cliquez sur « Activer le pilotage » avant d'envoyer une consigne."
            )
        if not self.supervisor.is_safe_to_move:
            raise RuntimeError("Réarmez d'abord la sécurité avant de déplacer le bras.")

    def set_target_joint_q(self, q: List[float]) -> None:
        if len(q) != NUM_JOINTS:
            raise ValueError(f"{NUM_JOINTS} angles articulaires requis pour l'AIRBOT P7")
        self._ensure_armed()
        if self.control_mode != "position_mit":
            self.set_mode("position_mit")
        lower = self.supervisor.limits.soft_lower()
        upper = self.supervisor.limits.soft_upper()
        self.target_q = [min(max(float(q[i]), lower[i]), upper[i]) for i in range(NUM_JOINTS)]

    def set_target_joint_v(self, v: List[float]) -> None:
        if len(v) != NUM_JOINTS:
            raise ValueError(f"{NUM_JOINTS} vitesses articulaires requises pour l'AIRBOT P7")
        self._ensure_armed()
        if self.control_mode != "velocity":
            self.set_mode("velocity")
        self.target_v = [float(x) for x in v]

    def set_gripper(
        self,
        value: float,
        *,
        effort_limit: Optional[float] = None,
        speed_mms: Optional[float] = None,
    ) -> None:
        self._ensure_armed()
        if effort_limit is not None:
            self.gripper_max_effort = max(0.5, min(15.0, float(effort_limit)))
        if speed_mms is not None:
            self.gripper_max_speed_mms = max(10.0, min(200.0, float(speed_mms)))
        self.target_gripper = max(0.0, min(1.0, float(value)))
        self.driver.set_gripper(
            self.target_gripper,
            effort_limit=self.gripper_max_effort,
            speed_mms=self.gripper_max_speed_mms,
        )

    def handle_gripper_command(self, payload: Dict[str, Any]) -> None:
        """Handle structured gripper commands (open/half/close/idle/clear_error/limits/target_mm)."""
        if "speed_mms" in payload:
            self.gripper_max_speed_mms = max(10.0, min(200.0, float(payload["speed_mms"])))
        if "effort_limit" in payload:
            self.gripper_max_effort = max(0.5, min(15.0, float(payload["effort_limit"])))

        action = payload.get("action")
        if action == "idle":
            self.driver.set_gripper_idle()
            self.log_event("info", "Gripper released to IDLE mode (no clamping force active).")
            return
        if action == "clear_error":
            self.driver.clear_gripper_error()
            self.log_event("info", "Gripper motor error clear command sent.")
            return
        if action == "open":
            self.set_gripper(1.0)
            self.log_event(
                "info",
                f"Opening gripper (70 mm · speed ≤ {self.gripper_max_speed_mms:.0f} mm/s · effort ≤ {self.gripper_max_effort:.1f}).",
            )
            return
        if action == "half":
            self.set_gripper(0.5)
            self.log_event("info", "Gripper set to half-open (35 mm).")
            return
        if action == "close":
            self.set_gripper(0.0)
            self.log_event(
                "info",
                f"Soft-closing gripper (0 mm · speed ≤ {self.gripper_max_speed_mms:.0f} mm/s · effort ≤ {self.gripper_max_effort:.1f}).",
            )
            return

        if "target_mm" in payload:
            ratio = max(0.0, min(1.0, float(payload["target_mm"]) / 70.0))
            self.set_gripper(ratio)
        elif "ratio" in payload:
            self.set_gripper(float(payload["ratio"]))
        elif "speed_mms" in payload or "effort_limit" in payload:
            self.log_event(
                "info",
                f"Gripper limits updated: speed ≤ {self.gripper_max_speed_mms:.0f} mm/s, effort ≤ {self.gripper_max_effort:.1f}.",
            )

    def apply_pose(self, pose_id: str) -> None:
        if pose_id not in SAFE_POSES:
            raise ValueError(f"Unknown pose: {pose_id}")
        pose = SAFE_POSES[pose_id]
        if self.control_mode == "ptp":
            self.ptp_target_q = list(pose["q"])
            self.log_event(
                "info",
                f"PTP target staged: \"{pose['name']}\". Click \"Execute PTP Move\" to run.",
            )
            return
        self._ensure_armed()
        self.set_target_joint_q(list(pose["q"]))
        self.log_event("info", f"Smooth move to pose \"{pose['name']}\".")

    def handle_ptp_command(self, payload: Dict[str, Any]) -> None:
        """Stage or execute a planned PTP trajectory with speed, acceleration, effort, and Z-floor safety."""
        if "velocity_scaling" in payload:
            self.ptp_vel_scale = max(0.05, min(0.50, float(payload["velocity_scaling"])))
        if "acceleration_scaling" in payload:
            self.ptp_acc_scale = max(0.05, min(0.50, float(payload["acceleration_scaling"])))

        if "pose" in payload:
            pose_id = str(payload["pose"])
            if pose_id not in SAFE_POSES:
                raise ValueError(f"Position inconnue: {pose_id}")
            raw_q = list(SAFE_POSES[pose_id]["q"])
        elif "q" in payload:
            if len(payload["q"]) != NUM_JOINTS:
                raise ValueError(f"{NUM_JOINTS} angles articulaires requis pour le mode PTP")
            raw_q = [float(x) for x in payload["q"]]
        elif payload.get("action") == "sync_current":
            self.ptp_target_q = list(self.state.q)
            self.log_event("info", "PTP target synced to current arm position.")
            return
        else:
            raw_q = list(self.ptp_target_q)

        lower = self.supervisor.limits.soft_lower()
        upper = self.supervisor.limits.soft_upper()
        q_clamped = [min(max(raw_q[i], lower[i]), upper[i]) for i in range(NUM_JOINTS)]
        self.ptp_target_q = q_clamped

        if payload.get("preview_only"):
            return

        self._ensure_armed()

        # Virtual Z-floor check (only in Simulation where our approximate FK matches the sim geometry;
        # on real P7 our stick-figure FK can invert J4 height and falsely block valid upward moves)
        if self.driver.driver_type == "simulation":
            _, tcp = forward_kinematics(q_clamped)
            if tcp[2] < self.supervisor.limits.z_min_m:
                raise RuntimeError(
                    f"PTP target rejected: tool height ({tcp[2] * 100:.1f} cm) below virtual floor "
                    f"({self.supervisor.limits.z_min_m * 100:.0f} cm)."
                )

        if self.control_mode != "ptp":
            self.set_mode("ptp")

        eff_torque = self.supervisor.limits.effective_max_torque()
        self.driver.send_ptp_joint(
            q_clamped,
            eff_torque,
            velocity_scaling=self.ptp_vel_scale,
            acceleration_scaling=self.ptp_acc_scale,
        )
        self.target_q = list(q_clamped)
        self.ptp_active = True
        self.log_event(
            "info",
            f"PTP trajectory started (velocity {int(self.ptp_vel_scale * 100)}%, "
            f"acceleration {int(self.ptp_acc_scale * 100)}%, torque capped).",
        )

    def handle_cartesian_command(self, payload: Dict[str, Any]) -> None:
        """Set or jog the Cartesian tool target (XYZ in meters + RPY in rad/deg or quaternion XYZW)."""
        if payload.get("action") == "sync_current":
            self._sync_cartesian_target()
            self.log_event("info", "Cartesian target synced to current tool pose.")
            return

        self._ensure_armed()
        if self.control_mode != "cartesian":
            self.set_mode("cartesian")

        pos = list(self.target_tcp_pos)
        rpy = quat_to_rpy(self.target_tcp_quat)

        if "position" in payload and len(payload["position"]) == 3:
            pos = [float(payload["position"][i]) for i in range(3)]
        if "position_mm" in payload and len(payload["position_mm"]) == 3:
            pos = [float(payload["position_mm"][i]) / 1000.0 for i in range(3)]

        if "orientation" in payload and len(payload["orientation"]) == 4:
            quat = quat_normalize([float(x) for x in payload["orientation"]])
            rpy = quat_to_rpy(quat)
        elif "rpy_deg" in payload and len(payload["rpy_deg"]) == 3:
            rpy = [math.radians(float(payload["rpy_deg"][i])) for i in range(3)]
        elif "rpy" in payload and len(payload["rpy"]) == 3:
            rpy = [float(payload["rpy"][i]) for i in range(3)]

        delta = payload.get("delta")
        if isinstance(delta, dict):
            pos[0] += float(delta.get("x", 0.0)) + float(delta.get("x_mm", 0.0)) / 1000.0
            pos[1] += float(delta.get("y", 0.0)) + float(delta.get("y_mm", 0.0)) / 1000.0
            pos[2] += float(delta.get("z", 0.0)) + float(delta.get("z_mm", 0.0)) / 1000.0
            rpy[0] += float(delta.get("roll", 0.0)) + math.radians(float(delta.get("roll_deg", 0.0)))
            rpy[1] += float(delta.get("pitch", 0.0)) + math.radians(float(delta.get("pitch_deg", 0.0)))
            rpy[2] += float(delta.get("yaw", 0.0)) + math.radians(float(delta.get("yaw_deg", 0.0)))

        # Clamp workspace bounds safely
        pos[0] = min(max(pos[0], -0.85), 0.85)
        pos[1] = min(max(pos[1], -0.85), 0.85)
        pos[2] = min(max(pos[2], -0.35), 1.05)
        # Keep pitch strictly inside (-89°, +89°) to avoid gimbal-lock flips in RPY UI
        rpy[1] = min(max(rpy[1], -math.radians(89.0)), math.radians(89.0))

        self.target_tcp_pos = pos
        self.target_tcp_quat = rpy_to_quat(rpy)

    def set_profile(self, profile_id: str) -> None:
        profile = self.supervisor.apply_profile(profile_id)
        # Keep gripper & PTP scaling aligned with the chosen safety profile
        gripper_presets = {
            "debutant": (50.0, 3.0),
            "collaboratif": (100.0, 6.0),
            "atelier": (160.0, 10.0),
        }
        ptp_presets = {
            "debutant": (0.10, 0.15),
            "collaboratif": (0.20, 0.25),
            "atelier": (0.35, 0.40),
        }
        if profile_id in gripper_presets:
            self.gripper_max_speed_mms, self.gripper_max_effort = gripper_presets[profile_id]
        if profile_id in ptp_presets:
            self.ptp_vel_scale, self.ptp_acc_scale = ptp_presets[profile_id]
        if self.control_armed:
            self.driver.apply_speed_limits(self.supervisor.limits.effective_max_vel())
        self.log_event("info", f"Safety profile applied: {profile.name}.")

    def update_limits(self, payload: Dict[str, Any]) -> None:
        lim = self.supervisor.limits
        if "speed_scale" in payload:
            lim.speed_scale = min(max(float(payload["speed_scale"]), 0.1), 1.0)
        if "torque_scale" in payload:
            lim.torque_scale = min(max(float(payload["torque_scale"]), 0.2), 1.0)
        if "stiffness_scale" in payload:
            lim.stiffness_scale = min(max(float(payload["stiffness_scale"]), 0.2), 1.0)
        if "z_min_m" in payload:
            lim.z_min_m = min(max(float(payload["z_min_m"]), 0.0), 0.35)
        if "collision_stop_enabled" in payload:
            lim.collision_stop_enabled = bool(payload["collision_stop_enabled"])
        if "singularity_avoidance_enabled" in payload:
            lim.singularity_avoidance_enabled = bool(payload["singularity_avoidance_enabled"])
        if "contact_sensitivity" in payload:
            lim.contact_sensitivity = min(max(float(payload["contact_sensitivity"]), 0.5), 2.0)
        if "max_vel" in payload and len(payload["max_vel"]) == NUM_JOINTS:
            lim.max_vel = [min(max(float(v), 0.05), 2.5) for v in payload["max_vel"]]
        if "max_torque" in payload and len(payload["max_torque"]) == NUM_JOINTS:
            lim.max_torque = [min(max(float(t), 0.5), 35.0) for t in payload["max_torque"]]
        if self.control_armed:
            self.driver.apply_speed_limits(lim.effective_max_vel())
        self.log_event(
            "info",
            f"Limits updated: velocity {int(lim.speed_scale * 100)}%, torque {int(lim.torque_scale * 100)}%, "
            f"stiffness {int(lim.stiffness_scale * 100)}%, contact sensitivity {int(lim.contact_sensitivity * 100)}%.",
        )

    def set_mode(self, mode: str) -> None:
        if mode not in ("position_mit", "cartesian", "ptp", "velocity", "gravity_comp"):
            raise ValueError(f"Unknown mode: {mode}")
        self._ensure_armed()
        if mode == self.control_mode:
            return
        if self.control_mode == "gravity_comp":
            self.driver.exit_gravity_compensation()
        elif self.control_mode == "ptp":
            self.driver.exit_ptp_mode()
            self.ptp_active = False

        if mode == "gravity_comp":
            self.driver.enter_gravity_compensation()
            self.target_v = [0.0] * NUM_JOINTS
            self.log_event(
                "info",
                "Gravity Compensation mode active: you can guide the P7 arm freely by hand.",
            )
        elif mode == "ptp":
            self.driver.enter_ptp_mode()
            self.target_q = list(self.state.q)
            self.ptp_target_q = list(self.state.q)
            self.target_v = [0.0] * NUM_JOINTS
            self.ptp_active = False
            self.log_event(
                "info",
                "PTP (Planned Point-to-Point) mode active: stage the target then click \"Execute PTP Move\".",
            )
        elif mode == "cartesian":
            self.target_q = list(self.state.q)
            self.target_v = [0.0] * NUM_JOINTS
            self._sync_cartesian_target()
            self.log_event(
                "info",
                "Tool Pose Control (XYZ + Rotations) active: linear/angular speed and torque capped.",
            )
        else:
            self.target_q = list(self.state.q)
            self.target_v = [0.0] * NUM_JOINTS
            label = "Safe Position (Servo/Effort)" if mode == "position_mit" else "Capped Velocity (Jog)"
            self.log_event("info", f"Control mode: {label}.")
        self.control_mode = mode

    def trigger_estop(self, reason: Optional[str] = None) -> None:
        self._estop_seq = getattr(self, "_estop_seq", 0) + 1
        msg = reason or "EMERGENCY STOP triggered — motors braked."
        self.supervisor.trigger_estop(msg)
        self.driver.emergency_stop()
        self.control_armed = False
        self.ptp_active = False
        self.target_q = list(self.state.q)
        self.target_v = [0.0] * NUM_JOINTS
        self.log_event("danger", msg)

    def reset_faults(self) -> None:
        self.driver.reset_error()
        self.supervisor.reset_faults()
        self.state = self.driver.read_state()
        self.supervisor.sync_torque_baseline(self.state.torque)
        self.target_q = list(self.state.q)
        self.target_v = [0.0] * NUM_JOINTS
        # Always stay safely locked (read-only) after reset until user explicitly arms
        self.control_armed = False
        self.log_event(
            "info",
            "Emergency stop cleared: arm remains locked (Read-Only). Click \"Enable Control\" to resume.",
        )

    def reset_to_idle(self, preempt_source: str = "teleoperation") -> Dict[str, Any]:
        """Safe zero-motion recovery mode: clear faults & return arm/EEF to IDLE (locked)."""
        # Immediately disarm before blocking SDK calls so step_once() sends zero servo commands during reset
        estop_seq_before = getattr(self, "_estop_seq", 0)
        self.control_armed = False
        self.control_mode = "position_mit"
        self.ptp_active = False
        self.target_v = [0.0] * NUM_JOINTS

        result = self.driver.reset_to_idle(preempt_source=preempt_source)

        # Preserve any new E-Stop triggered while reset_to_idle was running
        if getattr(self, "_estop_seq", 0) != estop_seq_before:
            result = dict(result)
            result["ok"] = False
            result["message"] = (
                "Arrêt d'urgence déclenché pendant le Reset IDLE — arrêt d'urgence maintenu."
            )
        else:
            self.supervisor.reset_faults()

        self.control_armed = False
        self.control_mode = "position_mit"
        self.ptp_active = False
        self.state = self.driver.read_state()
        self.target_q = list(self.state.q)
        self.ptp_target_q = list(self.state.q)
        self.target_v = [0.0] * NUM_JOINTS
        level = "info" if result.get("ok") else "warn"
        self.log_event(level, str(result.get("message", "Reset IDLE exécuté.")))
        return result

    def inject_obstacle(self, joint_index: int = 1, torque_nm: Optional[float] = None) -> None:
        if self.driver.driver_type != "simulation":
            raise RuntimeError("Obstacle simulation is only available in Simulation mode.")
        eff_t = self.supervisor.limits.effective_max_torque()
        idx = min(max(int(joint_index), 0), NUM_JOINTS - 1)
        tau = float(torque_nm) if torque_nm is not None else round(eff_t[idx] * 1.25, 2)
        self.driver.inject_obstacle(idx, tau)
        self.log_event(
            "warn",
            f"Simulated contact test on J{idx + 1} ({tau:.2f} N·m) — verifying over-torque stop...",
        )

    def switch_driver(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        kind = str(payload.get("driver", "simulation"))
        new_driver: RobotDriver
        endpoint: str

        if kind == "simulation":
            new_driver = SimDriver()
            endpoint = "Local 7-DOF Physics Simulator (P7)"
        elif kind in ("p7_grpc", "grpc"):
            host = str(payload.get("host", "192.168.25.201")).strip() or "192.168.25.201"
            port = int(payload.get("port", 50071))
            new_driver = AirbotP7Driver(backend="grpc", host=host, port=port)
            endpoint = f"AIRBOT P7 gRPC ({host}:{port})"
        elif kind in ("p7_dds", "dds"):
            domain_id = int(payload.get("domain_id", 0))
            side = str(payload.get("side", "none")).strip() or "none"
            new_driver = AirbotP7Driver(backend="dds", domain_id=domain_id, side=side)
            endpoint = f"AIRBOT P7 DDS (domain={domain_id}, side={side})"
        else:
            raise ValueError(f"Transport inconnu: {kind}")

        # Connect in strictly READ-ONLY mode before replacing current driver
        new_driver.connect()

        old = self.driver
        self.driver = new_driver
        old.disconnect()

        self.supervisor.reset_faults()
        self.state = self.driver.read_state()
        self.target_q = list(self.state.q)
        self.target_v = [0.0] * NUM_JOINTS
        self.control_mode = "position_mit"

        # Always start locked (read-only) after switching driver
        self.control_armed = False

        self.connection_info = {
            "driver": self.driver.driver_type,
            "endpoint": endpoint,
            "connected": True,
        }
        self.log_event(
            "info",
            f"Connected READ-ONLY to {endpoint} (FSM={self.state.fsm_state}, "
            f"controller={self.state.controller_state}). No motion sent.",
        )
        return self.connection_info

    def get_snapshot(self) -> Dict[str, Any]:
        points, fk_tcp, _ = forward_kinematics_pose(self.state.q)
        curr_pos, curr_quat = self._current_tcp_pose()
        curr_rpy_deg = [round(math.degrees(a), 1) for a in quat_to_rpy(curr_quat)]
        target_rpy_deg = [round(math.degrees(a), 1) for a in quat_to_rpy(self.target_tcp_quat)]
        if self.control_mode == "cartesian":
            target_tcp = [round(x, 4) for x in self.target_tcp_pos]
        else:
            preview_q = self.ptp_target_q if self.control_mode == "ptp" else self.target_q
            _, target_tcp = forward_kinematics(preview_q)
        tcp = curr_pos if self.state.tcp_measured is not None else fk_tcp
        return {
            "connection": self.connection_info,
            "mode": self.control_mode,
            "control_armed": self.control_armed,
            "arm_token": self.arm_token,
            "cartesian": {
                "position": [round(x, 4) for x in curr_pos],
                "orientation": [round(x, 5) for x in curr_quat],
                "rpy_deg": curr_rpy_deg,
                "target_position": [round(x, 4) for x in self.target_tcp_pos],
                "target_orientation": [round(x, 5) for x in self.target_tcp_quat],
                "target_rpy_deg": target_rpy_deg,
                "max_linear_vel_m_s": self.supervisor.limits.effective_max_linear_vel(),
                "max_angular_vel_deg_s": round(
                    math.degrees(self.supervisor.limits.effective_max_angular_vel()), 1
                ),
            },
            "ptp": {
                "target_q": [round(x, 4) for x in self.ptp_target_q],
                "velocity_scaling": round(self.ptp_vel_scale, 3),
                "acceleration_scaling": round(self.ptp_acc_scale, 3),
                "active": self.ptp_active,
            },
            "service": {
                "fsm_state": self.state.fsm_state,
                "controller_state": self.state.controller_state,
                "valid": self.state.service_valid,
                "arm_sn": self.state.arm_sn,
                "eef_type": self.state.eef_type,
            },
            "safety": {
                "estop_active": self.supervisor.estop_active,
                "collision_tripped": self.supervisor.collision_tripped,
                "safe_to_move": self.supervisor.is_safe_to_move,
                "trip_reason": self.supervisor.trip_reason,
                "trip_joint": self.supervisor.trip_joint,
                "active_clamps": self.active_clamps,
                "singularity": {
                    **self.singularity,
                    "avoidance_enabled": self.supervisor.limits.singularity_avoidance_enabled,
                },
                "limits": self.supervisor.limits.to_dict(),
            },
            "state": {
                "num_joints": NUM_JOINTS,
                "q": self.state.q,
                "v": self.state.v,
                "torque": self.state.torque,
                "external_torque": self.state.external_torque,
                "temperature": self.state.temperature,
                "error_codes": self.state.error_codes,
                "gripper": self.state.gripper_ratio,
                "gripper_mm": self.state.gripper_mm,
                "gripper_vel_mms": self.state.gripper_vel_mms,
                "gripper_effort": self.state.gripper_effort,
                "gripper_temp": self.state.gripper_temp,
                "gripper_error": self.state.gripper_error,
                "eef_detected": self.state.eef_detected,
                "eef_dof": self.state.eef_dof,
                "eef_mode": self.state.eef_mode,
                "target_q": [round(x, 4) for x in self.target_q],
                "target_v": [round(x, 4) for x in self.target_v],
                "target_gripper": round(self.target_gripper, 3),
                "gripper_limits": {
                    "max_speed_mms": self.gripper_max_speed_mms,
                    "max_effort": self.gripper_max_effort,
                },
                "torque_ratios": self.torque_ratios,
                "velocity_ratios": self.velocity_ratios,
                "skeleton": points,
                "tcp": tcp,
                "target_tcp": target_tcp,
            },
            "meta": {
                "pid": os.getpid(),
                "controller_file": str(Path(__file__).resolve()),
                "joint_names": JOINT_NAMES_FR,
                "profiles": {
                    k: {
                        "id": v.id,
                        "name": v.name,
                        "description": v.description,
                        "max_vel": v.max_vel,
                        "max_torque": v.max_torque,
                    }
                    for k, v in SAFETY_PROFILES.items()
                },
                "poses": SAFE_POSES,
            },
            "events": [e.to_dict() for e in list(self.events)[:25]],
        }
