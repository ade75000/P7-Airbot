"""Real AIRBOT P7 + EEF (gripper) driver backed by official `arm-p7-sdk` 1.2.8 (gRPC or DDS).

Safety guarantees:
- `connect()` is 100% READ-ONLY: it never acquires control authority, never switches
  the arm or EEF controller out of `idle`, and never sends any motion command.
- Motion commands (`move_joint` / `move_eef` / `enter_gravity_compensation_mode`) are
  only sent after explicit `acquire_control()` and always carry effort ceilings
  (`JointMoveOptions(eff=...)` / `EEFMoveOptions(eff=...)`) and clamped speed limits.
- `emergency_stop()` calls `set_arm_emergency_stop(True)` and switches EEF to `idle`.
"""

from __future__ import annotations

import logging
import time
import traceback
from typing import Any, List, Optional

LOGGER = logging.getLogger("airbot_p7_ui")

from ..kinematics import (
    NUM_JOINTS,
    SDK_MAX_PHYS_SPEED,
    SDK_MIN_PHYS_SPEED,
)
from .base import RobotDriver, RobotState


class AirbotP7Driver(RobotDriver):
    """Connects to AIRBOT P7 + EEF via `arm_p7_sdk.AirbotClient` (backend='grpc' or 'dds')."""

    GRIPPER_MAX_MM = 70.0

    def __init__(
        self,
        backend: str = "grpc",
        host: str = "192.168.25.201",
        port: int = 50071,
        domain_id: int = 0,
        side: str = "none",
        client_factory: Optional[Any] = None,
    ) -> None:
        self.backend = backend
        self.driver_type = "p7_grpc" if backend == "grpc" else "p7_dds"
        self.host = host
        self.port = int(port)
        self.domain_id = int(domain_id)
        self.side = side
        self._client_factory = client_factory
        self._client: Any = None
        self._sdk: Any = None
        self._control_acquired: bool = False
        self._active_controller: str = "idle"
        self._eef_csp_ready: bool = False
        self._eef_detected: bool = False
        self._eef_dof: int = 1
        self._eef_mode: str = "idle"
        self._arm_sn: str = ""
        self._eef_type: str = ""
        self._last_eef_speed: Optional[float] = None
        self._last_valid_state: Optional[RobotState] = None

    def _import_sdk(self) -> Any:
        if self._sdk is not None:
            return self._sdk
        try:
            import arm_p7_sdk  # type: ignore

            self._sdk = arm_p7_sdk
            return arm_p7_sdk
        except ImportError as exc:
            raise RuntimeError(
                "Le package `arm-p7-sdk` (1.2.8) n'est pas installé dans cet environnement Python. "
                "Installez-le sur le PC relié au robot (`pip install arm_p7_sdk-1.2.8-py3-none-any.whl`) "
                "ou utilisez le mode Simulation."
            ) from exc

    def connect(self) -> None:
        """Connect in READ-ONLY mode and wait up to 5s for valid ServiceState."""
        if self._client_factory is not None:
            client = self._client_factory()
        else:
            sdk = self._import_sdk()
            if self.backend == "grpc":
                client = sdk.AirbotClient(
                    backend="grpc",
                    host=self.host,
                    port=self.port,
                    client_name="airbot-p7-safe-ui",
                )
            else:
                client = sdk.AirbotClient(
                    backend="dds",
                    domain_id=self.domain_id,
                    side=self.side,
                    client_name="airbot-p7-safe-ui",
                )

        deadline = time.monotonic() + 8.0
        svc = None
        last_err: Optional[Exception] = None
        while time.monotonic() < deadline:
            try:
                svc = client.get_service_state()
                if svc is not None and getattr(svc, "valid", False):
                    break
            except Exception as exc:
                last_err = exc
            time.sleep(0.1)

        if svc is None or not getattr(svc, "valid", False):
            try:
                client.close()
            except Exception:
                pass
            target = f"{self.host}:{self.port}" if self.backend == "grpc" else f"DDS domain {self.domain_id}"
            detail = f" ({last_err})" if last_err is not None else ""
            raise RuntimeError(
                f"Service AIRBOT P7 indisponible sur {target} après 8 s{detail}. "
                "Vérifiez l'alimentation du bras et l'adresse IP, ou restez en mode Simulation."
            )

        self._client = client
        self._control_acquired = False
        self._eef_csp_ready = False
        self._last_eef_speed = None
        self._active_controller = getattr(svc, "controller_state", "idle")

        # Read firmware & EEF metadata (strictly read-only)
        try:
            fw = self._client.get_firmware_info()
            if fw is not None:
                self._arm_sn = str(getattr(fw, "arm_sn", "") or "")
                self._eef_type = str(getattr(fw, "eef_type", "") or "")
                fw_dof = int(getattr(fw, "eef_dof", 0) or 0)
                if fw_dof > 0:
                    self._eef_dof = fw_dof
                    self._eef_detected = True
                elif self._eef_type:
                    self._eef_detected = True
        except Exception:
            pass

        try:
            eef_mode_info = self._client.get_eef_mode()
            if isinstance(eef_mode_info, dict):
                if eef_mode_info.get("has_eef"):
                    self._eef_detected = True
                if eef_mode_info.get("current_mode"):
                    self._eef_mode = str(eef_mode_info["current_mode"])
        except Exception:
            pass

    def disconnect(self) -> None:
        if self._client is not None:
            try:
                if self._control_acquired:
                    self.release_control()
            except Exception:
                pass
            try:
                self._client.close()
            except Exception:
                pass
            self._client = None
        self._control_acquired = False
        self._eef_csp_ready = False

    def acquire_control(self) -> bool:
        if self._client is None:
            raise RuntimeError("Client AIRBOT P7 non connecté.")
        LOGGER.warning(
            "[P7-UI] AirbotP7Driver.acquire_control() appelé\n%s",
            "".join(traceback.format_stack(limit=10)),
        )
        ok = bool(self._client.acquire_control(lease_ms=15_000, renew_period_s=5.0))
        if not ok:
            raise RuntimeError(
                "Impossible d'obtenir le contrôle (un autre client détient peut-être déjà le bail)."
            )
        sdk = self._import_sdk() if self._client_factory is None else None
        ctrl_enum = sdk.Controller.servo_control if sdk is not None else "servo_control"
        sw_ok = bool(self._client.switch_controller(ctrl_enum, timeout_ms=5_000))
        if not sw_ok:
            self._client.release_control()
            raise RuntimeError("Échec du passage en mode `servo_control` sur le P7.")
        self._control_acquired = True
        self._active_controller = "servo_control"
        return True

    def release_control(self) -> None:
        if self._client is None:
            return
        try:
            sdk = self._import_sdk() if self._client_factory is None else None
            idle_enum = sdk.Controller.idle if sdk is not None else "idle"
            self._client.switch_controller(idle_enum, timeout_ms=5_000)
        except Exception:
            pass
        try:
            self.set_gripper_idle()
        except Exception:
            pass
        try:
            self._client.release_control()
        except Exception:
            pass
        self._control_acquired = False
        self._active_controller = "idle"

    def read_state(self) -> RobotState:
        if self._client is None:
            raise RuntimeError("Client AIRBOT P7 non connecté.")

        svc = None
        try:
            svc = self._client.get_service_state()
        except Exception:
            pass
        js = None
        try:
            js = self._client.get_arm_joint_state()
        except Exception:
            pass
        ms = None
        try:
            ms = self._client.get_arm_motor_state()
        except Exception:
            pass
        eef = None
        try:
            eef = self._client.get_eef_joint_state()
        except Exception:
            pass
        eef_ms = None
        try:
            eef_ms = self._client.get_eef_motor_state()
        except Exception:
            pass
        pose = None
        try:
            pose = self._client.get_end_pose()
        except Exception:
            pass

        prev = self._last_valid_state
        if js is not None and len(js.angles) >= NUM_JOINTS:
            q = [round(float(x), 5) for x in js.angles[:NUM_JOINTS]]
            v = [round(float(x), 5) for x in js.velocities[:NUM_JOINTS]]
            t = [round(float(x), 4) for x in js.efforts[:NUM_JOINTS]]
        elif prev is not None:
            q, v, t = list(prev.q), list(prev.v), list(prev.torque)
        else:
            q, v, t = [0.0] * NUM_JOINTS, [0.0] * NUM_JOINTS, [0.0] * NUM_JOINTS

        if ms is not None and len(ms.motor_temperatures) >= NUM_JOINTS:
            temp = [round(float(x), 2) for x in ms.motor_temperatures[:NUM_JOINTS]]
            errs = [int(x) for x in ms.error_ids[:NUM_JOINTS]]
        elif prev is not None:
            temp, errs = list(prev.temperature), list(prev.error_codes)
        else:
            temp, errs = [0.0] * NUM_JOINTS, [0] * NUM_JOINTS

        # EEF joint & motor state
        gripper_mm = prev.gripper_mm if prev is not None else 0.0
        gripper_vel = prev.gripper_vel_mms if prev is not None else 0.0
        gripper_eff = prev.gripper_effort if prev is not None else 0.0
        if eef is not None and getattr(eef, "eef_pos", None):
            self._eef_detected = True
            self._eef_dof = max(1, len(eef.eef_pos))
            gripper_mm = round(float(eef.eef_pos[0]), 1)
            if getattr(eef, "eef_vel", None):
                gripper_vel = round(float(eef.eef_vel[0]), 1)
            if getattr(eef, "eef_eff", None):
                gripper_eff = round(float(eef.eef_eff[0]), 2)

        gripper_temp = prev.gripper_temp if prev is not None else 0.0
        gripper_err = prev.gripper_error if prev is not None else 0
        if eef_ms is not None:
            if getattr(eef_ms, "eef_motor_temp", None):
                gripper_temp = round(float(eef_ms.eef_motor_temp[0]), 1)
            if getattr(eef_ms, "eef_error_id", None):
                gripper_err = int(eef_ms.eef_error_id[0])

        tcp_measured = None
        tcp_orientation_measured = None
        if pose is not None and getattr(pose, "position", None):
            tcp_measured = [round(float(x), 4) for x in pose.position[:3]]
        if pose is not None and getattr(pose, "orientation", None):
            ori = [float(x) for x in pose.orientation[:4]]
            if len(ori) == 4:
                tcp_orientation_measured = [round(x, 6) for x in ori]

        state = RobotState(
            q=q,
            v=v,
            torque=t,
            external_torque=[0.0] * NUM_JOINTS,
            temperature=temp,
            error_codes=errs,
            eef_detected=self._eef_detected,
            eef_dof=self._eef_dof,
            eef_mode=self._eef_mode,
            gripper_mm=gripper_mm,
            gripper_ratio=round(min(max(gripper_mm / self.GRIPPER_MAX_MM, 0.0), 1.0), 3),
            gripper_vel_mms=gripper_vel,
            gripper_effort=gripper_eff,
            gripper_temp=gripper_temp,
            gripper_error=gripper_err,
            fsm_state=str(getattr(svc, "fsm_state", "UNKNOWN")) if svc is not None else "UNKNOWN",
            controller_state=str(getattr(svc, "controller_state", "idle")) if svc is not None else "idle",
            service_valid=bool(getattr(svc, "valid", False)) if svc is not None else False,
            arm_sn=self._arm_sn,
            eef_type=self._eef_type,
            tcp_measured=tcp_measured,
            tcp_orientation_measured=tcp_orientation_measured,
        )
        self._last_valid_state = state
        return state

    def apply_speed_limits(self, max_vel: List[float]) -> None:
        if self._client is None or not self._control_acquired:
            return
        sdk_speeds = [
            min(max(float(v), SDK_MIN_PHYS_SPEED), SDK_MAX_PHYS_SPEED)
            for v in max_vel[:NUM_JOINTS]
        ]
        try:
            self._client.set_arm_speed(sdk_speeds)
        except Exception:
            pass

    def send_servo_joint(
        self,
        q_target: List[float],
        v_target: List[float],
        kp: List[float],
        kd: List[float],
        torque_limit: List[float],
    ) -> None:
        if self._client is None or not self._control_acquired:
            return
        if self._client_factory is not None:
            self._client.move_joint(
                list(q_target[:NUM_JOINTS]),
                {"eff": list(torque_limit[:NUM_JOINTS]), "blocking": False},
            )
            return
        sdk = self._import_sdk()
        options = sdk.JointMoveOptions(
            eff=[float(x) for x in torque_limit[:NUM_JOINTS]],
            blocking=False,
        )
        self._client.move_joint([float(x) for x in q_target[:NUM_JOINTS]], options, timeout_ms=500)

    def send_servo_cartesian(
        self,
        position: List[float],
        orientation: List[float],
        torque_limit: List[float],
    ) -> None:
        # HARD SAFETY GATE: never send Cartesian pose command unless explicitly armed
        if self._client is None or not self._control_acquired:
            return
        pos_tuple = (float(position[0]), float(position[1]), float(position[2]))
        ori_tuple = (
            float(orientation[0]),
            float(orientation[1]),
            float(orientation[2]),
            float(orientation[3]),
        )
        eff_list = [float(x) for x in torque_limit[:NUM_JOINTS]]
        if self._client_factory is not None:
            self._client.move_end_pose(
                {"position": list(pos_tuple), "orientation": list(ori_tuple)},
                {"eff": eff_list, "blocking": False},
            )
            return
        sdk = self._import_sdk()
        pose_obj = sdk.CartesianPose(position=pos_tuple, orientation=ori_tuple)
        options = sdk.CartesianMoveOptions(
            eff=eff_list,
            blocking=False,
        )
        self._client.move_end_pose(pose_obj, options, timeout_ms=500)

    def enter_gravity_compensation(self) -> None:
        if self._client is None or not self._control_acquired:
            return
        ok = bool(self._client.enter_gravity_compensation_mode(timeout_ms=3_000))
        if not ok:
            raise RuntimeError("Impossible d'activer la compensation de gravité sur le P7.")
        self._active_controller = "gravity_compensation"

    def exit_gravity_compensation(self) -> None:
        if self._client is None or not self._control_acquired:
            return
        sdk = self._import_sdk() if self._client_factory is None else None
        ctrl_enum = sdk.Controller.servo_control if sdk is not None else "servo_control"
        self._client.switch_controller(ctrl_enum, timeout_ms=3_000)
        self._active_controller = "servo_control"

    def enter_ptp_mode(self) -> None:
        if self._client is None or not self._control_acquired:
            return
        sdk = self._import_sdk() if self._client_factory is None else None
        ctrl_enum = sdk.Controller.planning_control if sdk is not None else "planning_control"
        sw_ok = bool(self._client.switch_controller(ctrl_enum, timeout_ms=5_000))
        if not sw_ok:
            raise RuntimeError("Impossible de passer en mode PTP (`Controller.planning_control`) sur le P7.")
        self._active_controller = "planning_control"

    def exit_ptp_mode(self) -> None:
        if self._client is None or not self._control_acquired:
            return
        sdk = self._import_sdk() if self._client_factory is None else None
        ctrl_enum = sdk.Controller.servo_control if sdk is not None else "servo_control"
        self._client.switch_controller(ctrl_enum, timeout_ms=5_000)
        self._active_controller = "servo_control"

    def send_ptp_joint(
        self,
        q_target: List[float],
        torque_limit: List[float],
        velocity_scaling: float = 0.1,
        acceleration_scaling: float = 0.15,
    ) -> None:
        # HARD SAFETY GATE: never send PTP trajectory unless explicitly armed
        if self._client is None or not self._control_acquired:
            return
        vel_scale = max(0.05, min(0.50, float(velocity_scaling)))
        acc_scale = max(0.05, min(0.50, float(acceleration_scaling)))
        q_list = [float(x) for x in q_target[:NUM_JOINTS]]
        eff_list = [float(x) for x in torque_limit[:NUM_JOINTS]]

        if self._active_controller != "planning_control":
            self.enter_ptp_mode()

        if self._client_factory is not None:
            self._client.move_joint(
                q_list,
                {
                    "motion_type": "ptp",
                    "eff": eff_list,
                    "velocity_scaling_factor": vel_scale,
                    "acceleration_scaling_factor": acc_scale,
                    "blocking": False,
                },
            )
            return

        sdk = self._import_sdk()
        options = sdk.JointMoveOptions(
            eff=eff_list,
            motion_type="ptp",
            sampling_time=0.01,
            allow_planning_time=5.0,
            velocity_scaling_factor=vel_scale,
            acceleration_scaling_factor=acc_scale,
            blocking=False,
        )
        ok = bool(self._client.move_joint(q_list, options, timeout_ms=5_000))
        if not ok:
            raise RuntimeError("Trajectoire PTP refusée par le planificateur du P7 (vérifiez les butées/limites).")

    def set_gripper(
        self,
        ratio: float,
        effort_limit: float = 3.0,
        speed_mms: float = 50.0,
    ) -> None:
        """Move EEF in safe CSP mode with explicit speed (mm/s) and effort ceiling."""
        if self._client is None or not self._control_acquired:
            return
        target_mm = round(max(0.0, min(1.0, float(ratio))) * self.GRIPPER_MAX_MM, 1)
        safe_eff = max(0.5, min(15.0, float(effort_limit)))
        safe_spd = max(10.0, min(200.0, float(speed_mms)))
        dof = max(1, self._eef_dof)
        pos_list = [target_mm] * dof
        eff_list = [safe_eff] * dof

        if self._client_factory is not None:
            if not self._eef_csp_ready:
                self._client.switch_eef_control_mode("csp", timeout_ms=3_000)
                self._eef_csp_ready = True
                self._eef_mode = "csp"
            if self._last_eef_speed != safe_spd:
                self._client.set_eef_speed(safe_spd)
                self._last_eef_speed = safe_spd
            self._client.move_eef(pos_list, {"eff": eff_list, "blocking": False})
            return

        sdk = self._import_sdk()
        if not self._eef_csp_ready:
            sw_ok = bool(self._client.switch_eef_control_mode(sdk.EEFControlMode.csp, timeout_ms=3_000))
            if not sw_ok:
                raise RuntimeError("Impossible de passer la pince en mode CSP (`EEFControlMode.csp`).")
            self._eef_csp_ready = True
            self._eef_mode = "csp"
        if self._last_eef_speed != safe_spd:
            self._client.set_eef_speed(safe_spd)
            self._last_eef_speed = safe_spd
        options = sdk.EEFMoveOptions(eff=eff_list, blocking=False)
        self._client.move_eef(pos_list, options, timeout_ms=500)

    def set_gripper_idle(self) -> None:
        if self._client is None:
            return
        if self._eef_csp_ready or self._eef_mode != "idle":
            try:
                if self._client_factory is not None:
                    self._client.switch_eef_control_mode("idle", timeout_ms=3_000)
                else:
                    sdk = self._import_sdk()
                    self._client.switch_eef_control_mode(sdk.EEFControlMode.idle, timeout_ms=3_000)
            except Exception:
                pass
        self._eef_csp_ready = False
        self._eef_mode = "idle"

    def clear_gripper_error(self) -> None:
        if self._client is not None:
            try:
                self._client.clear_eef_motor_err()
            except Exception:
                pass

    def emergency_stop(self) -> None:
        if self._client is not None:
            try:
                self._client.set_arm_emergency_stop(True)
            except Exception:
                pass
            try:
                self.set_gripper_idle()
            except Exception:
                pass
        self._control_acquired = False
        self._active_controller = "idle"

    def reset_error(self) -> None:
        if self._client is not None:
            try:
                self._client.set_arm_emergency_stop(False)
            except Exception:
                pass
            try:
                ms = self._client.get_arm_motor_state()
                if ms is not None and any(int(c) != 0 for c in ms.error_ids):
                    self._client.clear_error()
            except Exception:
                pass
            try:
                eef_ms = self._client.get_eef_motor_state()
                if eef_ms is not None and any(int(c) != 0 for c in getattr(eef_ms, "eef_error_id", [])):
                    self._client.clear_eef_motor_err()
            except Exception:
                pass
        self._control_acquired = False
        self._eef_csp_ready = False
        self._eef_mode = "idle"
        self._active_controller = "idle"

    def _create_handover_client(self, source_name: str) -> Any:
        if self._client_factory is not None:
            try:
                return self._client_factory(source_name=source_name)
            except TypeError:
                return self._client_factory()
        sdk = self._import_sdk()
        if self.backend == "grpc":
            return sdk.AirbotClient(
                backend="grpc",
                host=self.host,
                port=self.port,
                source_name=source_name,
                client_name="airbot-p7-reset-idle",
            )
        return sdk.AirbotClient(
            backend="dds",
            domain_id=self.domain_id,
            side=self.side,
            source_name=source_name,
            client_name="airbot-p7-reset-idle",
        )

    def reset_to_idle(self, preempt_source: str = "teleoperation") -> dict:
        """Zero-motion recovery: clear E-Stop/motor errors and switch arm & EEF to IDLE.

        Never sends any motion command. If another client holds the control lease,
        attempts a guarded handover with `source_name=preempt_source` and `preempt=True`
        (only calling `switch_controller(idle)` when lease acquisition succeeds).
        """
        if self._client is None:
            raise RuntimeError("Client AIRBOT P7 non connecté.")

        sdk = self._import_sdk() if self._client_factory is None else None
        idle_ctrl = sdk.Controller.idle if sdk is not None else "idle"
        idle_eef = sdk.EEFControlMode.idle if sdk is not None else "idle"

        switched = False
        eef_switched = not self._eef_detected
        eef_clear_failed = False
        preempted = False

        # Step 1: Clear software E-Stop & arm/EEF motor errors (zero motion)
        try:
            self._client.set_arm_emergency_stop(False)
        except Exception:
            pass
        try:
            self._client.clear_error()
        except Exception:
            pass
        if self._eef_detected:
            try:
                self._client.clear_eef_motor_err()
            except Exception:
                eef_clear_failed = True

        # Step 2: Acquire temporary lease (only call switch_controller if lease is held!)
        had_lease = self._control_acquired
        got_lease = had_lease
        if not got_lease:
            try:
                got_lease = bool(self._client.acquire_control(lease_ms=10_000, renew_period_s=5.0))
            except Exception:
                got_lease = False

        if got_lease:
            try:
                switched = bool(self._client.switch_controller(idle_ctrl, timeout_ms=5_000))
            except Exception:
                switched = False
            if self._eef_detected:
                try:
                    eef_switched = bool(self._client.switch_eef_control_mode(idle_eef, timeout_ms=3_000))
                except Exception:
                    eef_switched = False
            try:
                self._client.release_control()
            except Exception:
                pass
        elif preempt_source:
            # Another client holds the lease: attempt guarded high-priority handover only when explicitly requested
            ho_client = None
            try:
                ho_client = self._create_handover_client(preempt_source)
                try:
                    ho_ok = bool(
                        ho_client.acquire_control(
                            lease_ms=10_000,
                            renew_period_s=5.0,
                            preempt=True,
                        )
                    )
                except TypeError:
                    ho_ok = bool(ho_client.acquire_control(lease_ms=10_000, renew_period_s=5.0))

                if ho_ok:
                    preempted = True
                    try:
                        ho_client.set_arm_emergency_stop(False)
                    except Exception:
                        pass
                    try:
                        ho_client.clear_error()
                    except Exception:
                        pass
                    try:
                        switched = bool(ho_client.switch_controller(idle_ctrl, timeout_ms=5_000))
                    except Exception:
                        switched = False
                    if self._eef_detected:
                        try:
                            eef_switched = bool(ho_client.switch_eef_control_mode(idle_eef, timeout_ms=3_000))
                        except Exception:
                            eef_switched = False
                    try:
                        ho_client.release_control()
                    except Exception:
                        pass
            except Exception:
                pass
            finally:
                if ho_client is not None and ho_client is not self._client:
                    try:
                        ho_client.close()
                    except Exception:
                        pass

        self._control_acquired = False
        self._eef_csp_ready = False
        if eef_switched:
            self._eef_mode = "idle"
        try:
            real_eef_mode = self._client.get_eef_mode()
            if isinstance(real_eef_mode, dict):
                mode_val = real_eef_mode.get("current_mode")
                if mode_val is not None:
                    self._eef_mode = str(getattr(mode_val, "value", mode_val)).lower()
            elif real_eef_mode is not None:
                self._eef_mode = str(getattr(real_eef_mode, "value", real_eef_mode)).lower()
        except Exception:
            pass
        self._active_controller = "idle"

        # Step 3: Read authoritative fresh state from P7
        st = self.read_state()
        is_idle = st.fsm_state.upper() == "IDLE"
        eef_mode_str = str(st.eef_mode).lower()
        eef_idle_ok = (not self._eef_detected) or (
            eef_mode_str == "idle" or (eef_switched and eef_mode_str in ("unknown", ""))
        )
        eef_fault_ok = (not self._eef_detected) or (st.gripper_error == 0)
        overall_ok = is_idle and eef_idle_ok and eef_fault_ok

        if overall_ok:
            msg = (
                "Bras AIRBOT P7 remis en IDLE (verrouillé, aucun mouvement)"
                + (" après reprise du bail." if preempted else ".")
            )
        elif st.fsm_state.upper() == "EMERGENCY_STOPPED":
            msg = (
                "Le bras reste en EMERGENCY_STOPPED après le reset logiciel : "
                "vérifiez le bouton d'arrêt d'urgence physique ou redémarrez le contrôleur du bras."
            )
        elif is_idle and not eef_fault_ok:
            msg = (
                f"Bras en IDLE, mais la pince reste en défaut moteur (code {st.gripper_error})"
                + (" (clear_eef_motor_err non supporté/échoué)" if eef_clear_failed else "")
                + " : vérifiez la pince ou redémarrez le contrôleur."
            )
        elif is_idle and not eef_idle_ok:
            msg = (
                f"Bras en IDLE, mais la pince n'a pas pu repasser en IDLE (mode actuel : {st.eef_mode}) : "
                "vérifiez la pince ou redémarrez le contrôleur."
            )
        else:
            msg = (
                f"Impossible de repasser le bras en IDLE (état actuel : FSM={st.fsm_state}, "
                f"contrôleur={st.controller_state}). Un autre client détient peut-être le bail "
                "ou un redémarrage physique du bras est nécessaire."
            )
        return {
            "ok": overall_ok,
            "switched_to_idle": switched or is_idle,
            "eef_idle": eef_idle_ok,
            "eef_error": st.gripper_error,
            "preempted": preempted,
            "needs_physical_reboot": not overall_ok,
            "fsm_state": st.fsm_state,
            "controller_state": st.controller_state,
            "message": msg,
        }
