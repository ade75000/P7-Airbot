from __future__ import annotations

import math
import threading
import time
import uuid
from typing import Optional

import grpc

from .._internal._utils import requires_control, retry_rpc
from ..exceptions import ClientNameConflictError, UnsupportedOperationError
from ..models import (
    _EEF_LINEAR_MM_TO_M,
    ARM_JOINT_DEFAULT_EFFORTS,
    ARM_JOINT_EFFORT_LIMITS,
    ArmFirmwareInfo,
    ArmJointState,
    ArmMotorState,
    CartesianMoveOptions,
    CartesianPose,
    CartesianWaypointsMoveOptions,
    Controller,
    EEFJointState,
    EEFMotorState,
    EEFMoveOptions,
    EEFControlMode,
    ImuState,
    JointMoveOptions,
    JointWaypointsMoveOptions,
    ServiceState,
)
from .grpc_base import GrpcBaseBackend
from .grpc_servo_stream import GrpcServoCommandStream

from .._internal.airbot_proto import fsm_service_v2_pb2 as pb
from .._internal.airbot_proto import fsm_service_v2_pb2_grpc as pb_grpc

_MAX_SERVO_JOINT_VEL = 2.5 * math.pi - 1e-4  # rad/s
# _FIXED_SERVO_SCALE = 0.5
_DEFAULT_SERVO_CARTESIAN_SCALE = 0.5
_MIN_SERVO_SCALE = 0.0
_MAX_SERVO_SCALE = 1.0
_SWITCH_FROM_IDLE_DELAY_S = 0.5
_SWITCH_DEFAULT_DELAY_S = 0.2


class GrpcRouteBackend(GrpcBaseBackend):
    """gRPC backend mapping to the FsmRouteService (fsm_service_v2 proto)."""

    _DEFAULT_RPC_TIMEOUT_S = 3.0
    _STATUS_RPC_TIMEOUT_S = 0.5
    _CONTROL_RPC_TIMEOUT_S = 1.0
    _RENEW_RPC_TIMEOUT_S = 0.5
    _MIN_RPC_TIMEOUT_MS = 50

    def __init__(self, *args, **kwargs):
        # Keep gRPC polling independent from the CORA/DDS backend defaults.
        self._service_probe_period_s = 1.0
        self._service_state_poll_period_s = 0.2
        self._service_probe_backoff_max_s = 5.0
        self._service_state_backoff_max_s = 5.0
        self._service_state_cache_ttl_s = 0.5
        self._service_state_can_recover_service = True
        self._lease_renew_retry_base_s = 0.2
        self._lease_renew_retry_max_s = 1.0

        self._servo_linear_scale_limit = _DEFAULT_SERVO_CARTESIAN_SCALE
        self._servo_rotational_scale_limit = _DEFAULT_SERVO_CARTESIAN_SCALE
        self._servo_stream_create_lock = threading.Lock()
        self._servo_stream_lock = threading.Lock()
        self._servo_stream: GrpcServoCommandStream | None = None
        super().__init__(*args, **kwargs)

    def _create_stub(self, channel):
        return pb_grpc.FsmRouteServiceStub(channel)

    def _timeout_seconds(
        self, timeout_ms: int | None = None, *, default_s: float | None = None
    ) -> float:
        if timeout_ms is None:
            return self._DEFAULT_RPC_TIMEOUT_S if default_s is None else default_s
        if timeout_ms <= 0:
            raise ValueError("timeout_ms must be positive")
        return max(timeout_ms, self._MIN_RPC_TIMEOUT_MS) / 1000.0

    @retry_rpc
    def _call_unary(self, method: str, request, *, timeout_s: float | None = None):
        return getattr(self._stub, method)(
            request,
            metadata=self._md,
            timeout=self._timeout_seconds(default_s=timeout_s),
        )

    def _build_acquire_control_request(self, lease_ms: int, preempt: bool):
        return pb.AcquireControlRequest(
            client_id=self._client_id,
            lease_ms=lease_ms,
            source_name=self._source_name,
            preempt=preempt,
            client_instance_id=self._client_instance_id,
            client_session_id=self._client_session_id or "",
        )

    def _build_renew_control_request(self, lease_id: int, lease_ms: int):
        return pb.RenewControlRequest(
            client_id=self._client_id,
            lease_id=lease_id,
            lease_ms=lease_ms,
            source_name=self._source_name,
            client_instance_id=self._client_instance_id,
            client_session_id=self._client_session_id or "",
        )

    def _build_release_control_request(self, lease_id: int):
        return pb.ReleaseControlRequest(
            client_id=self._client_id,
            lease_id=lease_id,
            source_name=self._source_name,
            client_instance_id=self._client_instance_id,
            client_session_id=self._client_session_id or "",
        )

    def _register_control_client_v2(self):
        request = pb.RegisterControlClientRequest(
            source_name=self._source_name,
            client_id=self._client_id,
            client_instance_id=self._client_instance_id,
            route_name="grpc_route",
        )
        try:
            return self._call_unary(
                "RegisterControlClient",
                request,
                timeout_s=self._CONTROL_RPC_TIMEOUT_S,
            )
        except grpc.RpcError as error:
            if error.code() == grpc.StatusCode.UNIMPLEMENTED:
                raise UnsupportedOperationError(
                    "server does not implement registered control clients"
                ) from error
            if error.code() == grpc.StatusCode.ALREADY_EXISTS:
                raise ClientNameConflictError(
                    f"client_name {self._client_id!r} is already registered"
                ) from error
            raise

    def _heartbeat_control_client_v2(self):
        return self._call_unary(
            "HeartbeatControlClient",
            pb.HeartbeatControlClientRequest(
                client_session_id=self._client_session_id or "",
                client_id=self._client_id,
                client_instance_id=self._client_instance_id,
            ),
            timeout_s=self._RENEW_RPC_TIMEOUT_S,
        )

    def _unregister_control_client_v2(self) -> None:
        self._call_unary(
            "UnregisterControlClient",
            pb.UnregisterControlClientRequest(
                client_session_id=self._client_session_id or "",
                client_id=self._client_id,
                client_instance_id=self._client_instance_id,
            ),
            timeout_s=self._CONTROL_RPC_TIMEOUT_S,
        )

    def _handover_to_previous_v2(self, lease_id: int):
        return self._call_unary(
            "HandoverToPrevious",
            pb.HandoverToPreviousRequest(
                client_session_id=self._client_session_id or "",
                client_id=self._client_id,
                lease_id=lease_id,
                source_name=self._source_name,
                client_instance_id=self._client_instance_id,
            ),
            timeout_s=self._CONTROL_RPC_TIMEOUT_S,
        )

    def _on_lease_lost(self) -> None:
        self._stop_servo_stream()

    def _rpc_acquire_control(self, req):
        return self._call_unary(
            "AcquireControl", req, timeout_s=self._CONTROL_RPC_TIMEOUT_S
        )

    def _rpc_renew_control(self, req):
        return self._call_unary(
            "RenewControl", req, timeout_s=self._RENEW_RPC_TIMEOUT_S
        )

    def _rpc_release_control(self, req):
        return self._call_unary(
            "ReleaseControl", req, timeout_s=self._CONTROL_RPC_TIMEOUT_S
        )

    def _rpc_probe_service_running(self) -> bool:
        reply = self._call_unary(
            "Ping",
            pb.PingRequest(client_id=self._client_id, message="ping"),
            timeout_s=self._STATUS_RPC_TIMEOUT_S,
        )
        return bool(reply.ok)

    def _sync_runtime_eef_dof(self) -> bool:
        try:
            rt = self._call_unary("GetRuntimeInfo", pb.Empty())
        except grpc.RpcError as e:
            self._logger.exception(f"gRPC error: {e.code()} - {e.details()}")
            return False

        if not rt.success:
            self._logger.error(
                f"[CLIENT] GetRuntimeInfo failed while resolving eef_dof: {rt.message}"
            )
            return False

        self._eef_dof = max(int(getattr(rt, "eef_dof", 0)), 0)
        return True

    def _resolve_v2_eef_dof(self) -> int:
        if self._eef_dof <= 0:
            self._sync_runtime_eef_dof()
        return self._eef_dof

    def _require_v2_eef_vector(
        self,
        values: list[float],
        field_name: str,
        eef_dof: int,
    ) -> list[float] | None:
        if len(values) != eef_dof:
            self._logger.error(
                f"[CLIENT] {field_name} length must match runtime eef_dof={eef_dof}; "
                f"got {len(values)}"
            )
            return None
        return [float(x) for x in values]

    def _rpc_fetch_service_state(self) -> ServiceState:
        fsm = self._call_unary(
            "GetFsmStatus", pb.Empty(), timeout_s=self._STATUS_RPC_TIMEOUT_S
        )
        ctrl = self._call_unary(
            "GetControllerState", pb.Empty(), timeout_s=self._STATUS_RPC_TIMEOUT_S
        )
        return ServiceState(
            service_state=True,
            fsm_state=self._fsm_state_to_str(fsm.state),
            controller_state=getattr(ctrl, "active_arm_controller_name", "UNKNOWN"),
            valid=True,
        )

    def _get_firmware_info_once(self) -> ArmFirmwareInfo | None:
        try:
            rt = self._call_unary("GetRuntimeInfo", pb.Empty())
            if not rt.success:
                return None

            arm_dof = max(int(getattr(rt, "arm_dof", self._arm_dof)), 0)
            eef_dof = max(int(getattr(rt, "eef_dof", 0)), 0)
            self._eef_dof = eef_dof

            arm_sn_list = list(getattr(rt, "arm_sn", []))
            sn_list = list(getattr(rt, "sn", []))
            firmware_versions = list(getattr(rt, "firmware_versions", []))
            types = list(getattr(rt, "types", []))

            def _first_or_empty(values: list[str]) -> str:
                return values[0] if values else ""

            def _get_or_empty(values: list[str], index: int) -> str:
                return values[index] if 0 <= index < len(values) else ""

            def _slice_safe(values: list[str], start: int, end: int) -> list[str]:
                if start >= len(values):
                    return []
                return values[start : min(end, len(values))]

            base_board_index = 0
            motor_fw_start = 1
            motor_fw_end = 1 + arm_dof
            end_board_index = 1 + arm_dof
            eef_slot_index = 2 + arm_dof if eef_dof > 0 else -1

            motor_type_start = 1
            motor_type_end = 1 + arm_dof
            arm_type_index = 1 + arm_dof
            eef_type_index = 2 + arm_dof if eef_dof > 0 else -1

            arm_motor_types = _slice_safe(types, motor_type_start, motor_type_end)
            arm_fw_versions = _slice_safe(
                firmware_versions, motor_fw_start, motor_fw_end
            )

            arm_type = _get_or_empty(types, arm_type_index)

            eef_type = str(getattr(rt, "end_effector_type", "")) or (
                _get_or_empty(types, eef_type_index) if eef_type_index >= 0 else ""
            )
            if eef_type == "none":
                eef_type = ""

            eef_fw = (
                _get_or_empty(firmware_versions, eef_slot_index)
                if eef_slot_index >= 0
                else ""
            )

            return ArmFirmwareInfo(
                arm_sn=_first_or_empty(arm_sn_list),
                base_board_sn=_get_or_empty(sn_list, base_board_index),
                end_board_sn=_get_or_empty(sn_list, end_board_index),
                arm_firmware_version=arm_fw_versions,
                arm_motor_type=arm_motor_types,
                eef_type=eef_type,
                eef_firmware_version=eef_fw,
                end_board_firmware_version=_get_or_empty(
                    firmware_versions, end_board_index
                ),
            )
        except grpc.RpcError:
            return None

    def _new_request_id(self, prefix: str) -> str:
        return f"{prefix}-{uuid.uuid4().hex}"

    def _stop_servo_stream(self) -> None:
        with self._servo_stream_create_lock:
            with self._servo_stream_lock:
                stream = self._servo_stream
                self._servo_stream = None
        if stream is not None:
            stream.close()

    def _ensure_servo_stream(
        self,
        mode: int,
        timeout_ms: int,
    ) -> GrpcServoCommandStream | None:
        with self._servo_stream_create_lock:
            return self._ensure_servo_stream_serialized(mode, timeout_ms)

    def _ensure_servo_stream_serialized(
        self,
        mode: int,
        timeout_ms: int,
    ) -> GrpcServoCommandStream | None:
        timeout_s = self._timeout_seconds(timeout_ms)
        with self._lease_mu:
            lease_id = int(self._lease_id or 0)
        if lease_id == 0:
            self._logger.error("[CLIENT] Cannot open servo stream without a lease")
            return None

        with self._servo_stream_lock:
            stream = self._servo_stream
            if (
                stream is not None
                and stream.mode == mode
                and stream.lease_id == lease_id
                and stream.is_healthy()
            ):
                return stream
            self._servo_stream = None

        if stream is not None:
            error = stream.error
            stream.close()
            if error:
                self._logger.warning(f"[CLIENT] Reopening servo stream: {error}")

        try:
            fsm = self._call_unary(
                "GetFsmStatus", pb.Empty(), timeout_s=self._STATUS_RPC_TIMEOUT_S
            )
        except grpc.RpcError as error:
            self._logger.exception(
                f"[CLIENT] GetFsmStatus failed before servo stream open: "
                f"{error.code()} - {error.details()}"
            )
            return None

        if int(fsm.state) != int(pb.FSM_STATE_SERVO_CONTROL):
            self._logger.error(
                "[CLIENT] Cannot open servo stream outside SERVO_CONTROL"
            )
            return None
        session_id = str(fsm.active_request_id)
        if not session_id:
            self._logger.error("[CLIENT] Active servo session_id is empty")
            return None

        try:
            new_stream = GrpcServoCommandStream(
                stub=self._stub,
                metadata=self._md,
                client_id=self._client_id,
                lease_id=lease_id,
                session_id=session_id,
                mode=mode,
                open_timeout_s=max(timeout_s, 1.0),
            )
        except (grpc.RpcError, RuntimeError, TimeoutError) as error:
            self._logger.error(f"[CLIENT] Failed to open servo command stream: {error}")
            return None

        with self._servo_stream_lock:
            current_stream = self._servo_stream
            self._servo_stream = new_stream
        if current_stream is not None:
            current_stream.close()
        return new_stream

    def release_control(self) -> None:
        self._stop_servo_stream()
        super().release_control()

    def _close_transport(self) -> None:
        self._stop_servo_stream()
        super()._close_transport()

    @staticmethod
    def _servo_joint_vel_scale(velocities: list[float]) -> float:
        if not velocities:
            return 0.0

        avg_abs_vel = sum(abs(vel) for vel in velocities) / len(velocities)
        clamped_vel = max(0.0, min(avg_abs_vel, _MAX_SERVO_JOINT_VEL))
        return clamped_vel / _MAX_SERVO_JOINT_VEL

    @staticmethod
    def _validate_servo_scale_limit(value: float, name: str) -> float:
        scale = float(value)
        if not math.isfinite(scale):
            raise ValueError(f"{name} must be finite")
        if scale < _MIN_SERVO_SCALE or scale > _MAX_SERVO_SCALE:
            raise ValueError(
                f"{name} must be between {_MIN_SERVO_SCALE} and {_MAX_SERVO_SCALE}"
            )
        return scale

    def _default_arm_efforts(self) -> list[float]:
        if self._arm_dof <= len(ARM_JOINT_DEFAULT_EFFORTS):
            return list(ARM_JOINT_DEFAULT_EFFORTS[: self._arm_dof])
        return [ARM_JOINT_DEFAULT_EFFORTS[-1]] * self._arm_dof

    def _arm_efforts_or_default(
        self,
        efforts: list[float],
        context: str,
    ) -> list[float] | None:
        if len(efforts) != self._arm_dof:
            return self._default_arm_efforts()

        if self._arm_dof > len(ARM_JOINT_EFFORT_LIMITS):
            self._logger.error(
                "[CLIENT] Arm effort limits do not match arm_dof: "
                f"limits={len(ARM_JOINT_EFFORT_LIMITS)}, arm_dof={self._arm_dof}"
            )
            return None

        checked: list[float] = []
        effort_limits = ARM_JOINT_EFFORT_LIMITS[: self._arm_dof]
        for idx, (value, (min_v, max_v)) in enumerate(zip(efforts, effort_limits)):
            effort = float(value)
            if not math.isfinite(effort):
                self._logger.error(
                    f"[CLIENT] {context} joint[{idx}] is not finite: {value!r}"
                )
                return None

            if effort < min_v or effort > max_v:
                self._logger.error(
                    "[CLIENT] "
                    f"{context} joint[{idx}]={effort:.6f} exceeds effort limit "
                    f"[{min_v:.6f}, {max_v:.6f}]"
                )
                return None

            checked.append(effort)

        return checked

    def _update_servo_scale(
        self,
        linear: float | None = None,
        rotational: float | None = None,
        velocities: list[float] | None = None,
    ) -> bool:
        linear_scale = (
            self._servo_linear_scale_limit if linear is None else float(linear)
        )
        rotational_scale = (
            self._servo_rotational_scale_limit
            if rotational is None
            else float(rotational)
        )
        velocity_limits = (
            list(self._arm_motor_speed) if velocities is None else velocities
        )
        joint_scale = self._servo_joint_vel_scale(velocity_limits)

        req = pb.ServoUpdateScaleRequest(
            request_id=self._new_request_id("servo-scale"),
            client_id=self._client_id,
            lease_id=int(self._lease_id or 0),
            scale=[
                linear_scale,
                rotational_scale,
                joint_scale,
            ],
        )
        try:
            rep = self._call_unary("CallServoUpdateScale", req)
        except grpc.RpcError as e:
            self._logger.exception(
                "[CLIENT]", "gRPC error:", e.code(), "-", e.details()
            )
            return False

        if not rep.accepted:
            self._logger.error("[CLIENT] CallServoUpdateScale failed:", rep.message)
            return False

        self._logger.info(f"[CLIENT] Updated servo scale to: {req.scale}")
        return True

    @requires_control(auto_acquire=True, return_on_fail=False)
    def set_servo_cartesian_scale_limit(
        self,
        linear: float,
        rotational: float,
    ) -> bool:
        try:
            linear_scale = self._validate_servo_scale_limit(linear, "linear")
            rotational_scale = self._validate_servo_scale_limit(
                rotational,
                "rotational",
            )
        except (TypeError, ValueError) as e:
            self._logger.error(f"[CLIENT] Invalid servo cartesian scale limit: {e}")
            return False

        if not self._update_servo_scale(
            linear=linear_scale,
            rotational=rotational_scale,
        ):
            return False

        self._servo_linear_scale_limit = linear_scale
        self._servo_rotational_scale_limit = rotational_scale
        return True

    def set_arm_speed(self, arm_speed: list[float]) -> bool:
        validated = self._validate_arm_speed(arm_speed)
        if validated is None:
            return False

        # if (
        #     self._current_controller != Controller.servo_control
        #     or self._lease_id is None
        # ):
        #     return True

        if not self._update_servo_scale(velocities=validated):
            return False

        self._commit_arm_speed(validated)
        return True

    def _fsm_state_to_str(self, state_value: int) -> str:
        mapping: dict[int, str] = {
            int(pb.FSM_STATE_UNKNOWN): "UNKNOWN",
            int(pb.FSM_STATE_IDLE): "IDLE",
            int(pb.FSM_STATE_PLANNING_CONTROL): "PLANNING_CONTROL",
            int(pb.FSM_STATE_GRAVITY_COMPENSATION): "GRAVITY_COMPENSATION",
            int(pb.FSM_STATE_SERVO_CONTROL): "SERVO_CONTROL",
            int(pb.FSM_STATE_POSITION_CONTROL): "POSITION_CONTROL",
            int(pb.FSM_STATE_FORCE_CONTROL): "FORCE_CONTROL",
            int(pb.FSM_STATE_IN_COLLISION): "IN_COLLISION",
            int(pb.FSM_STATE_EMERGENCY_STOPPED): "EMERGENCY_STOPPED",
            int(pb.FSM_STATE_UNKNOWN_ERROR): "UNKNOWN_ERROR",
        }
        state_value_int = int(state_value)
        return mapping.get(state_value_int, f"UNKNOWN({state_value_int})")

    def _switchable_fsm_state_from_controller(self, controller: Controller):
        mapping = {
            Controller.idle: pb.SWITCHABLE_FSM_IDLE,
            # Deprecated: arm direct-control/PVT mode is no longer exposed by
            # the SDK. Keep the proto value untouched; do not route clients to
            # SWITCHABLE_FSM_POSITION_CONTROL from the public arm controller API.
            # Controller.direct_control: pb.SWITCHABLE_FSM_POSITION_CONTROL,
            Controller.servo_control: pb.SWITCHABLE_FSM_SERVO_CONTROL,
            Controller.planning_control: pb.SWITCHABLE_FSM_PLANNING_CONTROL,
            Controller.mit_control: pb.SWITCHABLE_FSM_FORCE_CONTROL,
        }
        return mapping[controller]

    def _plan_type_from_motion_type(self, motion_type: str):
        mapping = {
            "ptp": pb.PLAN_TYPE_PTP,
            "lin": pb.PLAN_TYPE_LINEAR,
            "ompl": pb.PLAN_TYPE_OMPL,
        }
        try:
            return mapping[motion_type]
        except KeyError as error:
            raise ValueError(f"Unsupported motion_type: {motion_type!r}") from error

    def _joint_plan_type_from_motion_type(self, motion_type: str):
        if motion_type == "lin":
            raise ValueError(
                "Joint motion_type='lin' is not supported; use 'ptp' or 'ompl'"
            )
        return self._plan_type_from_motion_type(motion_type)

    def _ompl_planner_type(self, planner_name: str):
        mapping = {
            "rrt_connect": pb.OMPL_PLANNER_RRT_CONNECT,
            "rrt_star": pb.OMPL_PLANNER_RRT_STAR,
            "prm": pb.OMPL_PLANNER_PRM,
            "est": pb.OMPL_PLANNER_EST,
        }
        try:
            return mapping[planner_name]
        except KeyError as error:
            raise ValueError(
                f"Unsupported ompl_planner_type: {planner_name!r}"
            ) from error

    def _call_cartesian_plan(
        self, req: pb.CartesianPlanRequest, timeout_ms: int
    ) -> bool:
        try:
            rep = self._call_unary(
                "CallCartesianPlan", req, timeout_s=self._timeout_seconds(timeout_ms)
            )
        except grpc.RpcError as e:
            self._logger.exception(
                "[CLIENT]", "gRPC error:", e.code(), "-", e.details()
            )
            return False

        if not rep.success:
            self._logger.error(
                "[CLIENT] CallCartesianPlan failed: "
                f"request_id={rep.request_id}, "
                f"finished={rep.finished}, "
                f"success={rep.success}, "
                f"rpc_timeout={rep.rpc_timeout}, "
                f"state={rep.state}, "
                f"plan_ms={rep.plan_ms:.6f}, "
                f"waypoint_count={rep.waypoint_count}, "
                f"message={rep.message}"
            )
            return False

        return True

    @requires_control(auto_acquire=True, return_on_fail=False)
    def switch_controller(self, controller: Controller, timeout_ms: int = 1000) -> bool:
        rpc_timeout_s = self._timeout_seconds(timeout_ms)
        deadline = time.monotonic() + rpc_timeout_s
        previous_controller = self._current_controller
        self._stop_servo_stream()
        req = pb.SwitchControlStateRequest(
            request_id=self._new_request_id("switch"),
            client_id=self._client_id,
            lease_id=int(self._lease_id or 0),
            target=self._switchable_fsm_state_from_controller(controller),
            blocking=True,
        )

        try:
            rep = self._call_unary(
                "CallSwitchControlState",
                req,
                timeout_s=rpc_timeout_s,
            )
        except grpc.RpcError as e:
            self._logger.exception(
                "[CLIENT]", "gRPC error:", e.code(), "-", e.details()
            )
            return False

        if not rep.accepted:
            self._logger.error("[CLIENT] switch_controller failed:", rep.message)
            return False

        # The controller switch is already committed on the server at this point;
        # the settle delay below only waits out the known post-switch transient.
        # A tight timeout_ms cutting the delay short doesn't undo the switch, so
        # it must not be reported back as failure (see _current_controller).
        self._current_controller = controller
        delay_s = (
            _SWITCH_FROM_IDLE_DELAY_S
            if previous_controller == Controller.idle and controller != Controller.idle
            else _SWITCH_DEFAULT_DELAY_S
        )
        remaining_s = deadline - time.monotonic()
        settle_s = max(min(delay_s, remaining_s), 0.0)
        time.sleep(settle_s)
        if settle_s < delay_s:
            self._logger.warning(
                "[CLIENT] switch_controller settle delay cut short by timeout_ms; "
                "switch was accepted and applied regardless"
            )
        return True

    @requires_control(auto_acquire=True, return_on_fail=False)
    def enter_gravity_compensation_mode(self, timeout_ms: int = 1000) -> bool:
        rpc_timeout_s = self._timeout_seconds(timeout_ms)
        self._stop_servo_stream()
        req = pb.SwitchControlStateRequest(
            request_id=self._new_request_id("gravity"),
            client_id=self._client_id,
            lease_id=int(self._lease_id or 0),
            target=pb.SWITCHABLE_FSM_GRAVITY_COMPENSATION,
            blocking=True,
        )
        try:
            rep = self._call_unary(
                "CallSwitchControlState",
                req,
                timeout_s=rpc_timeout_s,
            )
        except grpc.RpcError as e:
            self._logger.exception(
                "[CLIENT]", "gRPC error:", e.code(), "-", e.details()
            )
            return False

        if not rep.accepted:
            self._logger.error(
                "[CLIENT] enter_gravity_compensation_mode failed:", rep.message
            )
            return False

        self._current_controller = Controller.idle
        return True

    def get_arm_joint_state(self) -> ArmJointState | None:
        try:
            reply = self._call_unary("GetJointState", pb.Empty())

            positions = list(reply.position)
            velocities = list(reply.velocity)
            efforts = list(reply.effort)

            if not (len(positions) == len(velocities) == len(efforts)):
                self._logger.error(
                    "[CLIENT] GetJointState returned mismatched field lengths: "
                    f"position={len(positions)}, "
                    f"velocity={len(velocities)}, "
                    f"effort={len(efforts)}"
                )
                return None

            if len(positions) < self._arm_dof:
                self._logger.error(
                    "[CLIENT] GetJointState returned fewer joints than arm_dof: "
                    f"count={len(positions)}, arm_dof={self._arm_dof}"
                )
                return None

            return ArmJointState(
                angles=tuple(float(x) for x in positions[: self._arm_dof]),
                velocities=tuple(float(x) for x in velocities[: self._arm_dof]),
                efforts=tuple(float(x) for x in efforts[: self._arm_dof]),
            )

        except grpc.RpcError as e:
            self._logger.exception(f"gRPC error: {e.code()} - {e.details()}")
            return None

    def get_arm_motor_state(self) -> ArmMotorState | None:
        try:
            reply = self._call_unary("GetArmMotorState", pb.Empty())

            temperatures = list(reply.temperature)
            error_codes = [int(x) for x in reply.error_code]

            if len(temperatures) != len(error_codes):
                self._logger.error(
                    "[CLIENT] GetArmMotorState returned mismatched field lengths: "
                    f"temperature={len(temperatures)}, error_code={len(error_codes)}"
                )
                return None

            if len(temperatures) == 0:
                return ArmMotorState(
                    motor_temperatures=tuple(),
                    error_ids=tuple(),
                )

            if len(temperatures) != self._arm_dof:
                self._logger.warning(
                    "[CLIENT] GetArmMotorState returned motor count different from arm_dof: "
                    f"count={len(temperatures)}, arm_dof={self._arm_dof}"
                )

            return ArmMotorState(
                motor_temperatures=tuple(float(x) for x in temperatures),
                error_ids=tuple(error_codes),
            )

        except grpc.RpcError as e:
            self._logger.exception(f"gRPC error: {e.code()} - {e.details()}")
            return None

    def get_eef_joint_state(self) -> EEFJointState | None:
        try:
            reply = self._call_unary("GetJointState", pb.Empty())

            positions = list(reply.position)
            velocities = list(reply.velocity)
            efforts = list(reply.effort)

            if not (len(positions) == len(velocities) == len(efforts)):
                self._logger.error(
                    "[CLIENT] GetJointState returned mismatched field lengths: "
                    f"position={len(positions)}, "
                    f"velocity={len(velocities)}, "
                    f"effort={len(efforts)}"
                )
                return None

            reported_arm_dof = max(int(getattr(reply, "arm_dof", 0)), 0)
            arm_dof = self._arm_dof
            eef_dof = self._eef_dof
            if eef_dof <= 0:
                eef_dof = max(0, len(positions) - arm_dof)

            if eef_dof == 0:
                self._logger.warning(
                    "[CLIENT] GetJointState did not expose end-effector joints: "
                    f"arm_dof={arm_dof}, total_joint_count={len(positions)}, "
                    f"cached_eef_dof={self._eef_dof}"
                )
                return None

            if len(positions) < arm_dof + eef_dof:
                self._logger.warning(
                    "[CLIENT] GetJointState returned fewer joints than expected for EEF parsing: "
                    f"reported_arm_dof={reported_arm_dof}, "
                    f"cached_arm_dof={self._arm_dof}, "
                    f"eef_dof={eef_dof}, "
                    f"total_joint_count={len(positions)}"
                )
                return None

            return EEFJointState(
                eef_pos=tuple(
                    float(x) * 1000 for x in positions[arm_dof : arm_dof + eef_dof]
                ),  # m to mm
                eef_vel=tuple(
                    float(x) * 1000
                    for x in velocities[arm_dof : arm_dof + eef_dof]  # m/s to mm/s
                ),
                eef_eff=tuple(float(x) for x in efforts[arm_dof : arm_dof + eef_dof]),
            )

        except grpc.RpcError as e:
            self._logger.exception(f"gRPC error: {e.code()} - {e.details()}")
            return None

    def get_eef_motor_state(self) -> EEFMotorState | None:
        try:
            reply = self._call_unary("GetEefMotorState", pb.Empty())

            temperatures = list(reply.temperature)
            error_codes = [int(x) for x in reply.error_code]

            if len(temperatures) != len(error_codes):
                self._logger.error(
                    "[CLIENT] GetEefMotorState returned mismatched field lengths: "
                    f"temperature={len(temperatures)}, error_code={len(error_codes)}"
                )
                return None

            if len(temperatures) == 0:
                return None

            return EEFMotorState(
                eef_motor_temp=tuple(float(x) for x in temperatures),
                eef_error_id=tuple(error_codes),
            )

        except grpc.RpcError as e:
            self._logger.exception(f"gRPC error: {e.code()} - {e.details()}")
            return None

    def get_imu_state(self) -> ImuState | None:
        try:
            reply = self._call_unary("GetImuState", pb.Empty())

            angular_velocity = tuple(float(x) for x in reply.angular_velocity)
            linear_acceleration = tuple(float(x) for x in reply.linear_acceleration)

            if len(angular_velocity) != len(linear_acceleration):
                self._logger.error(
                    "[CLIENT] GetImuState returned mismatched field lengths: "
                    f"angular_velocity={len(angular_velocity)}, "
                    f"linear_acceleration={len(linear_acceleration)}"
                )
                return None

            if len(angular_velocity) != 3:
                self._logger.error(
                    "[CLIENT] GetImuState returned invalid xyz layout: "
                    f"angular_velocity={len(angular_velocity)}, "
                    f"linear_acceleration={len(linear_acceleration)}"
                )
                return None

            return ImuState(
                angular_velocity=angular_velocity,
                linear_acceleration=linear_acceleration,
            )

        except grpc.RpcError as e:
            self._logger.exception(f"gRPC error: {e.code()} - {e.details()}")
            return None

    def get_end_pose(self) -> CartesianPose | None:
        try:
            reply = self._call_unary("GetCartesianPose", pb.Empty())
            if len(reply.value) != 7:
                return None
            return CartesianPose(
                position=(reply.value[0], reply.value[1], reply.value[2]),
                orientation=(
                    reply.value[3],
                    reply.value[4],
                    reply.value[5],
                    reply.value[6],
                ),
            )
        except grpc.RpcError as e:
            self._logger.exception(f"gRPC error: {e.code()} - {e.details()}")
            return None

    def set_arm_emergency_stop(self, mode: bool) -> bool:
        self._stop_servo_stream()
        # Emergency stop/reset leaves the FSM outside SERVO_CONTROL and
        # invalidates the previous servo session. Quiesce locally before the
        # RPC as well, so a timeout cannot make the SDK continue old commands.
        self._current_controller = Controller.idle
        try:
            if mode:
                rep = self._call_unary(
                    "CallEmergencyStop",
                    pb.EmergencyStopRequest(
                        request_id=self._new_request_id("estop"),
                        client_id=self._client_id,
                        reason="sdk emergency stop",
                        # Kept for wire compatibility; emergency-class commands
                        # intentionally bypass control authority.
                        lease_id=0,
                    ),
                )
            else:
                rep = self._call_unary(
                    "CallEmergencyStopReset",
                    pb.EmergencyStopResetRequest(
                        request_id=self._new_request_id("estop-reset"),
                        client_id=self._client_id,
                    ),
                )
            return bool(rep.accepted)
        except grpc.RpcError as e:
            self._logger.exception(
                "[CLIENT]", "gRPC error:", e.code(), "-", e.details()
            )
            return False

    @requires_control(auto_acquire=True, return_on_fail=False)
    def clear_error(self, retry: bool = True) -> bool:
        # FSM may run two 8-second recovery attempts, and the route keeps a
        # 20-second internal deadline. Leave transport overhead above that bound.
        _CLEAR_ERROR_TIMEOUT_S = 22.0
        try:
            request = pb.ClearErrorRequest(
                request_id=self._new_request_id("clear-error"),
                client_id=self._client_id,
            )
            # Older generated proto modules do not yet expose this optional
            # field. Leave their server-side retry behavior unchanged.
            if "disable_retry" in request.DESCRIPTOR.fields_by_name:
                request.disable_retry = not retry
            rep = self._call_unary(
                "CallClearError",
                request,
                timeout_s=_CLEAR_ERROR_TIMEOUT_S,
            )
        except grpc.RpcError as e:
            self._logger.exception(
                "[CLIENT]", "gRPC error:", e.code(), "-", e.details()
            )
            return False

        if not rep.accepted:
            self._logger.error("[CLIENT] CallClearError failed:", rep.message)
            return False

        self._current_controller = Controller.idle
        return True

    @requires_control(auto_acquire=True, return_on_fail=False)
    def return_zero(self, timeout_ms: int = 3000) -> bool:
        timeout_s = self._timeout_seconds(timeout_ms)
        deadline = time.monotonic() + timeout_s
        if not self.switch_controller(
            Controller.servo_control,
            timeout_ms=timeout_ms,
        ):
            return False

        remaining_ms = int((deadline - time.monotonic()) * 1000)
        if remaining_ms < self._MIN_RPC_TIMEOUT_MS:
            self._logger.warning("[CLIENT] return_zero timeout exhausted after switch")
            return False

        options = JointMoveOptions(
            eff=self._default_arm_efforts(),
            blocking=True,
        )
        return self.move_joint(
            [0.0] * self._arm_dof,
            options,
            timeout_ms=remaining_ms,
        )

    @requires_control(auto_acquire=True, return_on_fail=False)
    def move_joint(
        self,
        pos: list[float],
        options: JointMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        _ = self._timeout_seconds(timeout_ms)
        bounded_pos = self._normalize_arm_joint_positions(
            pos, "move_joint pos", clamp_to_limit=True
        )
        if bounded_pos is None:
            return False

        if self._current_controller == Controller.servo_control:
            current_threshold = self._arm_efforts_or_default(
                options.eff, "move_joint eff"
            )
            if current_threshold is None:
                return False

            if not options.blocking:
                stream = self._ensure_servo_stream(
                    pb.SERVO_CONTROL_MODE_JOINT,
                    timeout_ms,
                )
                if stream is None:
                    return False
                return stream.send_joint(bounded_pos, current_threshold)

            req = pb.ServoJointCommandRequest(
                request_id=self._new_request_id("servo-joint"),
                client_id=self._client_id,
                lease_id=int(self._lease_id or 0),
                arm_dof=self._arm_dof,
                pos=bounded_pos,
                timestamp_ns=time.time_ns(),  # SDK 自动分配
                blocking=options.blocking,
                current_threshold=current_threshold,
            )
            try:
                rep = self._call_unary(
                    "CallServoJointCommand",
                    req,
                    timeout_s=self._timeout_seconds(timeout_ms),
                )
                return bool(rep.accepted)
            except grpc.RpcError as e:
                self._logger.exception(
                    "[CLIENT]", "gRPC error:", e.code(), "-", e.details()
                )
                return False

        # Deprecated: arm direct-control/PVT mode is no longer exposed by the SDK.
        # if self._current_controller == Controller.direct_control:
        #     current_threshold = self._arm_efforts_or_default(
        #         options.eff, "move_joint eff"
        #     )
        #     if current_threshold is None:
        #         return False
        #
        #     req = pb.JointPositionControlRequest(
        #         request_id=self._new_request_id("joint-pos"),
        #         client_id=self._client_id,
        #         lease_id=int(self._lease_id or 0),
        #         arm_dof=self._arm_dof,
        #         joint=pos,
        #         velocity=list(self._arm_motor_speed),
        #         current_threshold=current_threshold,
        #         blocking=options.blocking,
        #     )
        #     try:
        #         rep = self._stub.CallJointPositionControl(req, metadata=self._md)
        #         return bool(rep.accepted)
        #     except grpc.RpcError as e:
        #         self._logger.exception(
        #             "[CLIENT]", "gRPC error:", e.code(), "-", e.details()
        #         )
        #         return False

        if self._current_controller == Controller.mit_control:
            torque = self._require_arm_vector(options.torque, "move_joint torque")
            kp = self._require_arm_vector(options.kp, "move_joint kp")
            kd = self._require_arm_vector(options.kd, "move_joint kd")
            if torque is None or kp is None or kd is None:
                return False

            req = pb.ForceControlRequest(
                request_id=self._new_request_id("force"),
                client_id=self._client_id,
                lease_id=int(self._lease_id or 0),
                arm_dof=self._arm_dof,
                position=bounded_pos,
                velocity=list(self._arm_motor_speed),
                torque=torque,
                kp=kp,
                kd=kd,
            )
            try:
                rep = self._call_unary(
                    "CallForceControl", req, timeout_s=self._timeout_seconds(timeout_ms)
                )
                return bool(rep.accepted)
            except grpc.RpcError as e:
                self._logger.exception(
                    "[CLIENT]", "gRPC error:", e.code(), "-", e.details()
                )
                return False

        if self._current_controller != Controller.planning_control:
            self._logger.error(
                f"[CLIENT] move_joint does not support controller "
                f"{self._current_controller!r}. Switch to servo_control, "
                "planning_control, or mit_control first."
            )
            return False

        cur = self.get_arm_joint_state()
        if cur is None:
            self._logger.error(
                "[CLIENT] Cannot plan move_joint without a current arm joint state"
            )
            return False
        if len(cur.angles) != self._arm_dof:
            self._logger.error(
                "[CLIENT] Cannot plan move_joint from an incomplete arm joint "
                f"state: count={len(cur.angles)}, arm_dof={self._arm_dof}"
            )
            return False
        current_joint = list(cur.angles)
        start_joint = self._normalize_arm_joint_positions(
            current_joint, "move_joint start_joint", clamp_to_limit=True
        )
        if start_joint is None:
            return False

        seed_start = self._normalize_optional_arm_joint_seed(
            options.has_seed_start,
            options.seed_start,
            "move_joint seed_start",
            clamp_to_limit=True,
        )
        if seed_start is None:
            return False
        seed_goal = self._normalize_optional_arm_joint_seed(
            options.has_seed_goal,
            options.seed_goal,
            "move_joint seed_goal",
            clamp_to_limit=True,
        )
        if seed_goal is None:
            return False
        current_threshold = self._arm_efforts_or_default(options.eff, "move_joint eff")
        if current_threshold is None:
            return False

        req = pb.JointPlanRequest(
            request_id=self._new_request_id("joint-plan"),
            client_id=self._client_id,
            lease_id=int(self._lease_id or 0),
            arm_dof=self._arm_dof,
            start_joint=start_joint,
            goal_joint=bounded_pos,
            type=self._joint_plan_type_from_motion_type(options.motion_type),
            use_collision=options.use_collision or options.motion_type == "ompl",
            velocity_scaling_factor=options.velocity_scaling_factor,
            acceleration_scaling_factor=options.acceleration_scaling_factor,
            sampling_time=options.sampling_time,
            max_planning_time=options.allow_planning_time,
            max_retry_attempts=options.max_retry_attempts,
            circular_joint_path_pose=[],
            circular_is_center=options.circ_is_center,
            ompl_planner_type=self._ompl_planner_type(options.ompl_planner_type),
            ompl_longest_valid_segment_fraction=options.ompl_longest_valid_segment_fraction,
            ompl_optimization_objective=options.ompl_optimization_objective,
            ompl_simplify_solutions=options.ompl_simplify_solutions,
            ompl_interpolate=options.ompl_interpolate,
            ompl_minimum_waypoint_count=options.ompl_minimum_waypoint_count,
            has_seed_start=options.has_seed_start,
            has_seed_goal=options.has_seed_goal,
            seed_start=seed_start,
            seed_goal=seed_goal,
            blocking=options.blocking,
            current_threshold=current_threshold,
        )

        try:
            rep = self._call_unary(
                "CallJointPlan", req, timeout_s=self._timeout_seconds(timeout_ms)
            )
            return bool(rep.success)
        except grpc.RpcError as e:
            self._logger.exception(
                "[CLIENT]", "gRPC error:", e.code(), "-", e.details()
            )
            return False

    @requires_control(auto_acquire=True, return_on_fail=False)
    def move_eef(
        self,
        pos: list[float],
        options: EEFMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        _ = self._timeout_seconds(timeout_ms)
        mode = getattr(self, "_current_eef_control_mode", None)

        # lazy sync once if cache is missing
        if mode is None:
            _ = self.get_eef_mode()
            mode = getattr(self, "_current_eef_control_mode", None)

        if mode is None:
            self._logger.error(
                "[CLIENT] EEF control mode is unknown. "
                "Call switch_eef_control_mode(...) before move_eef()."
            )
            return False

        if mode == EEFControlMode.idle:
            self._logger.error(
                "[CLIENT] EEF current mode is idle. "
                "Switch to EEFControlMode.csp or EEFControlMode.mit before move_eef()."
            )
            return False

        eef_dof = self._resolve_v2_eef_dof()
        if eef_dof <= 0:
            self._logger.error(
                "[CLIENT] Runtime eef_dof is 0; no EEF command can be sent."
            )
            return False

        position_mm = self._require_v2_eef_vector(pos, "pos", eef_dof)
        if position_mm is None:
            return False
        position_mm = self._clamp_eef_positions(position_mm)
        position = [value * _EEF_LINEAR_MM_TO_M for value in position_mm]
        velocity = [self._eef_motor_speed * _EEF_LINEAR_MM_TO_M] * eef_dof

        if mode == EEFControlMode.mit:
            torque = self._require_v2_eef_vector(options.torque, "torque", eef_dof)
            kp = self._require_v2_eef_vector(options.kp, "kp", eef_dof)
            kd = self._require_v2_eef_vector(options.kd, "kd", eef_dof)
            if torque is None or kp is None or kd is None:
                return False

            req = pb.EndEffectorForceControlRequest(
                request_id=self._new_request_id("eef-force"),
                client_id=self._client_id,
                lease_id=int(self._lease_id or 0),
                position=position,
                velocity=velocity,
                torque=torque,
                kp=kp,
                kd=kd,
            )
            try:
                rep = self._call_unary(
                    "CallEndEffectorForceControl",
                    req,
                    timeout_s=self._timeout_seconds(timeout_ms),
                )
                return bool(rep.accepted)
            except grpc.RpcError as e:
                self._logger.exception(
                    "[CLIENT]", "gRPC error:", e.code(), "-", e.details()
                )
                return False

        if mode == EEFControlMode.csp:
            current_threshold = self._require_v2_eef_vector(options.eff, "eff", eef_dof)
            if current_threshold is None:
                return False

            req = pb.EndEffectorPositionControlRequest(
                request_id=self._new_request_id("eef-pos"),
                client_id=self._client_id,
                lease_id=int(self._lease_id or 0),
                position=position,
                velocity=velocity,
                current_threshold=current_threshold,
                blocking=options.blocking,
            )
            try:
                rep = self._call_unary(
                    "CallEndEffectorPositionControl",
                    req,
                    timeout_s=self._timeout_seconds(timeout_ms),
                )
                return bool(rep.accepted)
            except grpc.RpcError as e:
                self._logger.exception(
                    "[CLIENT]", "gRPC error:", e.code(), "-", e.details()
                )
                return False

        self._logger.error(f"[CLIENT] Unsupported cached EEF control mode: {mode!r}")
        return False

    @requires_control(auto_acquire=True, return_on_fail=False)
    def move_end_pose(
        self,
        pos: CartesianPose,
        options: CartesianMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        _ = self._timeout_seconds(timeout_ms)
        if not self._is_pose_format(pos):
            return False

        pose = list(pos.position) + list(pos.orientation)

        if self._current_controller == Controller.servo_control:
            current_threshold = self._arm_efforts_or_default(
                options.eff, "move_end_pose eff"
            )
            if current_threshold is None:
                return False

            velocities = list(self._arm_motor_speed)
            if not options.blocking:
                stream = self._ensure_servo_stream(
                    pb.SERVO_CONTROL_MODE_CARTESIAN_POSE,
                    timeout_ms,
                )
                if stream is None:
                    return False
                return stream.send_pose(
                    pose,
                    velocities,
                    current_threshold,
                )

            req = pb.ServoPoseCommandRequest(
                request_id=self._new_request_id("servo-pose"),
                client_id=self._client_id,
                lease_id=int(self._lease_id or 0),
                pose=pose,
                velocity=velocities,
                timestamp_ns=time.time_ns(),  # SDK 自动分配
                blocking=options.blocking,
                current_threshold=current_threshold,
            )
            try:
                rep = self._call_unary(
                    "CallServoPoseCommand",
                    req,
                    timeout_s=self._timeout_seconds(timeout_ms),
                )
                return bool(rep.accepted)
            except grpc.RpcError as e:
                self._logger.exception(
                    "[CLIENT]", "gRPC error:", e.code(), "-", e.details()
                )
                return False

        # Deprecated: arm direct-control/PVT mode is no longer exposed by the SDK.
        # if self._current_controller == Controller.direct_control:
        #     current_threshold = self._arm_efforts_or_default(
        #         options.eff, "move_end_pose eff"
        #     )
        #     if current_threshold is None:
        #         return False
        #
        #     req = pb.CartesianPositionControlRequest(
        #         request_id=self._new_request_id("cart-pos"),
        #         client_id=self._client_id,
        #         lease_id=int(self._lease_id or 0),
        #         arm_dof=self._arm_dof,
        #         pose=pose,
        #         velocity=list(self._arm_motor_speed),
        #         current_threshold=current_threshold,
        #         blocking=options.blocking,
        #     )
        #     try:
        #         rep = self._stub.CallCartesianPositionControl(req, metadata=self._md)
        #         return bool(rep.accepted)
        #     except grpc.RpcError as e:
        #         self._logger.exception(
        #             "[CLIENT]", "gRPC error:", e.code(), "-", e.details()
        #         )
        #         return False

        if self._current_controller == Controller.mit_control:
            current_threshold = self._arm_efforts_or_default(
                options.eff, "move_end_pose eff"
            )
            if current_threshold is None:
                return False
            cur = self.get_end_pose()
            start_pose = (
                [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
                if cur is None
                else list(cur.position) + list(cur.orientation)
            )
            req = pb.CartesianPlanRequest(
                request_id=self._new_request_id("cart-plan-from-mit"),
                client_id=self._client_id,
                lease_id=int(self._lease_id or 0),
                arm_dof=self._arm_dof,
                start_pose=start_pose,
                goal_pose=pose,
                type=pb.PLAN_TYPE_PTP,
                use_collision=False,
                velocity_scaling_factor=0.4,
                acceleration_scaling_factor=0.3,
                sampling_time=0.01,
                max_planning_time=0.5,
                max_retry_attempts=1,
                circular_cart_path_pose=[],
                circular_use_cartesian_path=True,
                circular_is_center=False,
                ompl_planner_type=pb.OMPL_PLANNER_RRT_CONNECT,
                ompl_longest_valid_segment_fraction=0.01,
                ompl_optimization_objective="path_length",
                ompl_simplify_solutions=True,
                ompl_interpolate=True,
                ompl_minimum_waypoint_count=64,
                has_seed_start=False,
                has_seed_goal=False,
                seed_start=[],
                seed_goal=[],
                blocking=options.blocking,
                current_threshold=current_threshold,
            )
            return self._call_cartesian_plan(req, timeout_ms)

        if self._current_controller != Controller.planning_control:
            self._logger.error(
                f"[CLIENT] move_end_pose does not support controller "
                f"{self._current_controller!r}. Switch to servo_control, "
                "planning_control, or mit_control first."
            )
            return False

        cur = self.get_end_pose()
        start_pose = (
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
            if cur is None
            else list(cur.position) + list(cur.orientation)
        )

        seed_start = self._normalize_optional_arm_joint_seed(
            options.has_seed_start,
            options.seed_start,
            "move_end_pose seed_start",
            clamp_to_limit=True,
        )
        if seed_start is None:
            return False
        seed_goal = self._normalize_optional_arm_joint_seed(
            options.has_seed_goal,
            options.seed_goal,
            "move_end_pose seed_goal",
            clamp_to_limit=True,
        )
        if seed_goal is None:
            return False
        current_threshold = self._arm_efforts_or_default(
            options.eff, "move_end_pose eff"
        )
        if current_threshold is None:
            return False

        req = pb.CartesianPlanRequest(
            request_id=self._new_request_id("cart-plan"),
            client_id=self._client_id,
            lease_id=int(self._lease_id or 0),
            arm_dof=self._arm_dof,
            start_pose=start_pose,
            goal_pose=pose,
            type=self._plan_type_from_motion_type(options.motion_type),
            use_collision=options.use_collision or options.motion_type == "ompl",
            velocity_scaling_factor=options.velocity_scaling_factor,
            acceleration_scaling_factor=options.acceleration_scaling_factor,
            sampling_time=options.sampling_time,
            max_planning_time=options.allow_planning_time,
            max_retry_attempts=options.max_retry_attempts,
            circular_cart_path_pose=[],
            circular_use_cartesian_path=True,
            circular_is_center=options.circ_is_center,
            ompl_planner_type=self._ompl_planner_type(options.ompl_planner_type),
            ompl_longest_valid_segment_fraction=options.ompl_longest_valid_segment_fraction,
            ompl_optimization_objective=options.ompl_optimization_objective,
            ompl_simplify_solutions=options.ompl_simplify_solutions,
            ompl_interpolate=options.ompl_interpolate,
            ompl_minimum_waypoint_count=options.ompl_minimum_waypoint_count,
            has_seed_start=options.has_seed_start,
            has_seed_goal=options.has_seed_goal,
            seed_start=seed_start,
            seed_goal=seed_goal,
            blocking=options.blocking,
            current_threshold=current_threshold,
        )
        return self._call_cartesian_plan(req, timeout_ms)

    @requires_control(auto_acquire=True, return_on_fail=False)
    def move_end_pose_linear(
        self,
        start: CartesianPose,
        target: CartesianPose,
        options: CartesianMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        _ = self._timeout_seconds(timeout_ms)
        seed_start = self._normalize_optional_arm_joint_seed(
            options.has_seed_start,
            options.seed_start,
            "move_end_pose_linear seed_start",
            clamp_to_limit=True,
        )
        if seed_start is None:
            return False
        seed_goal = self._normalize_optional_arm_joint_seed(
            options.has_seed_goal,
            options.seed_goal,
            "move_end_pose_linear seed_goal",
            clamp_to_limit=True,
        )
        if seed_goal is None:
            return False
        current_threshold = self._arm_efforts_or_default(
            options.eff, "move_end_pose_linear eff"
        )
        if current_threshold is None:
            return False

        req = pb.CartesianPlanRequest(
            request_id=self._new_request_id("cart-linear"),
            client_id=self._client_id,
            lease_id=int(self._lease_id or 0),
            arm_dof=self._arm_dof,
            start_pose=list(start.position) + list(start.orientation),
            goal_pose=list(target.position) + list(target.orientation),
            type=pb.PLAN_TYPE_LINEAR,
            use_collision=options.use_collision,
            velocity_scaling_factor=options.velocity_scaling_factor,
            acceleration_scaling_factor=options.acceleration_scaling_factor,
            sampling_time=options.sampling_time,
            max_planning_time=options.allow_planning_time,
            max_retry_attempts=options.max_retry_attempts,
            circular_cart_path_pose=[],
            circular_use_cartesian_path=True,
            circular_is_center=False,
            ompl_planner_type=self._ompl_planner_type(options.ompl_planner_type),
            ompl_longest_valid_segment_fraction=options.ompl_longest_valid_segment_fraction,
            ompl_optimization_objective=options.ompl_optimization_objective,
            ompl_simplify_solutions=options.ompl_simplify_solutions,
            ompl_interpolate=options.ompl_interpolate,
            ompl_minimum_waypoint_count=options.ompl_minimum_waypoint_count,
            has_seed_start=options.has_seed_start,
            has_seed_goal=options.has_seed_goal,
            seed_start=seed_start,
            seed_goal=seed_goal,
            blocking=options.blocking,
            current_threshold=current_threshold,
        )
        return self._call_cartesian_plan(req, timeout_ms)

    @requires_control(auto_acquire=True, return_on_fail=False)
    def move_end_pose_circle(
        self,
        start: CartesianPose,
        path: CartesianPose,
        target: CartesianPose,
        options: CartesianMoveOptions,
        timeout_ms: int = 3000,
    ) -> bool:
        _ = self._timeout_seconds(timeout_ms)
        seed_start = self._normalize_optional_arm_joint_seed(
            options.has_seed_start,
            options.seed_start,
            "move_end_pose_circle seed_start",
            clamp_to_limit=True,
        )
        if seed_start is None:
            return False
        seed_goal = self._normalize_optional_arm_joint_seed(
            options.has_seed_goal,
            options.seed_goal,
            "move_end_pose_circle seed_goal",
            clamp_to_limit=True,
        )
        if seed_goal is None:
            return False
        current_threshold = self._arm_efforts_or_default(
            options.eff, "move_end_pose_circle eff"
        )
        if current_threshold is None:
            return False

        req = pb.CartesianPlanRequest(
            request_id=self._new_request_id("cart-circular"),
            client_id=self._client_id,
            lease_id=int(self._lease_id or 0),
            arm_dof=self._arm_dof,
            start_pose=list(start.position) + list(start.orientation),
            goal_pose=list(target.position) + list(target.orientation),
            type=pb.PLAN_TYPE_CIRCULAR,
            use_collision=options.use_collision,
            velocity_scaling_factor=options.velocity_scaling_factor,
            acceleration_scaling_factor=options.acceleration_scaling_factor,
            sampling_time=options.sampling_time,
            max_planning_time=options.allow_planning_time,
            max_retry_attempts=options.max_retry_attempts,
            circular_cart_path_pose=list(path.position) + list(path.orientation),
            circular_use_cartesian_path=True,
            circular_is_center=options.circ_is_center,
            ompl_planner_type=self._ompl_planner_type(options.ompl_planner_type),
            ompl_longest_valid_segment_fraction=options.ompl_longest_valid_segment_fraction,
            ompl_optimization_objective=options.ompl_optimization_objective,
            ompl_simplify_solutions=options.ompl_simplify_solutions,
            ompl_interpolate=options.ompl_interpolate,
            ompl_minimum_waypoint_count=options.ompl_minimum_waypoint_count,
            has_seed_start=options.has_seed_start,
            has_seed_goal=options.has_seed_goal,
            seed_start=seed_start,
            seed_goal=seed_goal,
            blocking=options.blocking,
            current_threshold=current_threshold,
        )
        return self._call_cartesian_plan(req, timeout_ms)

    @requires_control(auto_acquire=True, return_on_fail=False)
    def move_joint_waypoints(
        self,
        waypoints: list[list[float]],
        options: JointWaypointsMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        _ = self._timeout_seconds(timeout_ms)
        if len(waypoints) < 2:
            self._logger.error(
                "[CLIENT] move_joint_waypoints requires at least 2 waypoints"
            )
            return False

        bounded_waypoints: list[list[float]] = []
        for idx, wp in enumerate(waypoints):
            bounded_wp = self._normalize_arm_joint_positions(
                wp,
                f"move_joint_waypoints waypoint[{idx}]",
                clamp_to_limit=True,
            )
            if bounded_wp is None:
                return False
            bounded_waypoints.append(bounded_wp)

        seg_cnt = len(waypoints) - 1
        segments = (
            options.segments
            if len(options.segments) == seg_cnt
            else [options for _ in range(seg_cnt)]
        )

        if len(segments) != seg_cnt:
            self._logger.error(
                f"[CLIENT] segment count mismatch: expected {seg_cnt}, got {len(segments)}"
            )
            return False
        current_threshold = self._arm_efforts_or_default(
            options.eff, "move_joint_waypoints eff"
        )
        if current_threshold is None:
            return False

        flat_waypoints = [v for wp in bounded_waypoints for v in wp]

        segment_circular_joint_path_poses: list[float] = []
        segment_seed_starts: list[float] = []
        segment_seed_goals: list[float] = []

        for idx, seg in enumerate(segments):
            segment_circular_joint_path_poses.extend([0.0] * self._arm_dof)

            if seg.has_seed_start:
                seed_start = self._normalize_arm_joint_positions(
                    seg.seed_start,
                    f"move_joint_waypoints segment[{idx}].seed_start",
                    clamp_to_limit=True,
                )
                if seed_start is None:
                    return False
                segment_seed_starts.extend(seed_start)
            else:
                segment_seed_starts.extend([0.0] * self._arm_dof)

            if seg.has_seed_goal:
                seed_goal = self._normalize_arm_joint_positions(
                    seg.seed_goal,
                    f"move_joint_waypoints segment[{idx}].seed_goal",
                    clamp_to_limit=True,
                )
                if seed_goal is None:
                    return False
                segment_seed_goals.extend(seed_goal)
            else:
                segment_seed_goals.extend([0.0] * self._arm_dof)

        boundary_enable_blends = [seg.enable_blend for seg in segments[:-1]]
        boundary_blend_radii = [seg.min_blend_radius for seg in segments[:-1]]

        req = pb.JointPlanSequenceRequest(
            request_id=self._new_request_id("joint-seq"),
            client_id=self._client_id,
            lease_id=int(self._lease_id or 0),
            arm_dof=self._arm_dof,
            joint_waypoints=flat_waypoints,
            segment_types=[
                self._joint_plan_type_from_motion_type(seg.motion_type)
                for seg in segments
            ],
            segment_use_collision=[
                seg.use_collision or seg.motion_type == "ompl" for seg in segments
            ],
            segment_velocity_scaling_factors=[
                seg.velocity_scaling_factor for seg in segments
            ],
            segment_acceleration_scaling_factors=[
                seg.acceleration_scaling_factor for seg in segments
            ],
            segment_sampling_times=[seg.sampling_time for seg in segments],
            segment_max_planning_times=[seg.allow_planning_time for seg in segments],
            segment_max_retry_attempts=[seg.max_retry_attempts for seg in segments],
            segment_circular_joint_path_poses=segment_circular_joint_path_poses,
            segment_circular_is_center=[seg.circ_is_center for seg in segments],
            segment_ompl_planner_types=[
                self._ompl_planner_type(seg.ompl_planner_type) for seg in segments
            ],
            segment_ompl_longest_valid_segment_fractions=[
                seg.ompl_longest_valid_segment_fraction for seg in segments
            ],
            segment_ompl_optimization_objectives=[
                seg.ompl_optimization_objective for seg in segments
            ],
            segment_ompl_simplify_solutions=[
                seg.ompl_simplify_solutions for seg in segments
            ],
            segment_ompl_interpolate=[seg.ompl_interpolate for seg in segments],
            segment_ompl_minimum_waypoint_counts=[
                seg.ompl_minimum_waypoint_count for seg in segments
            ],
            segment_has_seed_starts=[seg.has_seed_start for seg in segments],
            segment_has_seed_goals=[seg.has_seed_goal for seg in segments],
            segment_seed_starts=segment_seed_starts,
            segment_seed_goals=segment_seed_goals,
            boundary_enable_blends=boundary_enable_blends,
            boundary_blend_radii=boundary_blend_radii,
            blocking=options.blocking,
            current_threshold=current_threshold,
        )

        try:
            rep = self._call_unary(
                "CallJointPlanSequence",
                req,
                timeout_s=self._timeout_seconds(timeout_ms),
            )

            if not rep.success:
                self._logger.error(
                    "[CLIENT] CallJointPlanSequence failed: "
                    f"request_id={rep.request_id}, "
                    f"finished={rep.finished}, "
                    f"success={rep.success}, "
                    f"rpc_timeout={rep.rpc_timeout}, "
                    f"state={rep.state}, "
                    f"plan_ms={rep.plan_ms:.6f}, "
                    f"waypoint_count={rep.waypoint_count}, "
                    f"message={rep.message}"
                )
                return False

            self._logger.info(
                "[CLIENT] CallJointPlanSequence success: "
                f"request_id={rep.request_id}, "
                f"finished={rep.finished}, "
                f"state={rep.state}, "
                f"plan_ms={rep.plan_ms:.6f}, "
                f"waypoint_count={rep.waypoint_count}, "
                f"message={rep.message}"
            )
            return True

        except grpc.RpcError as e:
            self._logger.exception(
                "[CLIENT]",
                "gRPC error:",
                e.code(),
                "-",
                e.details(),
            )
            return False

    @requires_control(auto_acquire=True, return_on_fail=False)
    def move_end_pose_waypoints(
        self,
        waypoints: list[CartesianPose],
        options: CartesianWaypointsMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        _ = self._timeout_seconds(timeout_ms)
        if len(waypoints) < 2:
            return False
        for wp in waypoints:
            if not self._is_pose_format(wp):
                return False

        seg_cnt = len(waypoints) - 1
        segments = (
            options.segments
            if len(options.segments) == seg_cnt
            else [options for _ in range(seg_cnt)]
        )
        current_threshold = self._arm_efforts_or_default(
            options.eff, "move_end_pose_waypoints eff"
        )
        if current_threshold is None:
            return False

        flat_waypoints = []
        for wp in waypoints:
            flat_waypoints.extend(list(wp.position) + list(wp.orientation))

        segment_circular_cart_path_poses: list[float] = []
        segment_seed_starts: list[float] = []
        segment_seed_goals: list[float] = []

        for idx, seg in enumerate(segments):
            segment_circular_cart_path_poses.extend([0.0] * 7)

            if seg.has_seed_start:
                seed_start = self._normalize_arm_joint_positions(
                    seg.seed_start,
                    f"move_end_pose_waypoints segment[{idx}].seed_start",
                    clamp_to_limit=True,
                )
                if seed_start is None:
                    return False
                segment_seed_starts.extend(seed_start)
            else:
                segment_seed_starts.extend([0.0] * self._arm_dof)

            if seg.has_seed_goal:
                seed_goal = self._normalize_arm_joint_positions(
                    seg.seed_goal,
                    f"move_end_pose_waypoints segment[{idx}].seed_goal",
                    clamp_to_limit=True,
                )
                if seed_goal is None:
                    return False
                segment_seed_goals.extend(seed_goal)
            else:
                segment_seed_goals.extend([0.0] * self._arm_dof)

        req = pb.CartesianPlanSequenceRequest(
            request_id=self._new_request_id("cart-seq"),
            client_id=self._client_id,
            lease_id=int(self._lease_id or 0),
            arm_dof=self._arm_dof,
            cart_waypoints=flat_waypoints,
            segment_types=[
                self._plan_type_from_motion_type(seg.motion_type) for seg in segments
            ],
            segment_use_collision=[
                seg.use_collision or seg.motion_type == "ompl" for seg in segments
            ],
            segment_velocity_scaling_factors=[
                seg.velocity_scaling_factor for seg in segments
            ],
            segment_acceleration_scaling_factors=[
                seg.acceleration_scaling_factor for seg in segments
            ],
            segment_sampling_times=[seg.sampling_time for seg in segments],
            segment_max_planning_times=[seg.allow_planning_time for seg in segments],
            segment_max_retry_attempts=[seg.max_retry_attempts for seg in segments],
            segment_circular_cart_path_poses=segment_circular_cart_path_poses,
            segment_circular_use_cartesian_paths=[True for _ in segments],
            segment_circular_is_center=[seg.circ_is_center for seg in segments],
            segment_ompl_planner_types=[
                self._ompl_planner_type(seg.ompl_planner_type) for seg in segments
            ],
            segment_ompl_longest_valid_segment_fractions=[
                seg.ompl_longest_valid_segment_fraction for seg in segments
            ],
            segment_ompl_optimization_objectives=[
                seg.ompl_optimization_objective for seg in segments
            ],
            segment_ompl_simplify_solutions=[
                seg.ompl_simplify_solutions for seg in segments
            ],
            segment_ompl_interpolate=[seg.ompl_interpolate for seg in segments],
            segment_ompl_minimum_waypoint_counts=[
                seg.ompl_minimum_waypoint_count for seg in segments
            ],
            segment_has_seed_starts=[seg.has_seed_start for seg in segments],
            segment_has_seed_goals=[seg.has_seed_goal for seg in segments],
            segment_seed_starts=segment_seed_starts,
            segment_seed_goals=segment_seed_goals,
            boundary_enable_blends=[seg.enable_blend for seg in segments[:-1]],
            boundary_blend_radii=[seg.min_blend_radius for seg in segments[:-1]],
            blocking=options.blocking,
            current_threshold=current_threshold,
        )

        try:
            rep = self._call_unary(
                "CallCartesianPlanSequence",
                req,
                timeout_s=self._timeout_seconds(timeout_ms),
            )
            if not rep.success:
                self._logger.error(
                    "[CLIENT] CallCartesianPlanSequence failed: "
                    f"request_id={rep.request_id}, "
                    f"finished={rep.finished}, "
                    f"success={rep.success}, "
                    f"rpc_timeout={rep.rpc_timeout}, "
                    f"state={rep.state}, "
                    f"plan_ms={rep.plan_ms:.6f}, "
                    f"waypoint_count={rep.waypoint_count}, "
                    f"message={rep.message}"
                )
                return False
            return True
        except grpc.RpcError as e:
            self._logger.exception(
                "[CLIENT]", "gRPC error:", e.code(), "-", e.details()
            )
            return False

    @requires_control(auto_acquire=True, return_on_fail=False)
    def clear_eef_motor_err(self) -> bool:
        raise UnsupportedOperationError(
            "clear_eef_motor_err is not exposed by the v2 route proto."
        )

    @requires_control(auto_acquire=True, return_on_fail=False)
    def clear_arm_motor_err(self, retry: bool = True) -> bool:
        return self.clear_error(retry=retry)

    def get_eef_mode(self) -> dict[str, object] | None:
        try:
            reply = self._call_unary("GetEefMode", pb.Empty())

            mode_map = {
                int(pb.EEF_CONTROL_MODE_IDLE): "idle",
                int(pb.EEF_CONTROL_MODE_MIT): "mit",
                int(pb.EEF_CONTROL_MODE_CSP): "csp",
            }

            current_mode = int(reply.current_mode)

            return {
                "has_eef": bool(reply.has_eef),
                "current_mode": current_mode,
                "current_mode_name": mode_map.get(
                    current_mode, f"unknown({current_mode})"
                ),
                "active_eef_controller_id": int(reply.active_eef_controller_id),
                "active_eef_controller_name": str(reply.active_eef_controller_name),
            }

        except grpc.RpcError as e:
            self._logger.exception(f"gRPC error: {e.code()} - {e.details()}")
            return None

    @requires_control(auto_acquire=True, return_on_fail=False)
    def switch_eef_control_mode(
        self,
        target_mode: EEFControlMode,
        timeout_ms: int = 6000,
    ) -> bool:
        _ = self._timeout_seconds(timeout_ms)
        if not isinstance(target_mode, EEFControlMode):
            self._logger.error(
                "[CLIENT] target_mode must be an EEFControlMode enum value"
            )
            return False

        mode_map = {
            EEFControlMode.idle: pb.EEF_CONTROL_MODE_IDLE,
            EEFControlMode.mit: pb.EEF_CONTROL_MODE_MIT,
            EEFControlMode.csp: pb.EEF_CONTROL_MODE_CSP,
        }

        req = pb.SwitchEefControlModeRequest(
            request_id=self._new_request_id("switch-eef"),
            client_id=self._client_id,
            lease_id=int(self._lease_id or 0),
            target=mode_map[target_mode],
            blocking=True,
        )

        try:
            rep = self._call_unary(
                "CallSwitchEefControlMode",
                req,
                timeout_s=self._timeout_seconds(timeout_ms),
            )
        except grpc.RpcError as e:
            self._logger.exception(
                "[CLIENT]", "gRPC error:", e.code(), "-", e.details()
            )
            return False

        if not rep.accepted:
            self._logger.error("[CLIENT] switch_eef_control_mode failed:", rep.message)
            return False

        # update internal cache only on success
        self._current_eef_control_mode = target_mode
        return True
