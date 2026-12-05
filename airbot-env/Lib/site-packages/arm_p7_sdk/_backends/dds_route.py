from __future__ import annotations

import math
import threading
import time
import uuid

from .._internal._utils import requires_control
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
from .cora_base import CoraBaseBackend
from .dds_route_errors import DDS_ROUTE_ERROR_ALREADY_EXISTS, DdsRouteError

# NOTE: ``cora`` / ``cora.msg.arm_msgs`` are NOT imported here. The message
# module is loaded lazily by CoraBaseBackend and exposed as ``self._arm_msgs``.
# This keeps ``import arm_p7_sdk`` free of any cora dependency.

_MAX_SERVO_JOINT_VEL = 2.5 * math.pi - 1e-4  # rad/s
_DEFAULT_SERVO_CARTESIAN_SCALE = 0.5
_MIN_SERVO_SCALE = 0.0
_MAX_SERVO_SCALE = 1.0
_SWITCH_FROM_IDLE_DELAY_S = 0.5
_SWITCH_DEFAULT_DELAY_S = 0.2
# dds_route waits up to 5 seconds for a blocking mode-switch ACK. Keep the
# client deadline slightly longer so a healthy route can return that ACK.
_DEFAULT_MODE_SWITCH_TIMEOUT_MS = 6000
_SERVO_SESSION_STREAM_WAIT_S = 0.5

# FsmDdsRouteFsmState enum order mirrors fsm_service_v2.proto.
_FSM_STATE_NAMES: dict[int, str] = {
    0: "UNKNOWN",
    1: "IDLE",
    2: "PLANNING_CONTROL",
    3: "GRAVITY_COMPENSATION",
    4: "SERVO_CONTROL",
    5: "POSITION_CONTROL",
    6: "FORCE_CONTROL",
    7: "IN_COLLISION",
    8: "EMERGENCY_STOPPED",
    9: "UNKNOWN_ERROR",
}


class DdsRouteBackend(CoraBaseBackend):
    """CORA DDS backend mapping to arm_p7's ``dds_route_node``.

    First-phase scope: a minimal usable closure (lease, status/state queries,
    joint state, controller switch, joint move, clear-error, emergency stop,
    plus low-risk pose/imu queries). The remaining motion / end-effector APIs
    are declared but report ``UnsupportedOperationError`` or a logged failure
    until later phases.
    """

    def __init__(self, *args, **kwargs):
        self._servo_linear_scale_limit = _DEFAULT_SERVO_CARTESIAN_SCALE
        self._servo_rotational_scale_limit = _DEFAULT_SERVO_CARTESIAN_SCALE
        self._servo_stream_lock = threading.Lock()
        self._servo_stream_session_id: str | None = None
        self._eef_stream_session_id: str | None = None
        self._servo_stream_last_timestamp_ns = 0
        self._servo_joint_stream_writer = None
        self._servo_pose_stream_writer = None
        self._eef_position_stream_writer = None
        self._eef_force_stream_writer = None
        self._stream_warning_last_time: dict[str, float] = {}
        self._state_stream_lock = threading.Lock()
        self._state_stream_readers: dict[str, object] = {}
        self._state_stream_cache: dict[str, object] = {}
        super().__init__(*args, **kwargs)

    def release_control(self) -> None:
        self._invalidate_servo_stream()
        super().release_control()

    def _close_transport(self) -> None:
        self._invalidate_servo_stream()
        with self._state_stream_lock:
            self._state_stream_readers.clear()
            self._state_stream_cache.clear()
        super()._close_transport()

    # ------------------------------------------------------------------
    # small helpers
    # ------------------------------------------------------------------
    @property
    def _m(self):
        # arm_msgs module, loaded lazily by CoraBaseBackend._connect_transport.
        return self._arm_msgs

    def _new_request_id(self, prefix: str) -> str:
        return f"{prefix}-{uuid.uuid4().hex}"

    def _servo_stream_topic(self, kind: str) -> str:
        return f"{self._prefix}/servo_{kind}_stream_command"

    def _warn_stream_limited(self, key: str, message: str) -> None:
        """Emit high-rate stream diagnostics at most once per second per cause."""
        now = time.monotonic()
        last = self._stream_warning_last_time.get(key, 0.0)
        if now - last >= 1.0:
            self._stream_warning_last_time[key] = now
            self._logger.warning(message)

    def _send_stream_message(self, writer, message, *, kind: str, topic: str) -> bool:
        valid = bool(getattr(writer, "is_valid", True))
        matched_readers = int(getattr(writer, "matched_readers", -1))
        if not valid or matched_readers == 0:
            self._warn_stream_limited(
                f"{kind}:endpoint",
                "[CLIENT] DDS stream endpoint not ready: "
                f"kind={kind}, topic={topic}, writer_valid={valid}, "
                f"matched_readers={matched_readers}, "
                f"session={getattr(message, 'request_id', '<none>')}, "
                f"lease_id={getattr(message, 'lease_id', 0)}",
            )
            return False
        try:
            sent = bool(writer.send(message))
        except Exception as error:
            self._warn_stream_limited(
                f"{kind}:exception",
                f"[CLIENT] DDS {kind} stream send failed: {error}",
            )
            return False
        if not sent:
            self._warn_stream_limited(
                f"{kind}:send",
                "[CLIENT] DDS stream writer rejected sample: "
                f"kind={kind}, topic={topic}, writer_valid={valid}, "
                f"matched_readers={matched_readers}, "
                f"session={getattr(message, 'request_id', '<none>')}, "
                f"lease_id={getattr(message, 'lease_id', 0)}",
            )
        return sent

    def _ensure_eef_position_stream_writer(self):
        with self._servo_stream_lock:
            if self._eef_position_stream_writer is not None:
                return self._eef_position_stream_writer
            try:
                qos = self._cora.QoS.best_effort_async()
                qos.history_depth = 1
                msg_type = self._m.FsmDdsRouteEndEffectorPositionStreamCommandRequest
                self._eef_position_stream_writer = self._cora.ChannelWriter(
                    f"{self._prefix}/eef_position_stream_command", msg_type, qos
                )
            except Exception as e:
                self._logger.warning(
                    f"[CLIENT] failed to create DDS EEF stream writer: {e}"
                )
                return None
            return self._eef_position_stream_writer

    def _ensure_eef_force_stream_writer(self):
        with self._servo_stream_lock:
            if self._eef_force_stream_writer is not None:
                return self._eef_force_stream_writer
            try:
                qos = self._cora.QoS.best_effort_async()
                qos.history_depth = 1
                msg_type = self._m.FsmDdsRouteEndEffectorForceStreamCommandRequest
                self._eef_force_stream_writer = self._cora.ChannelWriter(
                    f"{self._prefix}/eef_force_stream_command", msg_type, qos
                )
            except Exception as e:
                self._logger.warning(
                    f"[CLIENT] failed to create DDS EEF force stream writer: {e}"
                )
                return None
            return self._eef_force_stream_writer

    def _ensure_servo_stream_writer(self, kind: str):
        """Create the high-rate stream writer once, with latest-wins QoS."""
        attr = f"_servo_{kind}_stream_writer"
        with self._servo_stream_lock:
            writer = getattr(self, attr)
            if writer is not None:
                return writer
            try:
                qos = self._cora.QoS.best_effort_async()
                qos.history_depth = 1
                msg_type = getattr(
                    self._m, f"FsmDdsRouteServo{kind.capitalize()}CommandRequest"
                )
                writer = self._cora.ChannelWriter(
                    self._servo_stream_topic(kind), msg_type, qos
                )
            except Exception as e:
                self._logger.warning(
                    f"[CLIENT] failed to create DDS servo {kind} stream writer: {e}"
                )
                return None
            setattr(self, attr, writer)
            return writer

    def _invalidate_servo_stream(self) -> None:
        with self._servo_stream_lock:
            self._servo_stream_session_id = None
            self._eef_stream_session_id = None
            self._servo_stream_last_timestamp_ns = 0
            self._servo_joint_stream_writer = None
            self._servo_pose_stream_writer = None
            self._eef_position_stream_writer = None
            self._eef_force_stream_writer = None

    def _next_servo_stream_timestamp_ns(self) -> tuple[str | None, int]:
        with self._servo_stream_lock:
            session_id = self._servo_stream_session_id
            timestamp_ns = max(time.time_ns(), self._servo_stream_last_timestamp_ns + 1)
            self._servo_stream_last_timestamp_ns = timestamp_ns
            return session_id, timestamp_ns

    def _servo_stream_session_matches_fsm(self) -> bool:
        """Reject a stale local session before publishing another command."""
        with self._servo_stream_lock:
            session_id = self._servo_stream_session_id
        if not session_id:
            return False

        fsm = self._state_stream_latest("fsm")
        if fsm is None:
            # Preserve startup behavior until the best-effort state stream has
            # produced its first sample; dds_route remains the final guard.
            return True

        servo_state = int(getattr(self._m, "FSM_STATE_SERVO_CONTROL", 4))
        fsm_state = int(getattr(fsm, "state", -1))
        active_request_id = str(getattr(fsm, "active_request_id", ""))
        if fsm_state == servo_state and active_request_id == session_id:
            return True

        self._current_controller = Controller.idle
        self._invalidate_servo_stream()
        self._warn_stream_limited(
            "servo_session:fsm",
            "[CLIENT] invalidated stale DDS servo session after FSM state "
            f"change: session={session_id}, fsm_state={fsm_state}, "
            f"active_request_id={active_request_id or '<empty>'}",
        )
        return False

    def _send_servo_joint_stream(
        self, pos: list[float], current_threshold: list[float]
    ) -> bool:
        if not self._servo_stream_session_matches_fsm():
            return False
        session_id, timestamp_ns = self._next_servo_stream_timestamp_ns()
        if not session_id:
            self._logger.warning("[CLIENT] servo stream session is not active")
            return False
        writer = self._ensure_servo_stream_writer("joint")
        if writer is None:
            return False
        msg = self._m.FsmDdsRouteServoJointCommandRequest()
        msg.request_id = session_id
        msg.client_id = self._client_id
        msg.lease_id = int(self._lease_id or 0)
        msg.arm_dof = self._arm_dof
        msg.pos = list(pos)
        msg.current_threshold = list(current_threshold)
        msg.timestamp_ns = timestamp_ns
        msg.blocking = False
        return self._send_stream_message(
            writer,
            msg,
            kind="servo_joint",
            topic=self._servo_stream_topic("joint"),
        )

    def _send_servo_pose_stream(
        self,
        pose: list[float],
        velocity: list[float],
        current_threshold: list[float],
    ) -> bool:
        if not self._servo_stream_session_matches_fsm():
            return False
        session_id, timestamp_ns = self._next_servo_stream_timestamp_ns()
        if not session_id:
            self._logger.warning("[CLIENT] servo stream session is not active")
            return False
        writer = self._ensure_servo_stream_writer("pose")
        if writer is None:
            return False
        msg = self._m.FsmDdsRouteServoPoseCommandRequest()
        msg.request_id = session_id
        msg.client_id = self._client_id
        msg.lease_id = int(self._lease_id or 0)
        msg.pose = list(pose)
        msg.velocity = list(velocity)
        msg.current_threshold = list(current_threshold)
        msg.timestamp_ns = timestamp_ns
        msg.blocking = False
        return self._send_stream_message(
            writer,
            msg,
            kind="servo_pose",
            topic=self._servo_stream_topic("pose"),
        )

    def _send_eef_position_stream(
        self,
        position: list[float],
        velocity: list[float],
        current_threshold: list[float],
    ) -> bool:
        with self._servo_stream_lock:
            session_id = self._eef_stream_session_id
            if not session_id:
                session_id = self._new_request_id("eef-stream")
                self._eef_stream_session_id = session_id
            timestamp_ns = max(time.time_ns(), self._servo_stream_last_timestamp_ns + 1)
            self._servo_stream_last_timestamp_ns = timestamp_ns
        writer = self._ensure_eef_position_stream_writer()
        if writer is None:
            return False
        msg = self._m.FsmDdsRouteEndEffectorPositionStreamCommandRequest()
        msg.request_id = session_id
        msg.client_id = self._client_id
        msg.lease_id = int(self._lease_id or 0)
        msg.position = list(position)
        msg.velocity = list(velocity)
        msg.current_threshold = list(current_threshold)
        msg.timestamp_ns = timestamp_ns
        return self._send_stream_message(
            writer,
            msg,
            kind="eef_position",
            topic=f"{self._prefix}/eef_position_stream_command",
        )

    def _send_eef_force_stream(
        self,
        position: list[float],
        velocity: list[float],
        torque: list[float],
        kp: list[float],
        kd: list[float],
    ) -> bool:
        with self._servo_stream_lock:
            session_id = self._eef_stream_session_id
            if not session_id:
                session_id = self._new_request_id("eef-stream")
                self._eef_stream_session_id = session_id
            timestamp_ns = max(time.time_ns(), self._servo_stream_last_timestamp_ns + 1)
            self._servo_stream_last_timestamp_ns = timestamp_ns
        writer = self._ensure_eef_force_stream_writer()
        if writer is None:
            return False
        msg = self._m.FsmDdsRouteEndEffectorForceStreamCommandRequest()
        msg.request_id = session_id
        msg.client_id = self._client_id
        msg.lease_id = int(self._lease_id or 0)
        msg.position = list(position)
        msg.velocity = list(velocity)
        msg.torque = list(torque)
        msg.kp = list(kp)
        msg.kd = list(kd)
        msg.timestamp_ns = timestamp_ns
        return self._send_stream_message(
            writer,
            msg,
            kind="eef_force",
            topic=f"{self._prefix}/eef_force_stream_command",
        )

    def _ensure_state_stream_readers(self) -> None:
        with self._state_stream_lock:
            if self._state_stream_readers:
                return
            try:
                qos = self._cora.QoS.best_effort_async()
                qos.history_depth = 1
                specs = {
                    "fsm": ("fsm_status", "FsmDdsRouteFsmStatus"),
                    "joint": ("joint_state", "FsmDdsRouteJointState"),
                    "cartesian": ("cartesian_state", "FsmDdsRouteCartesianState"),
                    "imu": ("imu_state", "FsmDdsRouteImuState"),
                    "hardware": ("hardware_status", "FsmDdsRouteHardwareStatus"),
                    "controller": ("controller_state", "FsmDdsRouteControllerState"),
                    "arm_motor": ("arm_motor_state", "FsmDdsRouteMotorState"),
                    "eef_motor": ("eef_motor_state", "FsmDdsRouteMotorState"),
                }
                for key, (topic_suffix, type_name) in specs.items():
                    msg_type = getattr(self._m, type_name)
                    reader = self._cora.ChannelReader(
                        f"{self._prefix}/{topic_suffix}",
                        msg_type,
                        qos,
                    )
                    self._state_stream_readers[key] = reader
            except Exception as e:
                self._logger.warning(
                    f"[CLIENT] failed to create DDS state stream readers: {e}"
                )
                self._state_stream_readers.clear()

    def _state_stream_latest(self, key: str):
        self._ensure_state_stream_readers()
        reader = self._state_stream_readers.get(key)
        if reader is not None:
            try:
                msg = reader.try_receive()
                while msg is not None:
                    with self._state_stream_lock:
                        self._state_stream_cache[key] = msg.data
                    msg = reader.try_receive()
            except Exception as e:
                self._logger.debug(
                    f"[CLIENT] DDS state stream read failed ({key}): {e}"
                )
        with self._state_stream_lock:
            return self._state_stream_cache.get(key)

    def _resolve_servo_stream_session_id(self, requested_id: str) -> str:
        """Resolve the session retained by FSM after an idempotent SERVO switch."""
        deadline = time.monotonic() + _SERVO_SESSION_STREAM_WAIT_S
        servo_state = int(getattr(self._m, "FSM_STATE_SERVO_CONTROL", 4))
        retained_id = ""
        while True:
            status = self._state_stream_latest("fsm")
            if status is not None and int(getattr(status, "state", -1)) == servo_state:
                active_id = str(getattr(status, "active_request_id", ""))
                if active_id == requested_id:
                    return requested_id
                if active_id:
                    retained_id = active_id
            if time.monotonic() >= deadline:
                if retained_id:
                    return retained_id
                self._warn_stream_limited(
                    "servo_session:state",
                    "[CLIENT] DDS route FSM state stream did not expose an active "
                    f"servo session; using switch request_id={requested_id}",
                )
                return requested_id
            time.sleep(0.01)

    def _switchable_target(self, controller: Controller):
        m = self._m
        mapping = {
            Controller.idle: m.SWITCHABLE_FSM_IDLE,
            Controller.servo_control: m.SWITCHABLE_FSM_SERVO_CONTROL,
            Controller.planning_control: m.SWITCHABLE_FSM_PLANNING_CONTROL,
            Controller.mit_control: m.SWITCHABLE_FSM_FORCE_CONTROL,
        }
        return mapping[controller]

    def _plan_type_from_motion_type(self, motion_type: str):
        m = self._m
        mapping = {
            "ptp": m.PLAN_TYPE_PTP,
            "lin": m.PLAN_TYPE_LINEAR,
            "ompl": m.PLAN_TYPE_OMPL,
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
        m = self._m
        mapping = {
            "rrt_connect": m.OMPL_PLANNER_RRT_CONNECT,
            "rrt_star": m.OMPL_PLANNER_RRT_STAR,
            "prm": m.OMPL_PLANNER_PRM,
            "est": m.OMPL_PLANNER_EST,
        }
        try:
            return mapping[planner_name]
        except KeyError as error:
            raise ValueError(
                f"Unsupported ompl_planner_type: {planner_name!r}"
            ) from error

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

    def _update_servo_scale(
        self,
        linear: float | None = None,
        rotational: float | None = None,
        velocities: list[float] | None = None,
    ) -> bool:
        m = self._m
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

        req = m.FsmDdsRouteCallServoUpdateScaleRpcRequest()
        req.request.request_id = self._new_request_id("servo-scale")
        req.request.client_id = self._client_id
        req.request.lease_id = int(self._lease_id or 0)
        req.request.scale = [linear_scale, rotational_scale, joint_scale]

        try:
            rep = self._call_route(
                "call_servo_update_scale",
                m.FsmDdsRouteCallServoUpdateScaleRpcRequest,
                m.FsmDdsRouteCallServoUpdateScaleRpcResponse,
                req,
            )
        except self._TransportError as e:
            self._logger.exception(f"DDS error: {e}")
            return False

        if not bool(rep.accepted):
            self._logger.error(f"[CLIENT] CallServoUpdateScale failed: {rep.message}")
            return False

        self._logger.info(f"[CLIENT] Updated servo scale to: {list(req.request.scale)}")
        return True

    def _sync_runtime_eef_dof(self) -> bool:
        m = self._m
        try:
            rt = self._call_route(
                "get_runtime_info",
                m.FsmDdsRouteGetRuntimeInfoRpcRequest,
                m.FsmDdsRouteGetRuntimeInfoRpcResponse,
                m.FsmDdsRouteGetRuntimeInfoRpcRequest(),
            )
        except self._TransportError as e:
            self._logger.exception(f"DDS error: {e}")
            return False

        if not bool(getattr(rt, "success", False)):
            self._logger.error(
                f"[CLIENT] GetRuntimeInfo failed while resolving eef_dof: {rt.message}"
            )
            return False

        self._eef_dof = max(int(getattr(rt, "eef_dof", 0)), 0)
        return True

    def _resolve_eef_dof(self) -> int:
        if self._eef_dof <= 0:
            self._sync_runtime_eef_dof()
        return self._eef_dof

    def _require_eef_vector(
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

    # ------------------------------------------------------------------
    # lease request builders (consumed by BaseBackend lease lifecycle)
    # ------------------------------------------------------------------
    def _has_v2_authority_messages(self) -> bool:
        return all(
            hasattr(self._m, name)
            for name in (
                "FsmDdsRouteRegisterControlClientV2RpcRequest",
                "FsmDdsRouteRegisterControlClientV2RpcResponse",
                "FsmDdsRouteHeartbeatControlClientV2RpcRequest",
                "FsmDdsRouteHeartbeatControlClientV2RpcResponse",
                "FsmDdsRouteUnregisterControlClientV2RpcRequest",
                "FsmDdsRouteUnregisterControlClientV2RpcResponse",
                "FsmDdsRouteAcquireControlV2RpcRequest",
                "FsmDdsRouteAcquireControlV2RpcResponse",
                "FsmDdsRouteRenewControlV2RpcRequest",
                "FsmDdsRouteRenewControlV2RpcResponse",
                "FsmDdsRouteReleaseControlV2RpcRequest",
                "FsmDdsRouteReleaseControlV2RpcResponse",
                "FsmDdsRouteHandoverToPreviousV2RpcRequest",
                "FsmDdsRouteHandoverToPreviousV2RpcResponse",
            )
        )

    def _call_authority_v2(
        self, method: str, request_name: str, response_name: str, req
    ):
        if not self._has_v2_authority_messages():
            raise UnsupportedOperationError(
                "installed CORA Python messages do not provide DDS control authority V2"
            )

        request_type = getattr(self._m, request_name)
        response_type = getattr(self._m, response_name)
        client = self._get_rpc_client(method, request_type, response_type)
        if not self._rpc_server_is_matched(client):
            raise UnsupportedOperationError(
                "ARM DDS route does not provide registered control authority V2"
            )
        return self._call_route(method, request_type, response_type, req)

    def _register_control_client_v2(self):
        if not self._has_v2_authority_messages():
            raise UnsupportedOperationError(
                "installed CORA Python messages do not provide DDS control authority V2"
            )
        m = self._m
        req = m.FsmDdsRouteRegisterControlClientV2RpcRequest()
        req.request.source_name = self._source_name
        req.request.client_id = self._client_id
        req.request.client_instance_id = self._client_instance_id
        req.request.route_name = "dds_route"
        try:
            return self._call_authority_v2(
                "register_control_client_v2",
                "FsmDdsRouteRegisterControlClientV2RpcRequest",
                "FsmDdsRouteRegisterControlClientV2RpcResponse",
                req,
            )
        except DdsRouteError as error:
            if error.error_code == DDS_ROUTE_ERROR_ALREADY_EXISTS:
                raise ClientNameConflictError(
                    f"client_name {self._client_id!r} is already registered"
                ) from error
            raise

    def _heartbeat_control_client_v2(self):
        m = self._m
        req = m.FsmDdsRouteHeartbeatControlClientV2RpcRequest()
        req.request.client_session_id = self._client_session_id or ""
        req.request.client_id = self._client_id
        req.request.client_instance_id = self._client_instance_id
        return self._call_authority_v2(
            "heartbeat_control_client_v2",
            "FsmDdsRouteHeartbeatControlClientV2RpcRequest",
            "FsmDdsRouteHeartbeatControlClientV2RpcResponse",
            req,
        )

    def _unregister_control_client_v2(self) -> None:
        m = self._m
        req = m.FsmDdsRouteUnregisterControlClientV2RpcRequest()
        req.request.client_session_id = self._client_session_id or ""
        req.request.client_id = self._client_id
        req.request.client_instance_id = self._client_instance_id
        self._call_authority_v2(
            "unregister_control_client_v2",
            "FsmDdsRouteUnregisterControlClientV2RpcRequest",
            "FsmDdsRouteUnregisterControlClientV2RpcResponse",
            req,
        )

    def _handover_to_previous_v2(self, lease_id: int):
        m = self._m
        req = m.FsmDdsRouteHandoverToPreviousV2RpcRequest()
        req.request.source_name = self._source_name
        req.request.client_id = self._client_id
        req.request.client_instance_id = self._client_instance_id
        req.request.client_session_id = self._client_session_id or ""
        req.request.lease_id = int(lease_id)
        return self._call_authority_v2(
            "handover_to_previous_v2",
            "FsmDdsRouteHandoverToPreviousV2RpcRequest",
            "FsmDdsRouteHandoverToPreviousV2RpcResponse",
            req,
        )

    def _build_acquire_control_request(self, lease_ms: int, preempt: bool):
        if self._legacy_authority_mode:
            req = self._m.FsmDdsRouteAcquireControlRpcRequest()
            req.request.client_id = self._client_id
            req.request.lease_ms = int(lease_ms)
            return req
        req = self._m.FsmDdsRouteAcquireControlV2RpcRequest()
        req.request.source_name = self._source_name
        req.request.client_id = self._client_id
        req.request.client_instance_id = self._client_instance_id
        req.request.client_session_id = self._client_session_id or ""
        req.request.lease_ms = int(lease_ms)
        req.request.preempt = bool(preempt)
        return req

    def _build_renew_control_request(self, lease_id: int, lease_ms: int):
        if self._legacy_authority_mode:
            req = self._m.FsmDdsRouteRenewControlRpcRequest()
            req.request.client_id = self._client_id
            req.request.lease_id = int(lease_id)
            req.request.lease_ms = int(lease_ms)
            return req
        req = self._m.FsmDdsRouteRenewControlV2RpcRequest()
        req.request.source_name = self._source_name
        req.request.client_id = self._client_id
        req.request.client_instance_id = self._client_instance_id
        req.request.client_session_id = self._client_session_id or ""
        req.request.lease_id = int(lease_id)
        req.request.lease_ms = int(lease_ms)
        return req

    def _build_release_control_request(self, lease_id: int):
        if self._legacy_authority_mode:
            req = self._m.FsmDdsRouteReleaseControlRpcRequest()
            req.request.client_id = self._client_id
            req.request.lease_id = int(lease_id)
            return req
        req = self._m.FsmDdsRouteReleaseControlV2RpcRequest()
        req.request.source_name = self._source_name
        req.request.client_id = self._client_id
        req.request.client_instance_id = self._client_instance_id
        req.request.client_session_id = self._client_session_id or ""
        req.request.lease_id = int(lease_id)
        return req

    def _rpc_acquire_control(self, req):
        m = self._m
        if not self._legacy_authority_mode:
            return self._call_authority_v2(
                "acquire_control_v2",
                "FsmDdsRouteAcquireControlV2RpcRequest",
                "FsmDdsRouteAcquireControlV2RpcResponse",
                req,
            )
        return self._call_route(
            "acquire_control",
            m.FsmDdsRouteAcquireControlRpcRequest,
            m.FsmDdsRouteAcquireControlRpcResponse,
            req,
        )

    def _rpc_renew_control(self, req):
        m = self._m
        if not self._legacy_authority_mode:
            return self._call_authority_v2(
                "renew_control_v2",
                "FsmDdsRouteRenewControlV2RpcRequest",
                "FsmDdsRouteRenewControlV2RpcResponse",
                req,
            )
        return self._call_route(
            "renew_control",
            m.FsmDdsRouteRenewControlRpcRequest,
            m.FsmDdsRouteRenewControlRpcResponse,
            req,
        )

    def _rpc_release_control(self, req):
        m = self._m
        if not self._legacy_authority_mode:
            return self._call_authority_v2(
                "release_control_v2",
                "FsmDdsRouteReleaseControlV2RpcRequest",
                "FsmDdsRouteReleaseControlV2RpcResponse",
                req,
            )
        return self._call_route(
            "release_control",
            m.FsmDdsRouteReleaseControlRpcRequest,
            m.FsmDdsRouteReleaseControlRpcResponse,
            req,
        )

    # ------------------------------------------------------------------
    # service probing / state (consumed by BaseBackend monitor threads)
    # ------------------------------------------------------------------
    def _rpc_probe_service_running(self) -> bool:
        m = self._m
        req = m.FsmDdsRoutePingRpcRequest()
        req.request.client_id = self._client_id
        req.request.message = "ping"
        reply = self._call_route(
            "ping",
            m.FsmDdsRoutePingRpcRequest,
            m.FsmDdsRoutePingRpcResponse,
            req,
        )
        return bool(reply.ok)

    def _rpc_fetch_service_state(self) -> ServiceState:
        fsm = self._state_stream_latest("fsm")
        ctrl = self._state_stream_latest("controller")
        if fsm is None or ctrl is None:
            # _TransportError becomes a tuple after CORA is initialized, which
            # is suitable for ``except`` but cannot be instantiated. Raising
            # the concrete route error lets BaseBackend retry this normal
            # startup condition instead of losing the polling thread.
            raise DdsRouteError(-6, "dds route state stream not ready")
        return ServiceState(
            service_state=True,
            fsm_state=_FSM_STATE_NAMES.get(int(fsm.state), "UNKNOWN"),
            controller_state=str(
                getattr(ctrl, "active_arm_controller_name", "UNKNOWN")
            ),
            valid=True,
        )

    def _get_firmware_info_once(self) -> ArmFirmwareInfo | None:
        m = self._m
        try:
            rt = self._call_route(
                "get_runtime_info",
                m.FsmDdsRouteGetRuntimeInfoRpcRequest,
                m.FsmDdsRouteGetRuntimeInfoRpcResponse,
                m.FsmDdsRouteGetRuntimeInfoRpcRequest(),
            )
        except self._TransportError:
            return None

        if not bool(getattr(rt, "success", False)):
            return None

        arm_dof = max(int(getattr(rt, "arm_dof", self._arm_dof)), 0)
        eef_dof = max(int(getattr(rt, "eef_dof", 0)), 0)
        self._eef_dof = eef_dof

        arm_sn_list = list(getattr(rt, "arm_sn", []))
        sn_list = list(getattr(rt, "sn", []))
        firmware_versions = list(getattr(rt, "firmware_versions", []))
        types = list(getattr(rt, "types", []))

        def _first(values: list[str]) -> str:
            return values[0] if values else ""

        def _at(values: list[str], index: int) -> str:
            return values[index] if 0 <= index < len(values) else ""

        def _slice(values: list[str], start: int, end: int) -> list[str]:
            if start >= len(values):
                return []
            return values[start : min(end, len(values))]

        base_board_index = 0
        motor_fw_start = 1
        motor_fw_end = 1 + arm_dof
        end_board_index = 1 + arm_dof
        eef_slot_index = 2 + arm_dof if eef_dof > 0 else -1

        eef_type = str(getattr(rt, "end_effector_type", ""))
        if eef_type == "none":
            eef_type = ""

        return ArmFirmwareInfo(
            arm_sn=_first(arm_sn_list),
            base_board_sn=_at(sn_list, base_board_index),
            end_board_sn=_at(sn_list, end_board_index),
            arm_firmware_version=_slice(
                firmware_versions, motor_fw_start, motor_fw_end
            ),
            arm_motor_type=_slice(types, 1, 1 + arm_dof),
            eef_type=eef_type,
            eef_firmware_version=(
                _at(firmware_versions, eef_slot_index) if eef_slot_index >= 0 else ""
            ),
            end_board_firmware_version=_at(firmware_versions, end_board_index),
        )

    # ------------------------------------------------------------------
    # queries
    # ------------------------------------------------------------------
    def get_arm_joint_state(self) -> ArmJointState | None:
        reply = self._state_stream_latest("joint")
        if reply is None:
            return None

        positions = list(reply.position)
        velocities = list(reply.velocity)
        efforts = list(reply.effort)

        if not (len(positions) == len(velocities) == len(efforts)):
            self._logger.error(
                "[CLIENT] GetJointState returned mismatched field lengths: "
                f"position={len(positions)}, velocity={len(velocities)}, "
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

    def get_end_pose(self) -> CartesianPose | None:
        reply = self._state_stream_latest("cartesian")
        if reply is None:
            return None

        value = list(reply.pose)
        if len(value) != 7:
            return None
        return CartesianPose(
            position=(value[0], value[1], value[2]),
            orientation=(value[3], value[4], value[5], value[6]),
        )

    def get_imu_state(self) -> ImuState | None:
        reply = self._state_stream_latest("imu")
        if reply is None:
            return None

        angular_velocity = tuple(float(x) for x in reply.angular_velocity)
        linear_acceleration = tuple(float(x) for x in reply.linear_acceleration)
        if len(angular_velocity) != 3 or len(linear_acceleration) != 3:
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

    # ------------------------------------------------------------------
    # control / motion (minimal closure)
    # ------------------------------------------------------------------
    @requires_control(auto_acquire=True, return_on_fail=False)
    def switch_controller(self, controller: Controller, timeout_ms: int = 1000) -> bool:
        m = self._m
        previous_controller = self._current_controller
        req = m.FsmDdsRouteCallSwitchControlStateRpcRequest()
        req.request.request_id = self._new_request_id("switch")
        req.request.client_id = self._client_id
        req.request.lease_id = int(self._lease_id or 0)
        req.request.target = self._switchable_target(controller)
        req.request.blocking = True

        try:
            rep = self._call_route(
                "call_switch_control_state",
                m.FsmDdsRouteCallSwitchControlStateRpcRequest,
                m.FsmDdsRouteCallSwitchControlStateRpcResponse,
                req,
                timeout_ms=timeout_ms,
            )
        except self._TransportError as e:
            self._logger.exception(f"DDS error: {e}")
            return False

        if not bool(rep.accepted):
            self._logger.error(f"[CLIENT] switch_controller failed: {rep.message}")
            return False

        self._current_controller = controller
        if controller == Controller.servo_control:
            if previous_controller != Controller.servo_control:
                session_id = self._resolve_servo_stream_session_id(
                    req.request.request_id
                )
                with self._servo_stream_lock:
                    self._servo_stream_session_id = session_id
                    self._servo_stream_last_timestamp_ns = 0
        else:
            self._invalidate_servo_stream()
        delay_s = (
            _SWITCH_FROM_IDLE_DELAY_S
            if previous_controller == Controller.idle and controller != Controller.idle
            else _SWITCH_DEFAULT_DELAY_S
        )
        time.sleep(delay_s)
        return True

    @requires_control(auto_acquire=True, return_on_fail=False)
    def enter_gravity_compensation_mode(self, timeout_ms: int = 1000) -> bool:
        m = self._m
        req = m.FsmDdsRouteCallSwitchControlStateRpcRequest()
        req.request.request_id = self._new_request_id("gravity")
        req.request.client_id = self._client_id
        req.request.lease_id = int(self._lease_id or 0)
        req.request.target = m.SWITCHABLE_FSM_GRAVITY_COMPENSATION
        req.request.blocking = True

        try:
            rep = self._call_route(
                "call_switch_control_state",
                m.FsmDdsRouteCallSwitchControlStateRpcRequest,
                m.FsmDdsRouteCallSwitchControlStateRpcResponse,
                req,
                timeout_ms=timeout_ms,
            )
        except self._TransportError as e:
            self._logger.exception(f"DDS error: {e}")
            return False

        if not bool(rep.accepted):
            self._logger.error(
                f"[CLIENT] enter_gravity_compensation_mode failed: {rep.message}"
            )
            return False

        self._current_controller = Controller.idle
        self._invalidate_servo_stream()
        return True

    @requires_control(auto_acquire=True, return_on_fail=False)
    def move_joint(
        self,
        pos: list[float],
        options: JointMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        m = self._m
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
                return self._send_servo_joint_stream(bounded_pos, current_threshold)

            req = m.FsmDdsRouteCallServoJointCommandRpcRequest()
            req.request.request_id = self._new_request_id("servo-joint")
            req.request.client_id = self._client_id
            req.request.lease_id = int(self._lease_id or 0)
            req.request.arm_dof = self._arm_dof
            req.request.pos = list(bounded_pos)
            req.request.timestamp_ns = time.time_ns()
            req.request.blocking = options.blocking
            req.request.current_threshold = current_threshold

            try:
                rep = self._call_route(
                    "call_servo_joint_command",
                    m.FsmDdsRouteCallServoJointCommandRpcRequest,
                    m.FsmDdsRouteCallServoJointCommandRpcResponse,
                    req,
                    timeout_ms=timeout_ms,
                )
                return bool(rep.accepted)
            except self._TransportError as e:
                self._logger.exception(f"DDS error: {e}")
                return False

        if self._current_controller == Controller.mit_control:
            torque = self._require_arm_vector(options.torque, "move_joint torque")
            kp = self._require_arm_vector(options.kp, "move_joint kp")
            kd = self._require_arm_vector(options.kd, "move_joint kd")
            if torque is None or kp is None or kd is None:
                return False

            req = m.FsmDdsRouteCallForceControlRpcRequest()
            r = req.request
            r.request_id = self._new_request_id("force")
            r.client_id = self._client_id
            r.lease_id = int(self._lease_id or 0)
            r.arm_dof = self._arm_dof
            r.position = list(bounded_pos)
            r.velocity = list(self._arm_motor_speed)
            r.torque = torque
            r.kp = kp
            r.kd = kd
            try:
                rep = self._call_route(
                    "call_force_control",
                    m.FsmDdsRouteCallForceControlRpcRequest,
                    m.FsmDdsRouteCallForceControlRpcResponse,
                    req,
                    timeout_ms=timeout_ms,
                )
                return bool(rep.accepted)
            except self._TransportError as e:
                self._logger.exception(f"DDS error: {e}")
                return False

        if self._current_controller == Controller.planning_control:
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
            current_threshold = self._arm_efforts_or_default(
                options.eff, "move_joint eff"
            )
            if current_threshold is None:
                return False

            req = m.FsmDdsRouteCallJointPlanRpcRequest()
            r = req.request
            r.request_id = self._new_request_id("joint-plan")
            r.client_id = self._client_id
            r.lease_id = int(self._lease_id or 0)
            r.arm_dof = self._arm_dof
            r.start_joint = start_joint
            r.goal_joint = list(bounded_pos)
            r.type = self._joint_plan_type_from_motion_type(options.motion_type)
            r.use_collision = options.use_collision or (options.motion_type == "ompl")
            r.velocity_scaling_factor = options.velocity_scaling_factor
            r.acceleration_scaling_factor = options.acceleration_scaling_factor
            r.sampling_time = options.sampling_time
            r.max_planning_time = options.allow_planning_time
            r.max_retry_attempts = options.max_retry_attempts
            r.circular_joint_path_pose = []
            r.circular_is_center = options.circ_is_center
            r.ompl_planner_type = self._ompl_planner_type(options.ompl_planner_type)
            r.ompl_longest_valid_segment_fraction = (
                options.ompl_longest_valid_segment_fraction
            )
            r.ompl_optimization_objective = options.ompl_optimization_objective
            r.ompl_simplify_solutions = options.ompl_simplify_solutions
            r.ompl_interpolate = options.ompl_interpolate
            r.ompl_minimum_waypoint_count = options.ompl_minimum_waypoint_count
            r.has_seed_start = options.has_seed_start
            r.has_seed_goal = options.has_seed_goal
            r.seed_start = list(seed_start)
            r.seed_goal = list(seed_goal)
            r.blocking = options.blocking
            r.current_threshold = current_threshold

            try:
                rep = self._call_route(
                    "call_joint_plan",
                    m.FsmDdsRouteCallJointPlanRpcRequest,
                    m.FsmDdsRouteCallJointPlanRpcResponse,
                    req,
                    timeout_ms=timeout_ms,
                )
                return bool(rep.success)
            except self._TransportError as e:
                self._logger.exception(f"DDS error: {e}")
                return False

        self._logger.error(
            f"[CLIENT] move_joint does not support controller "
            f"{self._current_controller!r}. Switch to servo_control, "
            "planning_control, or mit_control first."
        )
        return False

    @requires_control(auto_acquire=True, return_on_fail=False)
    def clear_error(self, retry: bool = True) -> bool:
        m = self._m
        req = m.FsmDdsRouteCallClearErrorRpcRequest()
        req.request.request_id = self._new_request_id("clear-error")
        req.request.client_id = self._client_id
        # disable_retry was added to FsmDdsRouteClearErrorRequest in a later IDL revision;
        # older cora builds don't have the field and will raise AttributeError if assigned.
        if not retry and hasattr(req.request, "disable_retry"):
            req.request.disable_retry = True

        try:
            # FSM may run two 8-second recovery attempts, and the route keeps a
            # 20-second internal deadline. Leave transport overhead above that bound.
            rep = self._call_route(
                "call_clear_error",
                m.FsmDdsRouteCallClearErrorRpcRequest,
                m.FsmDdsRouteCallClearErrorRpcResponse,
                req,
                timeout_ms=22000,
            )
        except self._TransportError as e:
            self._logger.exception(f"DDS error: {e}")
            return False

        if not bool(rep.accepted):
            self._logger.error(f"[CLIENT] CallClearError failed: {rep.message}")
            return False
        self._current_controller = Controller.idle
        return True

    def set_arm_emergency_stop(self, mode: bool) -> bool:
        # Emergency stop/reset leaves the FSM outside SERVO_CONTROL and
        # invalidates the previous servo session. Quiesce locally before the
        # RPC as well, so a timeout cannot make the SDK continue old commands.
        self._current_controller = Controller.idle
        self._invalidate_servo_stream()
        m = self._m
        try:
            if mode:
                req = m.FsmDdsRouteCallEmergencyStopRpcRequest()
                req.request.request_id = self._new_request_id("estop")
                req.request.client_id = self._client_id
                req.request.reason = "sdk emergency stop"
                # Kept for wire compatibility; emergency-class commands
                # intentionally bypass control authority.
                req.request.lease_id = 0
                rep = self._call_route(
                    "call_emergency_stop",
                    m.FsmDdsRouteCallEmergencyStopRpcRequest,
                    m.FsmDdsRouteCallEmergencyStopRpcResponse,
                    req,
                )
            else:
                req = m.FsmDdsRouteCallEmergencyStopResetRpcRequest()
                req.request.request_id = self._new_request_id("estop-reset")
                req.request.client_id = self._client_id
                rep = self._call_route(
                    "call_emergency_stop_reset",
                    m.FsmDdsRouteCallEmergencyStopResetRpcRequest,
                    m.FsmDdsRouteCallEmergencyStopResetRpcResponse,
                    req,
                )
            return bool(rep.accepted)
        except self._TransportError as e:
            self._logger.exception(f"DDS error: {e}")
            return False

    @requires_control(auto_acquire=True, return_on_fail=False)
    def return_zero(self, timeout_ms: int = 3000) -> bool:
        if timeout_ms <= 0:
            raise ValueError("timeout_ms must be positive")

        deadline = time.monotonic() + timeout_ms / 1000.0
        if not self.switch_controller(
            Controller.servo_control,
            timeout_ms=timeout_ms,
        ):
            return False

        remaining_ms = int((deadline - time.monotonic()) * 1000)
        if remaining_ms <= 0:
            self._logger.warning("[CLIENT] return_zero timeout exhausted after switch")
            return False

        options = JointMoveOptions(eff=self._default_arm_efforts(), blocking=True)
        return self.move_joint(
            [0.0] * self._arm_dof,
            options,
            timeout_ms=remaining_ms,
        )

    @requires_control(auto_acquire=True, return_on_fail=False)
    def set_servo_cartesian_scale_limit(
        self,
        linear: float,
        rotational: float,
    ) -> bool:
        try:
            linear_scale = self._validate_servo_scale_limit(linear, "linear")
            rotational_scale = self._validate_servo_scale_limit(
                rotational, "rotational"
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
        if not self._update_servo_scale(velocities=validated):
            return False

        self._commit_arm_speed(validated)
        return True

    # ------------------------------------------------------------------
    # cartesian planning helper
    # ------------------------------------------------------------------
    def _fill_cartesian_plan_from_options(
        self,
        r,
        request_id_prefix: str,
        start_pose: list[float],
        goal_pose: list[float],
        options: CartesianMoveOptions,
        plan_type,
        use_collision: bool,
        circular_cart_path_pose: list[float],
        circular_is_center: bool,
        seed_start: list[float] | None = None,
        seed_goal: list[float] | None = None,
        current_threshold: list[float] | None = None,
    ) -> None:
        r.request_id = self._new_request_id(request_id_prefix)
        r.client_id = self._client_id
        r.lease_id = int(self._lease_id or 0)
        r.arm_dof = self._arm_dof
        r.start_pose = list(start_pose)
        r.goal_pose = list(goal_pose)
        r.type = plan_type
        r.use_collision = use_collision
        r.velocity_scaling_factor = options.velocity_scaling_factor
        r.acceleration_scaling_factor = options.acceleration_scaling_factor
        r.sampling_time = options.sampling_time
        r.max_planning_time = options.allow_planning_time
        r.max_retry_attempts = options.max_retry_attempts
        r.circular_cart_path_pose = list(circular_cart_path_pose)
        r.circular_use_cartesian_path = True
        r.circular_is_center = circular_is_center
        r.ompl_planner_type = self._ompl_planner_type(options.ompl_planner_type)
        r.ompl_longest_valid_segment_fraction = (
            options.ompl_longest_valid_segment_fraction
        )
        r.ompl_optimization_objective = options.ompl_optimization_objective
        r.ompl_simplify_solutions = options.ompl_simplify_solutions
        r.ompl_interpolate = options.ompl_interpolate
        r.ompl_minimum_waypoint_count = options.ompl_minimum_waypoint_count
        r.has_seed_start = options.has_seed_start
        r.has_seed_goal = options.has_seed_goal
        r.seed_start = list(options.seed_start if seed_start is None else seed_start)
        r.seed_goal = list(options.seed_goal if seed_goal is None else seed_goal)
        r.blocking = options.blocking
        r.current_threshold = list(current_threshold or [])

    def _call_cartesian_plan(self, req, timeout_ms: int) -> bool:
        m = self._m
        try:
            rep = self._call_route(
                "call_cartesian_plan",
                m.FsmDdsRouteCallCartesianPlanRpcRequest,
                m.FsmDdsRouteCallCartesianPlanRpcResponse,
                req,
                timeout_ms=timeout_ms,
            )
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
        except self._TransportError as e:
            self._logger.exception(f"DDS error: {e}")
            return False

    # ------------------------------------------------------------------
    # end-effector motion
    # ------------------------------------------------------------------
    @requires_control(auto_acquire=True, return_on_fail=False)
    def move_eef(
        self,
        pos: list[float],
        options: EEFMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        m = self._m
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

        eef_dof = self._resolve_eef_dof()
        if eef_dof <= 0:
            self._logger.error(
                "[CLIENT] Runtime eef_dof is 0; no EEF command can be sent."
            )
            return False

        position_mm = self._require_eef_vector(pos, "pos", eef_dof)
        if position_mm is None:
            return False
        position_mm = self._clamp_eef_positions(position_mm)
        position = [value * _EEF_LINEAR_MM_TO_M for value in position_mm]
        velocity = [self._eef_motor_speed * _EEF_LINEAR_MM_TO_M] * eef_dof

        if mode == EEFControlMode.mit:
            torque = self._require_eef_vector(options.torque, "torque", eef_dof)
            kp = self._require_eef_vector(options.kp, "kp", eef_dof)
            kd = self._require_eef_vector(options.kd, "kd", eef_dof)
            if torque is None or kp is None or kd is None:
                return False

            if not options.blocking:
                return self._send_eef_force_stream(position, velocity, torque, kp, kd)

            req = m.FsmDdsRouteCallEndEffectorForceControlRpcRequest()
            r = req.request
            r.request_id = self._new_request_id("eef-force")
            r.client_id = self._client_id
            r.lease_id = int(self._lease_id or 0)
            r.position = position
            r.velocity = velocity
            r.torque = torque
            r.kp = kp
            r.kd = kd
            try:
                rep = self._call_route(
                    "call_end_effector_force_control",
                    m.FsmDdsRouteCallEndEffectorForceControlRpcRequest,
                    m.FsmDdsRouteCallEndEffectorForceControlRpcResponse,
                    req,
                    timeout_ms=timeout_ms,
                )
                return bool(rep.accepted)
            except self._TransportError as e:
                self._logger.exception(f"DDS error: {e}")
                return False

        if mode == EEFControlMode.csp:
            current_threshold = self._require_eef_vector(options.eff, "eff", eef_dof)
            if current_threshold is None:
                return False

            req = m.FsmDdsRouteCallEndEffectorPositionControlRpcRequest()
            r = req.request
            r.request_id = self._new_request_id("eef-pos")
            r.client_id = self._client_id
            r.lease_id = int(self._lease_id or 0)
            r.position = position
            r.velocity = velocity
            r.current_threshold = current_threshold
            r.blocking = options.blocking
            try:
                if not options.blocking:
                    return self._send_eef_position_stream(
                        position, velocity, current_threshold
                    )
                rep = self._call_route(
                    "call_end_effector_position_control",
                    m.FsmDdsRouteCallEndEffectorPositionControlRpcRequest,
                    m.FsmDdsRouteCallEndEffectorPositionControlRpcResponse,
                    req,
                    timeout_ms=timeout_ms,
                )
                return bool(rep.accepted)
            except self._TransportError as e:
                self._logger.exception(f"DDS error: {e}")
                return False

        self._logger.error(f"[CLIENT] Unsupported cached EEF control mode: {mode!r}")
        return False

    # ------------------------------------------------------------------
    # cartesian motion
    # ------------------------------------------------------------------
    @requires_control(auto_acquire=True, return_on_fail=False)
    def move_end_pose(
        self,
        pos: CartesianPose,
        options: CartesianMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        m = self._m
        if not self._is_pose_format(pos):
            return False

        pose = list(pos.position) + list(pos.orientation)

        if self._current_controller == Controller.servo_control:
            current_threshold = self._arm_efforts_or_default(
                options.eff, "move_end_pose eff"
            )
            if current_threshold is None:
                return False

            if not options.blocking:
                return self._send_servo_pose_stream(
                    pose, list(self._arm_motor_speed), current_threshold
                )

            req = m.FsmDdsRouteCallServoPoseCommandRpcRequest()
            r = req.request
            r.request_id = self._new_request_id("servo-pose")
            r.client_id = self._client_id
            r.lease_id = int(self._lease_id or 0)
            r.pose = pose
            r.velocity = list(self._arm_motor_speed)
            r.timestamp_ns = time.time_ns()
            r.blocking = options.blocking
            r.current_threshold = current_threshold
            try:
                rep = self._call_route(
                    "call_servo_pose_command",
                    m.FsmDdsRouteCallServoPoseCommandRpcRequest,
                    m.FsmDdsRouteCallServoPoseCommandRpcResponse,
                    req,
                    timeout_ms=timeout_ms,
                )
                return bool(rep.accepted)
            except self._TransportError as e:
                self._logger.exception(f"DDS error: {e}")
                return False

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
            req = m.FsmDdsRouteCallCartesianPlanRpcRequest()
            r = req.request
            r.request_id = self._new_request_id("cart-plan-from-mit")
            r.client_id = self._client_id
            r.lease_id = int(self._lease_id or 0)
            r.arm_dof = self._arm_dof
            r.start_pose = start_pose
            r.goal_pose = pose
            r.type = m.PLAN_TYPE_PTP
            r.use_collision = False
            r.velocity_scaling_factor = 0.4
            r.acceleration_scaling_factor = 0.3
            r.sampling_time = 0.01
            r.max_planning_time = 0.5
            r.max_retry_attempts = 1
            r.circular_cart_path_pose = []
            r.circular_use_cartesian_path = True
            r.circular_is_center = False
            r.ompl_planner_type = m.OMPL_PLANNER_RRT_CONNECT
            r.ompl_longest_valid_segment_fraction = 0.01
            r.ompl_optimization_objective = "path_length"
            r.ompl_simplify_solutions = True
            r.ompl_interpolate = True
            r.ompl_minimum_waypoint_count = 64
            r.has_seed_start = False
            r.has_seed_goal = False
            r.seed_start = []
            r.seed_goal = []
            r.blocking = options.blocking
            r.current_threshold = current_threshold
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

        req = m.FsmDdsRouteCallCartesianPlanRpcRequest()
        self._fill_cartesian_plan_from_options(
            req.request,
            "cart-plan",
            start_pose,
            pose,
            options,
            self._plan_type_from_motion_type(options.motion_type),
            options.use_collision or options.motion_type == "ompl",
            [],
            options.circ_is_center,
            seed_start,
            seed_goal,
            current_threshold,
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

        req = self._m.FsmDdsRouteCallCartesianPlanRpcRequest()
        self._fill_cartesian_plan_from_options(
            req.request,
            "cart-linear",
            list(start.position) + list(start.orientation),
            list(target.position) + list(target.orientation),
            options,
            self._m.PLAN_TYPE_LINEAR,
            options.use_collision,
            [],
            False,
            seed_start,
            seed_goal,
            current_threshold,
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

        req = self._m.FsmDdsRouteCallCartesianPlanRpcRequest()
        self._fill_cartesian_plan_from_options(
            req.request,
            "cart-circular",
            list(start.position) + list(start.orientation),
            list(target.position) + list(target.orientation),
            options,
            self._m.PLAN_TYPE_CIRCULAR,
            options.use_collision,
            list(path.position) + list(path.orientation),
            options.circ_is_center,
            seed_start,
            seed_goal,
            current_threshold,
        )
        return self._call_cartesian_plan(req, timeout_ms)

    # ------------------------------------------------------------------
    # waypoint sequences
    # ------------------------------------------------------------------
    @requires_control(auto_acquire=True, return_on_fail=False)
    def move_joint_waypoints(
        self,
        waypoints: list[list[float]],
        options: JointWaypointsMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        m = self._m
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
                f"[CLIENT] segment count mismatch: expected {seg_cnt}, "
                f"got {len(segments)}"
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

        req = m.FsmDdsRouteCallJointPlanSequenceRpcRequest()
        r = req.request
        r.request_id = self._new_request_id("joint-seq")
        r.client_id = self._client_id
        r.lease_id = int(self._lease_id or 0)
        r.arm_dof = self._arm_dof
        r.joint_waypoints = flat_waypoints
        r.segment_types = [
            self._joint_plan_type_from_motion_type(seg.motion_type) for seg in segments
        ]
        r.segment_use_collision = [
            seg.use_collision or seg.motion_type == "ompl" for seg in segments
        ]
        r.segment_velocity_scaling_factors = [
            seg.velocity_scaling_factor for seg in segments
        ]
        r.segment_acceleration_scaling_factors = [
            seg.acceleration_scaling_factor for seg in segments
        ]
        r.segment_sampling_times = [seg.sampling_time for seg in segments]
        r.segment_max_planning_times = [seg.allow_planning_time for seg in segments]
        r.segment_max_retry_attempts = [seg.max_retry_attempts for seg in segments]
        r.segment_circular_joint_path_poses = segment_circular_joint_path_poses
        r.segment_circular_is_center = [seg.circ_is_center for seg in segments]
        r.segment_ompl_planner_types = [
            self._ompl_planner_type(seg.ompl_planner_type) for seg in segments
        ]
        r.segment_ompl_longest_valid_segment_fractions = [
            seg.ompl_longest_valid_segment_fraction for seg in segments
        ]
        r.segment_ompl_optimization_objectives = [
            seg.ompl_optimization_objective for seg in segments
        ]
        r.segment_ompl_simplify_solutions = [
            seg.ompl_simplify_solutions for seg in segments
        ]
        r.segment_ompl_interpolate = [seg.ompl_interpolate for seg in segments]
        r.segment_ompl_minimum_waypoint_counts = [
            seg.ompl_minimum_waypoint_count for seg in segments
        ]
        r.segment_has_seed_starts = [seg.has_seed_start for seg in segments]
        r.segment_has_seed_goals = [seg.has_seed_goal for seg in segments]
        r.segment_seed_starts = segment_seed_starts
        r.segment_seed_goals = segment_seed_goals
        r.boundary_enable_blends = [seg.enable_blend for seg in segments[:-1]]
        r.boundary_blend_radii = [seg.min_blend_radius for seg in segments[:-1]]
        r.blocking = options.blocking
        r.current_threshold = current_threshold

        try:
            rep = self._call_route(
                "call_joint_plan_sequence",
                m.FsmDdsRouteCallJointPlanSequenceRpcRequest,
                m.FsmDdsRouteCallJointPlanSequenceRpcResponse,
                req,
                timeout_ms=timeout_ms,
            )
            if not bool(rep.success):
                self._logger.error(
                    "[CLIENT] CallJointPlanSequence failed: "
                    f"request_id={rep.request_id}, finished={rep.finished}, "
                    f"success={rep.success}, rpc_timeout={rep.rpc_timeout}, "
                    f"state={rep.state}, plan_ms={rep.plan_ms:.6f}, "
                    f"waypoint_count={rep.waypoint_count}, message={rep.message}"
                )
                return False
            return True
        except self._TransportError as e:
            self._logger.exception(f"DDS error: {e}")
            return False

    @requires_control(auto_acquire=True, return_on_fail=False)
    def move_end_pose_waypoints(
        self,
        waypoints: list[CartesianPose],
        options: CartesianWaypointsMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        m = self._m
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

        flat_waypoints: list[float] = []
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

        req = m.FsmDdsRouteCallCartesianPlanSequenceRpcRequest()
        r = req.request
        r.request_id = self._new_request_id("cart-seq")
        r.client_id = self._client_id
        r.lease_id = int(self._lease_id or 0)
        r.arm_dof = self._arm_dof
        r.cart_waypoints = flat_waypoints
        r.segment_types = [
            self._plan_type_from_motion_type(seg.motion_type) for seg in segments
        ]
        r.segment_use_collision = [
            seg.use_collision or seg.motion_type == "ompl" for seg in segments
        ]
        r.segment_velocity_scaling_factors = [
            seg.velocity_scaling_factor for seg in segments
        ]
        r.segment_acceleration_scaling_factors = [
            seg.acceleration_scaling_factor for seg in segments
        ]
        r.segment_sampling_times = [seg.sampling_time for seg in segments]
        r.segment_max_planning_times = [seg.allow_planning_time for seg in segments]
        r.segment_max_retry_attempts = [seg.max_retry_attempts for seg in segments]
        r.segment_circular_cart_path_poses = segment_circular_cart_path_poses
        r.segment_circular_use_cartesian_paths = [True for _ in segments]
        r.segment_circular_is_center = [seg.circ_is_center for seg in segments]
        r.segment_ompl_planner_types = [
            self._ompl_planner_type(seg.ompl_planner_type) for seg in segments
        ]
        r.segment_ompl_longest_valid_segment_fractions = [
            seg.ompl_longest_valid_segment_fraction for seg in segments
        ]
        r.segment_ompl_optimization_objectives = [
            seg.ompl_optimization_objective for seg in segments
        ]
        r.segment_ompl_simplify_solutions = [
            seg.ompl_simplify_solutions for seg in segments
        ]
        r.segment_ompl_interpolate = [seg.ompl_interpolate for seg in segments]
        r.segment_ompl_minimum_waypoint_counts = [
            seg.ompl_minimum_waypoint_count for seg in segments
        ]
        r.segment_has_seed_starts = [seg.has_seed_start for seg in segments]
        r.segment_has_seed_goals = [seg.has_seed_goal for seg in segments]
        r.segment_seed_starts = segment_seed_starts
        r.segment_seed_goals = segment_seed_goals
        r.boundary_enable_blends = [seg.enable_blend for seg in segments[:-1]]
        r.boundary_blend_radii = [seg.min_blend_radius for seg in segments[:-1]]
        r.blocking = options.blocking
        r.current_threshold = current_threshold

        try:
            rep = self._call_route(
                "call_cartesian_plan_sequence",
                m.FsmDdsRouteCallCartesianPlanSequenceRpcRequest,
                m.FsmDdsRouteCallCartesianPlanSequenceRpcResponse,
                req,
                timeout_ms=timeout_ms,
            )
            if not bool(rep.success):
                self._logger.error(
                    "[CLIENT] CallCartesianPlanSequence failed: "
                    f"request_id={rep.request_id}, finished={rep.finished}, "
                    f"success={rep.success}, rpc_timeout={rep.rpc_timeout}, "
                    f"state={rep.state}, plan_ms={rep.plan_ms:.6f}, "
                    f"waypoint_count={rep.waypoint_count}, message={rep.message}"
                )
                return False
            return True
        except self._TransportError as e:
            self._logger.exception(f"DDS error: {e}")
            return False

    # ------------------------------------------------------------------
    # motor / eef state queries
    # ------------------------------------------------------------------
    def get_arm_motor_state(self) -> ArmMotorState | None:
        reply = self._state_stream_latest("arm_motor")
        if reply is None:
            return None

        temperatures = list(reply.temperature)
        error_codes = [int(x) for x in reply.error_code]

        if len(temperatures) != len(error_codes):
            self._logger.error(
                "[CLIENT] GetArmMotorState returned mismatched field lengths: "
                f"temperature={len(temperatures)}, error_code={len(error_codes)}"
            )
            return None

        if len(temperatures) == 0:
            return ArmMotorState(motor_temperatures=tuple(), error_ids=tuple())

        if len(temperatures) != self._arm_dof:
            self._logger.warning(
                "[CLIENT] GetArmMotorState returned motor count different from "
                f"arm_dof: count={len(temperatures)}, arm_dof={self._arm_dof}"
            )

        return ArmMotorState(
            motor_temperatures=tuple(float(x) for x in temperatures),
            error_ids=tuple(error_codes),
        )

    def get_eef_joint_state(self) -> EEFJointState | None:
        reply = self._state_stream_latest("joint")
        if reply is None:
            return None

        positions = list(reply.position)
        velocities = list(reply.velocity)
        efforts = list(reply.effort)

        if not (len(positions) == len(velocities) == len(efforts)):
            self._logger.error(
                "[CLIENT] GetJointState returned mismatched field lengths: "
                f"position={len(positions)}, velocity={len(velocities)}, "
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
                "[CLIENT] GetJointState returned fewer joints than expected for "
                f"EEF parsing: reported_arm_dof={reported_arm_dof}, "
                f"cached_arm_dof={self._arm_dof}, eef_dof={eef_dof}, "
                f"total_joint_count={len(positions)}"
            )
            return None

        return EEFJointState(
            eef_pos=tuple(
                float(x) * 1000 for x in positions[arm_dof : arm_dof + eef_dof]
            ),  # m to mm
            eef_vel=tuple(
                float(x) * 1000 for x in velocities[arm_dof : arm_dof + eef_dof]
            ),  # m/s to mm/s
            eef_eff=tuple(float(x) for x in efforts[arm_dof : arm_dof + eef_dof]),
        )

    def get_eef_motor_state(self) -> EEFMotorState | None:
        reply = self._state_stream_latest("eef_motor")
        if reply is None:
            return None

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

    def get_eef_mode(self) -> dict[str, object] | None:
        m = self._m
        try:
            reply = self._call_route(
                "get_eef_mode",
                m.FsmDdsRouteGetEefModeRpcRequest,
                m.FsmDdsRouteGetEefModeRpcResponse,
                m.FsmDdsRouteGetEefModeRpcRequest(),
            )
        except self._TransportError as e:
            self._logger.exception(f"DDS error: {e}")
            return None

        mode_map = {
            int(m.EEF_CONTROL_MODE_IDLE): "idle",
            int(m.EEF_CONTROL_MODE_MIT): "mit",
            int(m.EEF_CONTROL_MODE_CSP): "csp",
        }
        current_mode = int(reply.current_mode)

        return {
            "has_eef": bool(reply.has_eef),
            "current_mode": current_mode,
            "current_mode_name": mode_map.get(current_mode, f"unknown({current_mode})"),
            "active_eef_controller_id": int(reply.active_eef_controller_id),
            "active_eef_controller_name": str(reply.active_eef_controller_name),
        }

    @requires_control(auto_acquire=True, return_on_fail=False)
    def switch_eef_control_mode(
        self,
        target_mode: EEFControlMode,
        timeout_ms: int = _DEFAULT_MODE_SWITCH_TIMEOUT_MS,
    ) -> bool:
        m = self._m
        if not isinstance(target_mode, EEFControlMode):
            self._logger.error(
                "[CLIENT] target_mode must be an EEFControlMode enum value"
            )
            return False

        mode_map = {
            EEFControlMode.idle: m.EEF_CONTROL_MODE_IDLE,
            EEFControlMode.mit: m.EEF_CONTROL_MODE_MIT,
            EEFControlMode.csp: m.EEF_CONTROL_MODE_CSP,
        }

        req = m.FsmDdsRouteCallSwitchEefControlModeRpcRequest()
        req.request.request_id = self._new_request_id("switch-eef")
        req.request.client_id = self._client_id
        req.request.lease_id = int(self._lease_id or 0)
        req.request.target = mode_map[target_mode]
        req.request.blocking = True

        try:
            rep = self._call_route(
                "call_switch_eef_control_mode",
                m.FsmDdsRouteCallSwitchEefControlModeRpcRequest,
                m.FsmDdsRouteCallSwitchEefControlModeRpcResponse,
                req,
                timeout_ms=timeout_ms,
            )
        except self._TransportError as e:
            self._logger.exception(f"DDS error: {e}")
            return False

        if not bool(rep.accepted):
            self._logger.error(
                f"[CLIENT] switch_eef_control_mode failed: {rep.message}"
            )
            return False

        # update internal cache only on success
        self._current_eef_control_mode = target_mode
        return True

    # ------------------------------------------------------------------
    # not exposed by the dds route node (parity with gRPC backend)
    # ------------------------------------------------------------------
    def clear_eef_motor_err(self) -> bool:
        raise UnsupportedOperationError(
            "clear_eef_motor_err is not exposed by the dds route node."
        )

    def clear_arm_motor_err(self, retry: bool = True) -> bool:
        return self.clear_error(retry=retry)
