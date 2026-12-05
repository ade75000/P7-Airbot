from __future__ import annotations

from ._backends.base import BaseBackend
from ._backends.grpc_route import GrpcRouteBackend
from ._backends.dds_route import DdsRouteBackend

_GRPC_BACKEND_ALIASES = ("grpc", "grpc_route")
_DDS_BACKEND_ALIASES = ("dds", "cora", "cora_dds", "dds_route")
from .models import (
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


_DEFAULT_MODE_SWITCH_TIMEOUT_MS = 6000


class AirbotClient:
    """
    Public client for controlling and querying an Airbot arm service.
    """

    def __init__(
        self,
        host: str = "localhost",
        port: int = 50071,
        *,
        backend: str = "grpc",
        domain_id: int = 0,
        side: str = "none",
        participant_name: str | None = None,
        use_shared_memory: bool = True,
        use_udp: bool = True,
        default_timeout_ms: int = 3000,
        rpc_retry_count: int = 1,
        shutdown_on_close: bool = False,
        source_name: str = "default",
        client_name: str | None = None,
        client_instance_id: str | None = None,
    ) -> None:
        """
        Initialize an Airbot client.

        Args:
            host: Target service host name or IP address (gRPC backend).
            port: Target service port (gRPC backend).
            backend: Transport backend to use. ``"grpc"`` (default) connects to
                arm-grpc-route; ``"dds"`` connects to arm_p7's dds_route_node via
                the private CORA SDK (imported lazily).
            domain_id: DDS domain id (DDS backend).
            side: Arm side namespace for the DDS route: ``"none"`` (default),
                ``"left"`` or ``"right"`` (and documented aliases).
            participant_name: Optional DDS participant name (DDS backend).
            use_shared_memory: Enable DDS shared-memory transport (DDS backend).
            use_udp: Enable DDS UDP transport (DDS backend).
            default_timeout_ms: Default per-RPC timeout in ms (DDS backend).
            rpc_retry_count: Retries after a transient synchronous RPC failure.
            shutdown_on_close: If ``True``, ``close()`` tears down the process
                DDS participant when this client initialized it (DDS backend).
            source_name: Configured control-source category used for authority
                priority. Empty input is normalized to ``"default"``.
            client_name: Human-readable client name, unique within the running
                arm authority. If omitted, a unique name is generated.
            client_instance_id: Process-instance UUID. If omitted, a UUID4 is
                generated.

        Raises:
            ValueError: If ``backend`` is not a recognized value.
        """
        self._backend: BaseBackend
        backend_key = str(backend).strip().lower()
        if backend_key in _GRPC_BACKEND_ALIASES:
            self._backend = GrpcRouteBackend(
                host=host,
                port=port,
                rpc_retry_count=rpc_retry_count,
                source_name=source_name,
                client_name=client_name,
                client_instance_id=client_instance_id,
            )
        elif backend_key in _DDS_BACKEND_ALIASES:
            self._backend = DdsRouteBackend(
                domain_id=domain_id,
                side=side,
                participant_name=participant_name,
                use_shared_memory=use_shared_memory,
                use_udp=use_udp,
                default_timeout_ms=default_timeout_ms,
                rpc_retry_count=rpc_retry_count,
                shutdown_on_close=shutdown_on_close,
                source_name=source_name,
                client_name=client_name,
                client_instance_id=client_instance_id,
            )
        else:
            raise ValueError(
                f"Unknown backend {backend!r}. Expected one of "
                f"{_GRPC_BACKEND_ALIASES + _DDS_BACKEND_ALIASES}."
            )

    def __enter__(self):
        """
        Enter context manager scope.

        Returns:
            The client instance itself.
        """
        self._backend.__enter__()
        return self

    def __exit__(self, exc_type, exc, tb):
        """
        Exit context manager scope and release resources.

        Args:
            exc_type: Exception type, if any.
            exc: Exception instance, if any.
            tb: Traceback, if any.
        """
        return self._backend.__exit__(exc_type, exc, tb)

    def __del__(self):
        """
        Best-effort cleanup on object destruction.
        """
        try:
            self._backend.__del__()
        except Exception:
            pass

    def _transport_summary(self) -> str:
        """
        Return a backend-appropriate transport descriptor.

        gRPC backends expose ``host``/``port``; DDS backends expose
        ``domain_id``/``side`` instead, so avoid surfacing ``<unknown>`` host
        information for transports that do not have one.
        """
        if hasattr(self._backend, "_host"):
            host = getattr(self._backend, "_host", "<unknown>")
            port = getattr(self._backend, "_port", "<unknown>")
            return f"host={host!r}, port={port}"
        if hasattr(self._backend, "_domain_id"):
            domain_id = getattr(self._backend, "_domain_id", "<unknown>")
            side = getattr(self._backend, "_side", "<unknown>")
            return f"domain_id={domain_id}, side={side!r}"
        return "transport=<unknown>"

    def __str__(self) -> str:
        """
        Return a user-friendly client summary.
        """
        backend_name = type(self._backend).__name__
        return f"AirbotClient({self._transport_summary()}, backend={backend_name})"

    def __repr__(self) -> str:
        """
        Return a developer-oriented client representation.
        """
        backend_name = type(self._backend).__name__
        client_id = getattr(self._backend, "_client_id", "<unknown>")
        lease_id = getattr(self._backend, "_lease_id", None)
        is_service_running = getattr(self._backend, "_is_service_running", None)

        return (
            f"AirbotClient({self._transport_summary()}, "
            f"backend={backend_name!r}, client_id={client_id!r}, "
            f"lease_id={lease_id!r}, is_service_running={is_service_running!r})"
        )

    @property
    def get_client_id(self) -> str:
        """
        Return the unique identifier assigned to this client session.

        Returns:
            The current client ID string.
        """
        return self._backend.get_client_id

    @property
    def get_source_name(self) -> str:
        """Return the normalized authority source category."""
        return self._backend.get_source_name

    @property
    def get_client_instance_id(self) -> str:
        """Return the UUID identifying this client process instance."""
        return self._backend.get_client_instance_id

    @property
    def get_client_session_id(self) -> str | None:
        """Return the current registered authority session, if supported."""
        return self._backend.get_client_session_id

    def close(self) -> None:
        """
        Close the client and release underlying resources.
        """
        self._backend.close()

    def acquire_control(
        self,
        lease_ms: int = 15000,
        renew_period_s: float = 5.0,
        *,
        preempt: bool = False,
    ) -> bool:
        """
        Acquire exclusive control of the target arm service.

        Args:
            lease_ms: Lease duration in milliseconds.
            renew_period_s: Lease renewal period in seconds.
            preempt: Explicitly request priority preemption. The server permits
                it only for a configured higher-priority non-default source.

        Returns:
            ``True`` if control was acquired successfully, otherwise ``False``.
        """
        return self._backend.acquire_control(
            lease_ms=lease_ms,
            renew_period_s=renew_period_s,
            preempt=preempt,
        )

    def handover_to_previous(self) -> bool:
        """Explicitly return control to the latest valid preempted client."""
        return self._backend.handover_to_previous()

    def release_control(self) -> None:
        """
        Release the current control lease, if one is held.
        """
        self._backend.release_control()

    def set_arm_speed(self, arm_speed: list[float]) -> bool:
        """
        Set the arm speed limit.

        The list must contain one finite speed limit for each arm joint. The
        local cache is updated only after the remote Servo scale update succeeds.

        Args:
            arm_speed: Per-joint speed limits.

        Returns:
            ``True`` if the speed was accepted, otherwise ``False``.
        """
        return self._backend.set_arm_speed(arm_speed)

    def set_eef_speed(self, eef_speed: float) -> bool:
        """
        Set the client-side end-effector speed limit.

        Args:
            eef_speed: End-effector linear speed limit in millimeters per second.

        Returns:
            ``True`` if the speed was accepted, otherwise ``False``.
        """
        return self._backend.set_eef_speed(eef_speed)

    # FIXME: NOT SUPPORTED YET
    # def set_servo_cartesian_scale_limit(
    #     self,
    #     linear: float,
    #     rotational: float,
    # ) -> bool:
    #     """
    #     Set servo scale limits for Cartesian servo motion.

    #     Only the Cartesian linear and rotational scale slots are exposed. The
    #     servo joint scale remains controlled by :meth:`set_arm_speed`.

    #     Args:
    #         linear: Cartesian linear scale limit in the range [0.0, 1.0].
    #         rotational: Cartesian rotational scale limit in the range [0.0, 1.0].

    #     Returns:
    #         ``True`` if the scale limits were accepted, otherwise ``False``.
    #     """
    #     return self._backend.set_servo_cartesian_scale_limit(
    #         linear=linear,
    #         rotational=rotational,
    #     )

    def switch_controller(
        self,
        controller: Controller,
        timeout_ms: int = 1000,
    ) -> bool:
        """
        Switch the active controller mode.

        Args:
            controller: Target controller mode.
            timeout_ms: Controller switch timeout in milliseconds.

        Returns:
            ``True`` if the switch succeeded, otherwise ``False``.
        """
        return self._backend.switch_controller(
            controller=controller,
            timeout_ms=timeout_ms,
        )

    def enter_gravity_compensation_mode(self, timeout_ms: int = 1000) -> bool:
        """
        Enter gravity compensation mode.

        Args:
            timeout_ms: Mode switch timeout in milliseconds.

        Returns:
            ``True`` if the mode switch succeeded, otherwise ``False``.
        """
        return self._backend.enter_gravity_compensation_mode(timeout_ms=timeout_ms)

    def get_service_state(self) -> ServiceState | None:
        """
        Get the current service state.

        Returns:
            The current service state, or ``None`` if unavailable.
        """
        return self._backend.get_service_state()

    def get_arm_joint_state(self) -> ArmJointState | None:
        """
        Get current arm joint states.

        Returns:
            Joint positions, velocities, and efforts, or ``None`` if unavailable.
        """
        return self._backend.get_arm_joint_state()

    def get_arm_motor_state(self) -> ArmMotorState | None:
        """
        Get current arm motor states.

        Returns:
            Motor temperature and error information, or ``None`` if unavailable.
        """
        return self._backend.get_arm_motor_state()

    def get_eef_joint_state(self) -> EEFJointState | None:
        """
        Get current end-effector joint state.

        Returns:
            End-effector state normalized to millimeters and millimeters per
            second for linear EEF position and velocity, or ``None`` if
            unavailable. Effort feedback remains in driver-native units.
        """
        return self._backend.get_eef_joint_state()

    def get_eef_motor_state(self) -> EEFMotorState | None:
        """
        Get current end-effector motor state.

        Returns:
            End-effector motor state, or ``None`` if unavailable.
        """
        return self._backend.get_eef_motor_state()

    def get_imu_state(self) -> ImuState | None:
        """
        Get current IMU state.

        Returns:
            IMU angular velocity and linear acceleration, or ``None`` if unavailable.
        """
        return self._backend.get_imu_state()

    def get_end_pose(self) -> CartesianPose | None:
        """
        Get the current Cartesian end pose of the arm.

        Returns:
            The current end pose, or ``None`` if unavailable.
        """
        return self._backend.get_end_pose()

    def get_firmware_info(self) -> ArmFirmwareInfo | None:
        """
        Get firmware and hardware identification information.

        Returns:
            Firmware information, or ``None`` if unavailable.
        """
        return self._backend.get_firmware_info()

    def set_arm_emergency_stop(self, mode: bool) -> bool:
        """
        Enable or clear emergency stop without requiring a control lease.

        Args:
            mode: ``True`` to enable emergency stop, ``False`` to clear it.

        Returns:
            ``True`` if the request succeeded, otherwise ``False``.

        The previous servo session is invalidated for both enable and clear.
        Switch the controller again before resuming motion after a clear.
        """
        return self._backend.set_arm_emergency_stop(mode)

    def clear_error(self) -> bool:
        """
        Clear and verify supported FSM unknown-error sources.

        This covers arm motor errors and latched RateCheck stream-loss errors.
        The call blocks while the service verifies recovery and may take up to
        two 8-second verification attempts before transport overhead.

        Returns:
            ``True`` if the request succeeded, otherwise ``False``.
        """
        return self._backend.clear_error()

    def return_zero(self, timeout_ms: int = 3000) -> bool:
        """
        Return the arm to its zero position.

        Args:
            timeout_ms: Command timeout in milliseconds.

        Returns:
            ``True`` if the command succeeded, otherwise ``False``.
        """
        return self._backend.return_zero(timeout_ms=timeout_ms)

    def move_joint(
        self,
        pos: list[float],
        options: JointMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        """
        Move the arm in joint space.

        The behavior depends on the current controller mode and the given
        options. This method supports servo control, planning, and MIT-style
        control through a unified interface. Joint planning accepts ``"ptp"``
        and ``"ompl"`` motion types; Cartesian linear motion must use
        :meth:`move_end_pose_linear`.

        Args:
            pos: Target joint positions.
            options: Unified joint movement options.
            timeout_ms: Command timeout in milliseconds.

        Returns:
            ``True`` if the command succeeded or was accepted, otherwise
            ``False``.
        """
        return self._backend.move_joint(
            pos=pos,
            options=options,
            timeout_ms=timeout_ms,
        )

    def move_eef(
        self,
        pos: list[float],
        options: EEFMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        """
        Move the end effector.

        The exact behavior depends on the selected end-effector control mode.

        Args:
            pos: Target end-effector positions in millimeters. Length must
                match the runtime end-effector joint count reported by the
                service.
            options: End-effector movement options. CSP ``eff`` and MIT
                ``torque``/``kp``/``kd`` use driver-native actuator units.
            timeout_ms: Command timeout in milliseconds.

        Returns:
            ``True`` if the command succeeded or was accepted, otherwise
            ``False``.
        """
        return self._backend.move_eef(
            pos=pos,
            options=options,
            timeout_ms=timeout_ms,
        )

    def move_end_pose(
        self,
        pos: CartesianPose,
        options: CartesianMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        """
        Move the arm end pose.

        This method supports servo control, planning, and MIT-style
        compatibility paths through a unified Cartesian interface.

        Args:
            pos: Target Cartesian pose.
            options: Cartesian movement options.
            timeout_ms: Command timeout in milliseconds.

        Returns:
            ``True`` if the command succeeded or was accepted, otherwise
            ``False``.
        """
        return self._backend.move_end_pose(
            pos=pos,
            options=options,
            timeout_ms=timeout_ms,
        )

    def move_end_pose_linear(
        self,
        start: CartesianPose,
        target: CartesianPose,
        options: CartesianMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        """
        Move the arm end pose with a linear Cartesian path.

        Args:
            start: Start Cartesian pose.
            target: Target Cartesian pose.
            options: Cartesian movement options for linear planning.
            timeout_ms: Command timeout in milliseconds.

        Returns:
            ``True`` if the command succeeded or was accepted, otherwise
            ``False``.
        """
        return self._backend.move_end_pose_linear(
            start=start,
            target=target,
            options=options,
            timeout_ms=timeout_ms,
        )

    def move_end_pose_circle(
        self,
        start: CartesianPose,
        path: CartesianPose,
        target: CartesianPose,
        options: CartesianMoveOptions,
        timeout_ms: int = 3000,
    ) -> bool:
        """
        Move the arm end pose with a circular Cartesian path.

        Args:
            start: Start Cartesian pose.
            path: Intermediate circular path pose or circle-center reference.
            target: Target Cartesian pose.
            options: Cartesian movement options for circular planning.
            timeout_ms: Command timeout in milliseconds.

        Returns:
            ``True`` if the command succeeded or was accepted, otherwise
            ``False``.
        """
        return self._backend.move_end_pose_circle(
            start=start,
            path=path,
            target=target,
            options=options,
            timeout_ms=timeout_ms,
        )

    def move_joint_waypoints(
        self,
        waypoints: list[list[float]],
        options: JointWaypointsMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        """
        Move the arm through multiple joint-space waypoints.

        Args:
            waypoints: Joint-space waypoint list.
            options: Joint waypoint movement options.
            timeout_ms: Command timeout in milliseconds.

        Returns:
            ``True`` if the command succeeded or was accepted, otherwise
            ``False``.
        """
        return self._backend.move_joint_waypoints(
            waypoints=waypoints,
            options=options,
            timeout_ms=timeout_ms,
        )

    def move_end_pose_waypoints(
        self,
        waypoints: list[CartesianPose],
        options: CartesianWaypointsMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        """
        Move the arm through multiple Cartesian waypoints.

        Args:
            waypoints: Cartesian waypoint list.
            options: Cartesian waypoint movement options.
            timeout_ms: Command timeout in milliseconds.

        Returns:
            ``True`` if the command succeeded or was accepted, otherwise
            ``False``.
        """
        return self._backend.move_end_pose_waypoints(
            waypoints=waypoints,
            options=options,
            timeout_ms=timeout_ms,
        )

    def clear_eef_motor_err(self) -> bool:
        """
        Clear end-effector motor errors.

        Returns:
            ``True`` if the request succeeded, otherwise ``False``.
        """
        return self._backend.clear_eef_motor_err()

    def clear_arm_motor_err(self, retry: bool = True) -> bool:
        """
        Clear supported FSM unknown-error sources through the compatibility alias.

        Args:
            retry: Ask the service to retry once if the active motor or RateCheck
                error does not recover during the first verification attempt.

        Returns:
            ``True`` if the request succeeded, otherwise ``False``.
        """
        return self._backend.clear_arm_motor_err(retry=retry)

    def get_eef_mode(self) -> dict[str, object] | None:
        """
        Get current end-effector control mode information.

        Returns:
            A dictionary describing the current EEF mode, or ``None`` if unavailable.

            Expected keys:
                - has_eef: bool
                - current_mode: int
                - current_mode_name: str
                - active_eef_controller_id: int
                - active_eef_controller_name: str
        """
        return self._backend.get_eef_mode()

    def switch_eef_control_mode(
        self,
        target_mode: EEFControlMode,
        timeout_ms: int = _DEFAULT_MODE_SWITCH_TIMEOUT_MS,
    ) -> bool:
        """
        Switch end-effector control mode.

        Args:
            target_mode:
                Target EEF control mode.
            timeout_ms:
                Mode switch timeout in milliseconds.

        Returns:
            ``True`` if the switch succeeded, otherwise ``False``.
        """
        return self._backend.switch_eef_control_mode(
            target_mode=target_mode,
            timeout_ms=timeout_ms,
        )
