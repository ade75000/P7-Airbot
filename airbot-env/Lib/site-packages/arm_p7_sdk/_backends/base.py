from __future__ import annotations

import math
import os
import re
import socket
import sys
import threading
import time
import uuid

from abc import ABC, abstractmethod
from collections.abc import Sequence
from typing import Dict, List, Optional

from .._internal._logger import logger
from ..exceptions import UnsupportedOperationError
from ..models import (
    ARM_JOINT_LIMIT_MARGIN,
    ARM_JOINT_LIMITS,
    _MAX_G2_PHYS_SPD,
    _MAX_PHYS_SPD,
    _MIN_G2_PHYS_SPD,
    _MIN_PHYS_SPD,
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
    _arm_joint_limits_for_sn,
)
from ..utilities import _GRIPPER_SPECS


class BaseBackend(ABC):
    # Exception type raised by the transport layer when an RPC fails. The
    # transport-neutral lifecycle below catches this type without importing any
    # transport-specific module. Transport subclasses (e.g. GrpcBaseBackend)
    # override it with their own error type (e.g. grpc.RpcError).
    _TransportError: type[BaseException] = Exception

    def __init__(
        self,
        arm_dof: int = 7,
        *,
        source_name: str = "default",
        client_name: str | None = None,
        client_instance_id: str | None = None,
    ):
        self._logger = logger
        self._closed = False

        self._arm_dof: int = arm_dof
        self._eef_dof: int = 0

        self._is_service_running: bool = True
        self._arm_motor_speed: list[float] = [math.pi / 3] * self._arm_dof
        self._eef_motor_speed: float = _MAX_G2_PHYS_SPD

        self._current_controller = Controller.idle
        self._current_eef_control_mode: EEFControlMode | None = None
        self._arm_joint_limits = ARM_JOINT_LIMITS
        self._arm_joint_limit_clamp_warnings: set[tuple[str, int]] = set()

        self._source_name = self._normalize_source_name(source_name)
        self._client_id = self._normalize_client_name(client_name)
        self._client_instance_id = self._normalize_instance_id(client_instance_id)
        self._client_session_id: str | None = None
        self._registration_expire_unix_ms: int | None = None
        self._legacy_authority_mode = False
        self._lease_id: int | None = None
        self._lease_expire_unix_ms: int | None = None
        self._lease_ms: int = 15000
        self._renew_period_s: float = 5.0

        self._service_state_cache: ServiceState | None = None
        self._service_state_update_ts: float = 0.0
        self._service_state_lock = threading.Lock()
        self._service_state_stop = threading.Event()
        self._service_state_thread: threading.Thread | None = None

        self._lease_mu = threading.Lock()
        self._lease_stop = threading.Event()
        self._lease_thread: threading.Thread | None = None

        self._registration_stop = threading.Event()
        self._registration_thread: threading.Thread | None = None
        self._registration_heartbeat_period_s = 3.0

        self._monitor_stop = threading.Event()
        self._monitor_thread: threading.Thread | None = None

        try:
            self._connect_transport()
            self._initialize_control_registration()

            self._service_state_thread = threading.Thread(
                target=self._poll_service_state_loop,
                daemon=True,
            )
            self._service_state_thread.start()

            self._monitor_thread = threading.Thread(
                target=self._detect_is_service_running,
                daemon=False,
            )
            self._monitor_thread.start()

            self._arm_fw_info = self._get_firmware_info_once()
            if self._arm_fw_info is not None:
                self._arm_joint_limits = _arm_joint_limits_for_sn(
                    self._arm_fw_info.arm_sn
                )
            time.sleep(0.1)
        except Exception:
            self.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

    @property
    def get_client_id(self) -> str:
        return self._client_id

    @property
    def get_source_name(self) -> str:
        return self._source_name

    @property
    def get_client_instance_id(self) -> str:
        return self._client_instance_id

    @property
    def get_client_session_id(self) -> str | None:
        return self._client_session_id

    @staticmethod
    def _normalize_source_name(source_name: str) -> str:
        if not isinstance(source_name, str):
            raise ValueError("source_name must be a string")
        normalized = source_name.strip().lower() or "default"
        if not re.fullmatch(r"[a-z0-9][a-z0-9._-]{0,63}", normalized):
            raise ValueError("source_name must match ^[a-z0-9][a-z0-9._-]{0,63}$")
        return normalized

    @staticmethod
    def _normalize_client_name(client_name: str | None) -> str:
        if client_name is None:
            host = re.sub(r"[^a-z0-9._-]+", "-", socket.gethostname().lower())
            host = host.strip("-._") or "client"
            suffix = f"-{os.getpid()}-{uuid.uuid4().hex[:12]}"
            normalized = (host[: 64 - len(suffix)] + suffix).lower()
        elif isinstance(client_name, str):
            normalized = client_name.strip().lower()
        else:
            raise ValueError("client_name must be a string or None")
        if not re.fullmatch(r"[a-z0-9][a-z0-9._-]{0,63}", normalized):
            raise ValueError("client_name must match ^[a-z0-9][a-z0-9._-]{0,63}$")
        return normalized

    @staticmethod
    def _normalize_instance_id(client_instance_id: str | None) -> str:
        if client_instance_id is None:
            return str(uuid.uuid4())
        try:
            return str(uuid.UUID(str(client_instance_id)))
        except (ValueError, AttributeError, TypeError) as error:
            raise ValueError("client_instance_id must be a valid UUID") from error

    @abstractmethod
    def _connect_transport(self) -> None:
        """Establish the transport connection and any client (stub/session).

        Called once during ``__init__``. Implementations must raise
        ``ConnectionError`` if the transport cannot be established.
        """
        raise NotImplementedError

    @abstractmethod
    def _close_transport(self) -> None:
        """Tear down the transport connection. Must be idempotent."""
        raise NotImplementedError

    @abstractmethod
    def _build_acquire_control_request(self, lease_ms: int, preempt: bool):
        raise NotImplementedError

    @abstractmethod
    def _build_renew_control_request(self, lease_id: int, lease_ms: int):
        raise NotImplementedError

    @abstractmethod
    def _build_release_control_request(self, lease_id: int):
        raise NotImplementedError

    @abstractmethod
    def _rpc_acquire_control(self, req):
        raise NotImplementedError

    @abstractmethod
    def _rpc_renew_control(self, req):
        raise NotImplementedError

    @abstractmethod
    def _rpc_release_control(self, req):
        raise NotImplementedError

    @abstractmethod
    def _register_control_client_v2(self):
        raise NotImplementedError

    @abstractmethod
    def _heartbeat_control_client_v2(self):
        raise NotImplementedError

    @abstractmethod
    def _unregister_control_client_v2(self) -> None:
        raise NotImplementedError

    @abstractmethod
    def _handover_to_previous_v2(self, lease_id: int):
        raise NotImplementedError

    def _on_lease_lost(self) -> None:
        """Transport hook for stopping lease-bound command streams."""

    def _initialize_control_registration(self) -> None:
        try:
            response = self._register_control_client_v2()
        except UnsupportedOperationError:
            if self._source_name != "default":
                raise UnsupportedOperationError(
                    "The server does not support registered control clients; "
                    "legacy fallback is only available for source_name='default'."
                )
            self._legacy_authority_mode = True
            return
        self._source_name = str(response.normalized_source_name)
        self._client_session_id = str(response.client_session_id)
        self._registration_expire_unix_ms = int(response.registration_expire_unix_ms)
        self._registration_stop.clear()
        self._registration_thread = threading.Thread(
            target=self._registration_loop,
            daemon=True,
        )
        self._registration_thread.start()

    def _is_retryable_renew_error(self, error: BaseException) -> bool:
        """Return whether a failed renewal may be retried while the lease is valid."""
        return False

    @abstractmethod
    def _rpc_probe_service_running(self) -> bool:
        raise NotImplementedError

    @abstractmethod
    def _rpc_fetch_service_state(self) -> ServiceState:
        raise NotImplementedError

    @abstractmethod
    def _get_firmware_info_once(self) -> ArmFirmwareInfo | None:
        raise NotImplementedError

    @staticmethod
    def _is_pose_format(data: CartesianPose) -> bool:
        return len(data.position) == 3 and len(data.orientation) == 4

    @staticmethod
    def _parse_firmware_info(
        params: dict[str, str],
        motor_types: list[str],
    ) -> ArmFirmwareInfo:
        arm_sn_list = sorted(
            v
            for k, v in params.items()
            if k.startswith("arm.motor") and k.endswith(".product_sn")
        )
        arm_sn = arm_sn_list[0] if arm_sn_list else ""

        arm_fw = sorted(
            v
            for k, v in params.items()
            if k.startswith("arm.motor") and k.endswith(".fw_version")
        )

        arm_motor_type: list[str] = motor_types[:-1] if motor_types else []
        eef_type: str = motor_types[-1] if motor_types else ""

        return ArmFirmwareInfo(
            arm_sn=arm_sn,
            base_board_sn=params.get(
                "base_board.pcba_sn", params.get("base_board.board_sn", "")
            ),
            end_board_sn=params.get(
                "end_board.pcba_sn", params.get("end_board.board_sn", "")
            ),
            arm_firmware_version=arm_fw,
            arm_motor_type=arm_motor_type,
            eef_type=eef_type,
            eef_firmware_version=params.get("eef.fw_version", ""),
            end_board_firmware_version=params.get("end_board.firmware_version", ""),
        )

    def _validate_arm_speed(self, arm_speed: list[float]) -> list[float] | None:
        if len(arm_speed) != self._arm_dof:
            self._logger.error(f"Speed must match arm dof {self._arm_dof}!")
            return None

        validated: list[float] = []
        for idx, speed in enumerate(arm_speed):
            try:
                value = float(speed)
            except (TypeError, ValueError):
                self._logger.error(f"Arm speed joint[{idx}] must be a number")
                return None
            if not math.isfinite(value):
                self._logger.error(f"Arm speed joint[{idx}] must be finite")
                return None
            if value > _MAX_PHYS_SPD or value < _MIN_PHYS_SPD:
                self._logger.error(
                    f"Max speed must not higher than max speed {_MAX_PHYS_SPD} and no less than {_MIN_PHYS_SPD}!"
                )
                return None
            validated.append(value)
        return validated

    def _commit_arm_speed(self, arm_speed: list[float]) -> None:
        self._arm_motor_speed = list(arm_speed)
        self._logger.info(f"[CLIENT] Set arm speed to {self._arm_motor_speed}")

    def set_arm_speed(self, arm_speed: list[float]) -> bool:
        validated = self._validate_arm_speed(arm_speed)
        if validated is None:
            return False
        self._commit_arm_speed(validated)
        return True

    def _require_arm_vector(
        self,
        values: list[float],
        field_name: str,
    ) -> list[float] | None:
        if len(values) != self._arm_dof:
            self._logger.error(
                f"[CLIENT] {field_name} length must match arm_dof={self._arm_dof}; "
                f"got {len(values)}"
            )
            return None
        return [float(value) for value in values]

    def _log_arm_joint_limit_clamp(
        self,
        context: str,
        idx: int,
        value: float,
        bounded: float,
        min_v: float,
        max_v: float,
    ) -> None:
        key = (context, idx)
        if key in self._arm_joint_limit_clamp_warnings:
            return

        self._arm_joint_limit_clamp_warnings.add(key)
        self._logger.warning(
            "[CLIENT] "
            f"{context} joint[{idx}]={value:.6f} is outside command limit "
            f"[{min_v:.6f}, {max_v:.6f}]; clamped to {bounded:.6f} "
            "before sending command"
        )

    def _normalize_arm_joint_positions(
        self,
        positions: Sequence[float],
        context: str,
        *,
        clamp_to_limit: bool = False,
    ) -> list[float] | None:
        if len(positions) != self._arm_dof:
            self._logger.error(
                f"[CLIENT] {context} length={len(positions)} does not match arm_dof={self._arm_dof}"
            )
            return None

        if self._arm_dof != len(self._arm_joint_limits):
            self._logger.error(
                "[CLIENT] Arm joint limits do not match arm_dof: "
                f"limits={len(self._arm_joint_limits)}, arm_dof={self._arm_dof}"
            )
            return None

        normalized: list[float] = []
        for idx, (value, (min_v, max_v)) in enumerate(
            zip(positions, self._arm_joint_limits)
        ):
            value = float(value)
            if not math.isfinite(value):
                self._logger.error(
                    f"[CLIENT] {context} joint[{idx}] is not finite: {value!r}"
                )
                return None

            if value < min_v or value > max_v:
                bounded = max(min_v, min(value, max_v))
                if clamp_to_limit:
                    self._log_arm_joint_limit_clamp(
                        context, idx, value, bounded, min_v, max_v
                    )
                    normalized.append(bounded)
                    continue

                self._logger.error(
                    "[CLIENT] "
                    f"{context} joint[{idx}]={value:.6f} exceeds command limit "
                    f"[{min_v:.6f}, {max_v:.6f}] "
                    f"(raw limit with {ARM_JOINT_LIMIT_MARGIN:.3f} rad margin)"
                )
                return None

            normalized.append(value)

        return normalized

    def _validate_arm_joint_positions(
        self,
        positions: Sequence[float],
        context: str,
    ) -> bool:
        return self._normalize_arm_joint_positions(positions, context) is not None

    def _normalize_optional_arm_joint_seed(
        self,
        enabled: bool,
        seed: Sequence[float],
        context: str,
        *,
        clamp_to_limit: bool = False,
    ) -> list[float] | None:
        if not enabled:
            return []
        return self._normalize_arm_joint_positions(
            seed,
            context,
            clamp_to_limit=clamp_to_limit,
        )

    def _validate_optional_arm_joint_seed(
        self,
        enabled: bool,
        seed: Sequence[float],
        context: str,
    ) -> bool:
        return (
            self._normalize_optional_arm_joint_seed(enabled, seed, context) is not None
        )

    def set_eef_speed(self, eef_speed: float) -> bool:
        if eef_speed > _MAX_G2_PHYS_SPD or eef_speed < _MIN_G2_PHYS_SPD:
            self._logger.error(
                "[CLIENT] EEF speed must not be higher than "
                f"{_MAX_G2_PHYS_SPD} mm/s and no less than "
                f"{_MIN_G2_PHYS_SPD} mm/s!"
            )
            return False

        self._eef_motor_speed = eef_speed
        self._logger.info(f"[CLIENT] Set eef speed to {self._eef_motor_speed} mm/s")
        return True

    @abstractmethod
    def set_servo_cartesian_scale_limit(
        self,
        linear: float,
        rotational: float,
    ) -> bool:
        raise NotImplementedError

    def acquire_control(
        self,
        lease_ms: int = 15000,
        renew_period_s: float = 5.0,
        *,
        preempt: bool = False,
    ) -> bool:
        lease_s = lease_ms / 1000.0
        if lease_ms > 3600000:
            self._logger.error("[CLIENT] lease_ms is too long!")
            return False
        if lease_s < renew_period_s:
            self._logger.error(
                f"[CLIENT] lease_ms ({lease_s}s) must be greater than renew period ({renew_period_s}s)!"
            )
            return False

        with self._lease_mu:
            self._lease_ms = lease_ms
            self._renew_period_s = renew_period_s

        if self._legacy_authority_mode and preempt:
            raise UnsupportedOperationError(
                "preempt=True requires registered control authority protocol support"
            )
        req = self._build_acquire_control_request(lease_ms, preempt)
        try:
            rep = self._rpc_acquire_control(req)
            with self._lease_mu:
                self._lease_id = int(rep.lease_id)
                self._lease_expire_unix_ms = int(rep.expire_unix_ms)
                self._start_lease_renewal_locked()
            self._logger.info(f"[CLIENT] control acquired: lease_id={self._lease_id}")
            return True
        except self._TransportError as e:
            self._logger.warning(f"[CLIENT] acquire_control failed: {e}")
            return False

    def release_control(self) -> None:
        with self._lease_mu:
            lease_id = self._lease_id

        self._stop_lease_renewal()

        if lease_id is None:
            return

        try:
            req = self._build_release_control_request(lease_id)
            self._rpc_release_control(req)
            self._logger.info("[CLIENT] control released")
        except self._TransportError as e:
            self._logger.warning(f"[CLIENT] release_control failed: {e}")
        finally:
            with self._lease_mu:
                self._lease_id = None
                self._lease_expire_unix_ms = None
            self._on_lease_lost()

    def handover_to_previous(self) -> bool:
        with self._lease_mu:
            lease_id = self._lease_id
        if lease_id is None:
            return False
        if self._legacy_authority_mode:
            raise UnsupportedOperationError(
                "handover_to_previous requires registered control authority protocol support"
            )
        self._stop_lease_renewal()
        try:
            self._handover_to_previous_v2(lease_id)
        except self._TransportError as error:
            self._logger.warning(f"[CLIENT] handover_to_previous failed: {error}")
            with self._lease_mu:
                if self._lease_id == lease_id:
                    self._start_lease_renewal_locked()
            return False
        with self._lease_mu:
            if self._lease_id == lease_id:
                self._lease_id = None
                self._lease_expire_unix_ms = None
        self._on_lease_lost()
        return True

    def close(self) -> None:
        if getattr(self, "_closed", False):
            return
        self._closed = True

        try:
            self._service_state_stop.set()
            t = getattr(self, "_service_state_thread", None)
            if t and t.is_alive():
                t.join(timeout=1.0)
        except Exception:
            pass

        try:
            self._monitor_stop.set()
            t = self._monitor_thread
            if t and t.is_alive():
                t.join(timeout=1.0)
        except Exception:
            pass

        try:
            self._stop_lease_renewal()
        except Exception:
            pass

        try:
            self.release_control()
        finally:
            try:
                self._stop_registration_heartbeat()
                if self._client_session_id:
                    try:
                        self._unregister_control_client_v2()
                    except self._TransportError:
                        pass
                self._client_session_id = None
                self._registration_expire_unix_ms = None
                self._close_transport()
            except Exception:
                pass

    def _stop_registration_heartbeat(self) -> None:
        self._registration_stop.set()
        thread = self._registration_thread
        if thread and thread.is_alive():
            thread.join(timeout=1.0)

    def _registration_loop(self) -> None:
        while not self._registration_stop.wait(self._registration_heartbeat_period_s):
            try:
                response = self._heartbeat_control_client_v2()
                self._registration_expire_unix_ms = int(
                    response.registration_expire_unix_ms
                )
            except self._TransportError as error:
                expire = int(self._registration_expire_unix_ms or 0)
                if (
                    self._is_retryable_renew_error(error)
                    and int(time.time() * 1000) < expire
                ):
                    continue
                self._logger.warning(
                    f"[CLIENT] control registration heartbeat failed: {error}"
                )
                self._client_session_id = None
                self._registration_expire_unix_ms = None
                with self._lease_mu:
                    self._lease_id = None
                    self._lease_expire_unix_ms = None
                self._lease_stop.set()
                self._on_lease_lost()
                break

    def _start_lease_renewal_locked(self) -> None:
        if self._lease_thread and self._lease_thread.is_alive():
            return
        self._lease_stop.clear()
        self._lease_thread = threading.Thread(target=self._renew_loop, daemon=True)
        self._lease_thread.start()

    def _stop_lease_renewal(self) -> None:
        self._lease_stop.set()
        with self._lease_mu:
            t = self._lease_thread
        if t and t.is_alive():
            t.join(timeout=1.0)

    def _renew_loop(self) -> None:
        failure_count = 0
        while not self._lease_stop.is_set():
            with self._lease_mu:
                lease_id = self._lease_id
                lease_ms = self._lease_ms
                period_s = self._renew_period_s

            if lease_id is None:
                self._lease_stop.wait(period_s)
                continue

            try:
                req = self._build_renew_control_request(lease_id, lease_ms)
                rep = self._rpc_renew_control(req)
                with self._lease_mu:
                    if self._lease_id == lease_id:
                        self._lease_expire_unix_ms = int(rep.expire_unix_ms)
                failure_count = 0
            except self._TransportError as e:
                with self._lease_mu:
                    lease_is_current = self._lease_id == lease_id
                    expire_unix_ms = self._lease_expire_unix_ms

                now_unix_ms = int(time.time() * 1000)
                lease_is_unexpired = bool(
                    expire_unix_ms and now_unix_ms < expire_unix_ms
                )
                if (
                    lease_is_current
                    and lease_is_unexpired
                    and self._is_retryable_renew_error(e)
                ):
                    remaining_ms = int(expire_unix_ms) - now_unix_ms
                    failure_count += 1
                    default_retry_base_s = min(max(period_s / 5.0, 0.1), 1.0)
                    retry_base_s = getattr(
                        self, "_lease_renew_retry_base_s", default_retry_base_s
                    )
                    retry_max_s = getattr(self, "_lease_renew_retry_max_s", 1.0)
                    retry_delay_s = min(
                        retry_base_s * (2 ** (failure_count - 1)), retry_max_s
                    )
                    self._logger.warning(
                        "[CLIENT] transient renew_control failure; preserving lease "
                        f"and retrying in {retry_delay_s:.1f}s "
                        f"(remaining_ms={remaining_ms}): {e}"
                    )
                    self._lease_stop.wait(retry_delay_s)
                    continue

                self._logger.warning(f"[CLIENT] renew_control failed: {e}")
                with self._lease_mu:
                    if self._lease_id == lease_id:
                        self._lease_id = None
                        self._lease_expire_unix_ms = None
                self._on_lease_lost()
                break

            self._lease_stop.wait(period_s)

    def _set_is_service_running(self, value: bool) -> None:
        with self._service_state_lock:
            self._is_service_running = value

    def _get_is_service_running(self) -> bool:
        with self._service_state_lock:
            return self._is_service_running

    def _detect_is_service_running(self) -> None:
        failure_count = 0
        while not self._monitor_stop.is_set():
            if getattr(sys, "is_finalizing", lambda: False)():
                return
            try:
                is_running = bool(self._rpc_probe_service_running())
                self._set_is_service_running(is_running)
                failure_count = 0 if is_running else failure_count + 1
            except self._TransportError:
                if getattr(sys, "is_finalizing", lambda: False)():
                    return
                self._set_is_service_running(False)
                failure_count += 1

            base_period_s = getattr(self, "_service_probe_period_s", 0.1)
            max_backoff_s = getattr(self, "_service_probe_backoff_max_s", 5.0)
            backoff_factor = 2 ** max(failure_count - 1, 0)
            period_s = min(base_period_s * backoff_factor, max_backoff_s)
            self._monitor_stop.wait(period_s)

    def _poll_service_state_loop(self) -> None:
        failure_count = 0
        while not self._service_state_stop.is_set():
            if getattr(sys, "is_finalizing", lambda: False)():
                return

            try:
                state_can_recover_service = getattr(
                    self, "_service_state_can_recover_service", False
                )
                if self._get_is_service_running() or state_can_recover_service:
                    state = self._rpc_fetch_service_state()
                    if state_can_recover_service:
                        self._set_is_service_running(True)
                    failure_count = 0
                else:
                    state = ServiceState(
                        service_state=False,
                        fsm_state="UNKNOWN",
                        controller_state="UNKNOWN",
                        valid=False,
                    )

                now = time.monotonic()
                with self._service_state_lock:
                    self._service_state_cache = state
                    self._service_state_update_ts = now
            except self._TransportError as e:
                failure_count += 1
                if getattr(self, "_service_state_can_recover_service", False):
                    self._set_is_service_running(False)
                self._logger.warning(f"[CLIENT] poll service state failed: {e}")
                now = time.monotonic()
                with self._service_state_lock:
                    self._service_state_cache = ServiceState(
                        service_state=False,
                        fsm_state="ERROR",
                        controller_state="ERROR",
                        valid=False,
                    )
                    self._service_state_update_ts = now

            base_period_s = getattr(self, "_service_state_poll_period_s", 0.01)
            max_backoff_s = getattr(self, "_service_state_backoff_max_s", 5.0)
            backoff_factor = 2 ** max(failure_count - 1, 0)
            period_s = min(base_period_s * backoff_factor, max_backoff_s)
            self._service_state_stop.wait(period_s)

    def get_service_state(self) -> ServiceState | None:
        with self._service_state_lock:
            state = self._service_state_cache
            ts = self._service_state_update_ts

        if state is None:
            return None

        now = time.monotonic()
        is_valid = (now - ts) <= getattr(self, "_service_state_cache_ttl_s", 0.5)

        return ServiceState(
            service_state=state.service_state,
            fsm_state=state.fsm_state,
            controller_state=state.controller_state,
            valid=is_valid,
        )

    def get_firmware_info(self) -> ArmFirmwareInfo | None:
        return self._arm_fw_info

    def _clamp_eef_pos(self, pos: float) -> float:
        if self._arm_fw_info is not None:
            if self._arm_fw_info.eef_type.upper() in _GRIPPER_SPECS.keys():
                spec = _GRIPPER_SPECS[self._arm_fw_info.eef_type.upper()]
                return max(spec[0], min(pos, spec[1]))
            self._logger.warning(
                f"[CLIENT] Unknown gripper type {self._arm_fw_info.eef_type}, cannot validate eef pos range!"
            )
        return pos

    def _clamp_eef_positions(self, positions: list[float]) -> list[float]:
        return [self._clamp_eef_pos(pos) for pos in positions]

    def _resolve_joint_vel(self, vel: list[float]) -> list[float]:
        return vel if len(vel) == self._arm_dof else list(self._arm_motor_speed)

    def _resolve_joint_acc(self, acc: list[float]) -> list[float]:
        return acc if len(acc) == self._arm_dof else [0.0] * self._arm_dof

    @abstractmethod
    def switch_controller(self, controller: Controller, timeout_ms: int = 1000) -> bool:
        raise NotImplementedError

    @abstractmethod
    def enter_gravity_compensation_mode(self, timeout_ms: int = 1000) -> bool:
        raise NotImplementedError

    @abstractmethod
    def get_arm_joint_state(self) -> ArmJointState | None:
        raise NotImplementedError

    @abstractmethod
    def get_arm_motor_state(self) -> ArmMotorState | None:
        raise NotImplementedError

    @abstractmethod
    def get_eef_joint_state(self) -> EEFJointState | None:
        raise NotImplementedError

    @abstractmethod
    def get_eef_motor_state(self) -> EEFMotorState | None:
        raise NotImplementedError

    @abstractmethod
    def get_imu_state(self) -> ImuState | None:
        raise NotImplementedError

    @abstractmethod
    def get_end_pose(self) -> CartesianPose | None:
        raise NotImplementedError

    @abstractmethod
    def set_arm_emergency_stop(self, mode: bool) -> bool:
        raise NotImplementedError

    @abstractmethod
    def clear_error(self) -> bool:
        raise NotImplementedError

    @abstractmethod
    def return_zero(self, timeout_ms: int = 3000) -> bool:
        raise NotImplementedError

    @abstractmethod
    def move_joint(
        self,
        pos: list[float],
        options: JointMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        raise NotImplementedError

    @abstractmethod
    def move_eef(
        self,
        pos: list[float],
        options: EEFMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        raise NotImplementedError

    @abstractmethod
    def move_end_pose(
        self,
        pos: CartesianPose,
        options: CartesianMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        raise NotImplementedError

    @abstractmethod
    def move_end_pose_linear(
        self,
        start: CartesianPose,
        target: CartesianPose,
        options: CartesianMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        raise NotImplementedError

    @abstractmethod
    def move_end_pose_circle(
        self,
        start: CartesianPose,
        path: CartesianPose,
        target: CartesianPose,
        options: CartesianMoveOptions,
        timeout_ms: int = 3000,
    ) -> bool:
        raise NotImplementedError

    @abstractmethod
    def move_joint_waypoints(
        self,
        waypoints: list[list[float]],
        options: JointWaypointsMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        raise NotImplementedError

    @abstractmethod
    def move_end_pose_waypoints(
        self,
        waypoints: list[CartesianPose],
        options: CartesianWaypointsMoveOptions,
        timeout_ms: int = 1000,
    ) -> bool:
        raise NotImplementedError

    @abstractmethod
    def clear_eef_motor_err(self) -> bool:
        raise NotImplementedError

    @abstractmethod
    def clear_arm_motor_err(self, retry: bool = True) -> bool:
        raise NotImplementedError

    @abstractmethod
    def get_eef_mode(self) -> dict[str, object] | None:
        raise NotImplementedError

    @abstractmethod
    def switch_eef_control_mode(
        self,
        target_mode: EEFControlMode,
        timeout_ms: int = 6000,
    ) -> bool:
        raise NotImplementedError
