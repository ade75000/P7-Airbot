from __future__ import annotations

import atexit
import os
import threading
import time
import weakref

from abc import abstractmethod

from .._internal._utils import retry_rpc
from .base import BaseBackend
from .dds_route_errors import (
    DDS_ROUTE_ERROR_FAILED_PRECONDITION,
    DDS_ROUTE_ERROR_INTERNAL,
    DdsRouteError,
)

# NOTE: ``cora`` is a private SDK and MUST NOT be imported at module top level.
# It is imported lazily inside ``_connect_transport`` so that importing
# ``arm_p7_sdk`` (and the default gRPC backend) never requires cora to exist.


# Process-level guard for the CORA DDS participant. ``cora.init`` initializes a
# process-wide DDS participant; it must run at most once per process. We track
# whether this SDK performed the init so that normal ``close()`` can leave the
# shared participant alive, while a Python atexit hook still shuts it down before
# C++ static destructors reach FastDDS.
_CORA_INIT_LOCK = threading.Lock()
_CORA_INIT_STATE = {
    "initialized": False,
    "owned_by_sdk": False,
    "cora": None,
    "atexit_registered": False,
    "shutdown_requested": False,
}
_CORA_ACTIVE_BACKENDS = weakref.WeakSet()


# side token -> normalized side, mirroring dds_route_node ABOUT_DDS_ARM_SIDE.md
_SIDE_NONE_TOKENS = {"", "none", "default", "single", "single_arm", "single-arm"}
_SIDE_LEFT_TOKENS = {"left", "l", "arm_left", "left_arm", "left-arm", "0"}
_SIDE_RIGHT_TOKENS = {"right", "r", "arm_right", "right_arm", "right-arm", "1"}


def _take_owned_cora_for_shutdown():
    with _CORA_INIT_LOCK:
        if not _CORA_INIT_STATE["initialized"] or not _CORA_INIT_STATE["owned_by_sdk"]:
            return None

        cora = _CORA_INIT_STATE["cora"]
        _CORA_INIT_STATE["initialized"] = False
        _CORA_INIT_STATE["owned_by_sdk"] = False
        _CORA_INIT_STATE["cora"] = None
        _CORA_INIT_STATE["shutdown_requested"] = False
        return cora


def _shutdown_cora_at_exit() -> None:
    # Python's atexit handlers run before C++ static destructors. Closing SDK
    # backends here drops pybind RPCClient objects before DDSParticipant's
    # singleton destructor gets a chance to tear down FastDDS.
    with _CORA_INIT_LOCK:
        backends = list(_CORA_ACTIVE_BACKENDS)

    for backend in backends:
        try:
            backend.close()
        except Exception:
            pass

    cora = _take_owned_cora_for_shutdown()
    if cora is not None:
        try:
            cora.shutdown()
        except Exception:
            pass


def _ensure_cora_atexit_registered() -> None:
    with _CORA_INIT_LOCK:
        if _CORA_INIT_STATE["atexit_registered"]:
            return
        atexit.register(_shutdown_cora_at_exit)
        _CORA_INIT_STATE["atexit_registered"] = True


class CoraBaseBackend(BaseBackend):
    """Common CORA/DDS transport for backends.

    Owns the CORA DDS participant lifecycle (lazy import, init/shutdown), the
    route service-name prefix, the ``cora.RPCClient`` cache and a unified RPC
    call helper. It contains no arm business-API mapping; concrete backends
    (e.g. :class:`DdsRouteBackend`) build request payloads and interpret
    responses on top of :meth:`_call_route`.
    """

    # Overridden to a concrete tuple in ``_connect_transport`` once cora is
    # imported: ``(cora.RPCError, DdsRouteError)``. Until then a safe default.
    _TransportError: type[BaseException] = Exception

    def __init__(
        self,
        *,
        domain_id: int = 0,
        side: str = "none",
        participant_name: str | None = None,
        use_shared_memory: bool = True,
        use_udp: bool = True,
        default_timeout_ms: int = 3000,
        rpc_retry_count: int = 1,
        discovery_timeout_s: float = 2.0,
        auto_init: bool = True,
        shutdown_on_close: bool = False,
        arm_dof: int = 7,
        source_name: str = "default",
        client_name: str | None = None,
        client_instance_id: str | None = None,
    ):
        self._domain_id = int(domain_id)
        self._side = self._normalize_side(side)
        self._prefix = self._route_prefix(self._side)
        self._participant_name = participant_name or f"arm_p7_sdk_dds_{os.getpid()}"
        self._use_shared_memory = bool(use_shared_memory)
        self._use_udp = bool(use_udp)
        self._default_timeout_ms = int(default_timeout_ms)
        if int(rpc_retry_count) < 0:
            raise ValueError("rpc_retry_count must be non-negative")
        self._rpc_retry_count = int(rpc_retry_count)
        self._discovery_timeout_s = float(discovery_timeout_s)
        self._auto_init = bool(auto_init)
        self._shutdown_on_close = bool(shutdown_on_close)
        # CORA RPCClient creation relies on DDS discovery. Polling at the gRPC
        # backend's cadence can race discovery and compete with foreground calls
        # on resource-constrained boards.
        self._service_probe_period_s = 1.0
        self._service_state_poll_period_s = 1.0

        # Populated lazily in _connect_transport.
        self._cora = None
        self._arm_msgs = None
        self._rpc_clients: dict[str, object] = {}
        self._rpc_clients_lock = threading.Lock()
        # High-rate, non-blocking servo commands use asynchronous RPC.  Keep at
        # most one request in flight per route and one latest pending request;
        # replacing the pending request provides bounded, latest-wins
        # backpressure instead of building an unbounded stale-command queue.
        self._async_route_lock = threading.Lock()
        self._async_route_states: dict[str, dict[str, object]] = {}
        self._async_route_closed = False
        self._did_init = False

        super().__init__(
            arm_dof=arm_dof,
            source_name=source_name,
            client_name=client_name,
            client_instance_id=client_instance_id,
        )

    # ------------------------------------------------------------------
    # side / service-name helpers (transport-neutral, no cora needed)
    # ------------------------------------------------------------------
    @staticmethod
    def _normalize_side(side: str) -> str:
        token = str(side).strip().lower()
        if token in _SIDE_LEFT_TOKENS:
            return "left"
        if token in _SIDE_RIGHT_TOKENS:
            return "right"
        # Unknown values fall back to the default namespace (parity with the
        # arm-side dds_route_node behavior).
        return "none"

    @staticmethod
    def _route_prefix(normalized_side: str) -> str:
        if normalized_side == "left":
            return "rt/arm/left/dds_route"
        if normalized_side == "right":
            return "rt/arm/right/dds_route"
        return "rt/arm/dds_route"

    def _route_service_name(self, method: str) -> str:
        return f"{self._prefix}/{method}"

    def _is_retryable_rpc_error(self, error: BaseException) -> bool:
        if isinstance(error, DdsRouteError):
            return error.error_code == DDS_ROUTE_ERROR_INTERNAL or (
                error.error_code == DDS_ROUTE_ERROR_FAILED_PRECONDITION
                and error.error_message == "control authority unavailable"
            )

        cora = self._cora
        retryable_types = tuple(
            error_type
            for error_type in (
                getattr(cora, "RPCTimeoutError", None),
                getattr(cora, "RPCUnavailableError", None),
                getattr(cora, "RPCInternalError", None),
            )
            if isinstance(error_type, type)
        )
        return bool(retryable_types) and isinstance(error, retryable_types)

    def _is_retryable_renew_error(self, error: BaseException) -> bool:
        return CoraBaseBackend._is_retryable_rpc_error(self, error)

    # ------------------------------------------------------------------
    # pybind11 field access helpers
    # ------------------------------------------------------------------
    @staticmethod
    def _get_field(obj, name: str):
        """Read ``name`` from a cora message object.

        cora's pybind11 bindings expose plain attributes, but fall back to a
        ``get_<name>()`` accessor if a future binding changes the style.
        """
        if hasattr(obj, name):
            return getattr(obj, name)
        getter = getattr(obj, f"get_{name}", None)
        if callable(getter):
            return getter()
        raise AttributeError(f"{type(obj).__name__} has no field {name!r}")

    @staticmethod
    def _set_field(obj, name: str, value) -> None:
        """Assign ``name`` on a cora message object (attribute or setter)."""
        if hasattr(obj, name):
            setattr(obj, name, value)
            return
        setter = getattr(obj, f"set_{name}", None)
        if callable(setter):
            setter(value)
            return
        raise AttributeError(f"{type(obj).__name__} has no settable field {name!r}")

    # ------------------------------------------------------------------
    # transport lifecycle (implements BaseBackend hooks)
    # ------------------------------------------------------------------
    def _connect_transport(self) -> None:
        try:
            import cora  # noqa: PLC0415  (lazy: private SDK, optional dependency)
            from cora.msg import arm_msgs  # noqa: PLC0415
        except ImportError as e:
            raise ConnectionError(
                "CORA DDS backend requires the private 'cora' Python SDK, which "
                "is not installed in this environment. Install cora in the current "
                "project environment or use the default gRPC backend."
            ) from e

        self._cora = cora
        self._arm_msgs = arm_msgs
        self._TransportError = (cora.RPCError, DdsRouteError)

        if self._auto_init:
            self._ensure_cora_initialized()

        with _CORA_INIT_LOCK:
            _CORA_ACTIVE_BACKENDS.add(self)

    def _ensure_cora_initialized(self) -> None:
        _ensure_cora_atexit_registered()

        with _CORA_INIT_LOCK:
            if _CORA_INIT_STATE["initialized"]:
                # Participant already up (this SDK or a prior init) — reuse it.
                self._did_init = False
                return
            try:
                self._cora.init(
                    domain_id=self._domain_id,
                    participant_name=self._participant_name,
                    use_shared_memory=self._use_shared_memory,
                    use_udp=self._use_udp,
                )
            except Exception as e:
                # A second init in the same process raises; treat as reuse.
                self._logger.warning(
                    f"[CLIENT] cora.init reported '{e}'; assuming the DDS "
                    "participant is already initialized and reusing it."
                )
                _CORA_INIT_STATE["initialized"] = True
                _CORA_INIT_STATE["owned_by_sdk"] = False
                _CORA_INIT_STATE["cora"] = self._cora
                self._did_init = False
                return

            _CORA_INIT_STATE["initialized"] = True
            _CORA_INIT_STATE["owned_by_sdk"] = True
            _CORA_INIT_STATE["cora"] = self._cora
            self._did_init = True

    def _close_transport(self) -> None:
        async_lock = getattr(self, "_async_route_lock", None)
        if async_lock is not None:
            with async_lock:
                self._async_route_closed = True
                for state in getattr(self, "_async_route_states", {}).values():
                    state["pending"] = None

        with self._rpc_clients_lock:
            clients = list(self._rpc_clients.values())
            self._rpc_clients.clear()

        # Drop pybind RPCClient references outside the cache lock so their C++
        # destructors run before the backend object reaches interpreter teardown.
        clients.clear()

        with _CORA_INIT_LOCK:
            _CORA_ACTIVE_BACKENDS.discard(self)
            if self._shutdown_on_close:
                _CORA_INIT_STATE["shutdown_requested"] = True
            should_shutdown = (
                _CORA_INIT_STATE["shutdown_requested"] and not _CORA_ACTIVE_BACKENDS
            )

        if should_shutdown:
            cora = _take_owned_cora_for_shutdown()
            if cora is not None:
                try:
                    cora.shutdown()
                finally:
                    self._did_init = False

    # ------------------------------------------------------------------
    # RPC helpers
    # ------------------------------------------------------------------
    def _wait_rpc_server_matched(self, client, service_name: str) -> bool:
        deadline = time.monotonic() + self._discovery_timeout_s
        while time.monotonic() < deadline:
            try:
                if int(getattr(client, "matched_servers", 0)) > 0:
                    return True
            except Exception:
                return False
            time.sleep(0.02)

        self._logger.warning(
            f"[CLIENT] DDS RPC service not matched before first call: {service_name}"
        )
        return False

    @staticmethod
    def _rpc_server_is_matched(client) -> bool:
        try:
            return int(getattr(client, "matched_servers", 0)) > 0
        except Exception:
            return False

    def _get_rpc_client_with_status(self, method: str, request_type, response_type):
        """Return ``(client, created)`` for retry/discovery decisions."""
        service_name = self._route_service_name(method)
        with self._rpc_clients_lock:
            client = self._rpc_clients.get(service_name)
            created = client is None
            if created:
                client = self._cora.RPCClient(
                    service_name,
                    request_type,
                    response_type,
                    default_timeout_ms=self._default_timeout_ms,
                )
                self._rpc_clients[service_name] = client
                self._wait_rpc_server_matched(client, service_name)
            return client, created

    def _get_rpc_client(self, method: str, request_type, response_type):
        client, _ = self._get_rpc_client_with_status(
            method, request_type, response_type
        )
        return client

    def _check_response_header(self, resp) -> None:
        header = self._get_field(resp, "header")
        error_code = int(self._get_field(header, "error_code"))
        if error_code != 0:
            error_message = str(self._get_field(header, "error_message"))
            raise DdsRouteError(error_code, error_message)

    @retry_rpc
    def _call_route(
        self,
        method: str,
        request_type,
        response_type,
        req,
        timeout_ms: int | None = None,
    ):
        """Call a dds_route_node RPC and return the unwrapped payload.

        Raises ``cora.RPCError`` on transport failure (timeout/unavailable) and
        ``DdsRouteError`` on a non-zero response header. Both are part of
        ``_TransportError`` so callers / base loops handle them uniformly.
        """
        client, _ = self._get_rpc_client_with_status(
            method, request_type, response_type
        )
        effective_timeout_ms = timeout_ms or self._default_timeout_ms
        resp = client.call(req, timeout_ms=effective_timeout_ms)
        self._check_response_header(resp)
        return self._get_field(resp, "response")

    def _call_route_async_latest(
        self,
        method: str,
        request_type,
        response_type,
        req,
        timeout_ms: int | None = None,
    ) -> bool:
        """Submit an async route request with per-service latest-wins queuing.

        The return value means the request was sent or accepted into the single
        pending slot.  Route-level acceptance is observed asynchronously and
        logged; callers that require a per-command result must use
        :meth:`_call_route` instead.
        """
        service_name = self._route_service_name(method)
        effective_timeout_ms = timeout_ms or self._default_timeout_ms

        with self._async_route_lock:
            if self._async_route_closed:
                return False

        client = self._get_rpc_client(method, request_type, response_type)
        call = (client, req, effective_timeout_ms)

        with self._async_route_lock:
            if self._async_route_closed:
                return False
            state = self._async_route_states.setdefault(
                service_name,
                {"in_flight": False, "pending": None, "last_error": None},
            )
            if bool(state["in_flight"]):
                state["pending"] = call
                return True
            state["in_flight"] = True

        return self._send_async_route(service_name, call)

    def _send_async_route(
        self, service_name: str, call: tuple[object, object, int]
    ) -> bool:
        client, req, timeout_ms = call

        def on_response(resp, error_code, error_message) -> None:
            self._finish_async_route(
                service_name,
                resp=resp,
                error_code=error_code,
                error_message=error_message,
            )

        try:
            client.call_async(req, on_response, timeout_ms=timeout_ms)
            return True
        except Exception as error:
            self._finish_async_route(service_name, immediate_error=error)
            return False

    def _finish_async_route(
        self,
        service_name: str,
        *,
        resp=None,
        error_code: int = 0,
        error_message: str = "",
        immediate_error: BaseException | None = None,
    ) -> None:
        error_key: str | None = None
        log_message: str | None = None

        if immediate_error is not None:
            error_key = f"send:{type(immediate_error).__name__}:{immediate_error}"
            log_message = (
                f"[CLIENT] DDS async RPC send failed for {service_name}: "
                f"{immediate_error}"
            )
        elif int(error_code) != 0:
            error_key = f"transport:{int(error_code)}:{error_message}"
            log_message = (
                f"[CLIENT] DDS async RPC failed for {service_name}: "
                f"error_code={int(error_code)}, message={error_message}"
            )
        elif resp is None:
            error_key = "transport:empty-response"
            log_message = f"[CLIENT] DDS async RPC returned no response: {service_name}"
        else:
            try:
                self._check_response_header(resp)
                payload = self._get_field(resp, "response")
                if hasattr(payload, "accepted") and not bool(
                    self._get_field(payload, "accepted")
                ):
                    message = str(getattr(payload, "message", "command rejected"))
                    error_key = f"rejected:{message}"
                    log_message = (
                        f"[CLIENT] DDS async command rejected by {service_name}: "
                        f"{message}"
                    )
            except Exception as error:
                error_key = f"response:{type(error).__name__}:{error}"
                log_message = (
                    f"[CLIENT] DDS async RPC response error for {service_name}: {error}"
                )

        next_call = None
        should_log = False
        with self._async_route_lock:
            state = self._async_route_states.get(service_name)
            if state is None:
                return
            if error_key != state["last_error"]:
                state["last_error"] = error_key
                should_log = error_key is not None

            if self._async_route_closed:
                state["pending"] = None
                state["in_flight"] = False
            else:
                next_call = state["pending"]
                state["pending"] = None
                state["in_flight"] = next_call is not None

        if should_log and log_message is not None:
            self._logger.warning(log_message)
        if next_call is not None:
            self._send_async_route(service_name, next_call)

    @abstractmethod
    def _get_firmware_info_once(self):  # pragma: no cover - re-declared for clarity
        raise NotImplementedError
