from __future__ import annotations

import ipaddress
import socket

from abc import abstractmethod

import grpc

from .base import BaseBackend


class GrpcBaseBackend(BaseBackend):
    """Common gRPC transport for backends.

    Owns the gRPC channel lifecycle (creation, readiness wait, close), the
    ``x-client-id`` metadata, and the host/port target. Concrete backends only
    need to provide the service stub via :meth:`_create_stub` and the
    service-specific RPC mappings.
    """

    # gRPC raises grpc.RpcError on RPC failures; the transport-neutral lifecycle
    # in BaseBackend catches this type via the _TransportError hook.
    _TransportError: type[BaseException] = grpc.RpcError

    def __init__(
        self,
        host: str = "localhost",
        port: int = 50071,
        arm_dof: int = 7,
        *,
        rpc_retry_count: int = 1,
        source_name: str = "default",
        client_name: str | None = None,
        client_instance_id: str | None = None,
    ):
        if not isinstance(port, int) or not (0 < port < 65536):
            raise ValueError(f"Invalid port: {port}")

        if not isinstance(host, str) or not host:
            raise ValueError(f"Invalid host: {host}")

        try:
            ipaddress.ip_address(host)
        except ValueError:
            try:
                socket.getaddrinfo(host, None)
            except socket.gaierror as e:
                raise ValueError(f"Invalid host: {host}") from e

        if int(rpc_retry_count) < 0:
            raise ValueError("rpc_retry_count must be non-negative")

        self._host = host
        self._port = port
        self._target = f"{host}:{port}"
        self._rpc_retry_count = int(rpc_retry_count)
        self._rpc_retry_delay_s = 0.1

        super().__init__(
            arm_dof=arm_dof,
            source_name=source_name,
            client_name=client_name,
            client_instance_id=client_instance_id,
        )

    @abstractmethod
    def _create_stub(self, channel):
        """Build the service stub bound to the given channel."""
        raise NotImplementedError

    def _connect_transport(self) -> None:
        self._md = (("x-client-id", self._client_id),)

        self._channel = grpc.insecure_channel(self._target)
        self._stub = self._create_stub(self._channel)

        try:
            grpc.channel_ready_future(self._channel).result(timeout=3.0)
        except grpc.FutureTimeoutError as e:
            self._channel.close()
            raise ConnectionError(f"Timeout connecting to {self._target}") from e
        except grpc.RpcError as e:
            self._channel.close()
            raise ConnectionError(f"Failed to connect to {self._target}: {e}") from e

    def _close_transport(self) -> None:
        self._channel.close()

    def _is_retryable_rpc_error(self, error: BaseException) -> bool:
        code_fn = getattr(error, "code", None)
        details_fn = getattr(error, "details", None)
        if not callable(code_fn):
            return False

        code = code_fn()
        if code in {
            grpc.StatusCode.DEADLINE_EXCEEDED,
            grpc.StatusCode.UNAVAILABLE,
            grpc.StatusCode.INTERNAL,
            grpc.StatusCode.UNKNOWN,
        }:
            return True

        # Compatibility with arm_grpc_route versions that mapped a transient
        # control-authority DDS failure to FAILED_PRECONDITION.
        details = details_fn() if callable(details_fn) else ""
        return (
            code == grpc.StatusCode.FAILED_PRECONDITION
            and details == "control authority unavailable"
        )

    def _is_retryable_renew_error(self, error: BaseException) -> bool:
        return GrpcBaseBackend._is_retryable_rpc_error(self, error)
