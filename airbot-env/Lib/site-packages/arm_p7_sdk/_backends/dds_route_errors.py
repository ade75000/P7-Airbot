from __future__ import annotations

"""Error helpers for the CORA DDS route backend.

This module is intentionally free of any ``cora`` import so it can be loaded by
the transport-neutral parts of the SDK without pulling in the private CORA SDK.
"""


# RPCResponseHeader.error_code values returned by dds_route_node.
# Mirrors the gRPC status-style codes used by arm-grpc-route.
DDS_ROUTE_ERROR_OK = 0
DDS_ROUTE_ERROR_INVALID_ARGUMENT = -2
DDS_ROUTE_ERROR_FAILED_PRECONDITION = -3
DDS_ROUTE_ERROR_PERMISSION_DENIED = -4
DDS_ROUTE_ERROR_RESOURCE_EXHAUSTED = -5
DDS_ROUTE_ERROR_INTERNAL = -6
DDS_ROUTE_ERROR_ALREADY_EXISTS = -7

DDS_ROUTE_ERROR_NAMES: dict[int, str] = {
    DDS_ROUTE_ERROR_OK: "OK",
    DDS_ROUTE_ERROR_INVALID_ARGUMENT: "INVALID_ARGUMENT",
    DDS_ROUTE_ERROR_FAILED_PRECONDITION: "FAILED_PRECONDITION",
    DDS_ROUTE_ERROR_PERMISSION_DENIED: "PERMISSION_DENIED",
    DDS_ROUTE_ERROR_RESOURCE_EXHAUSTED: "RESOURCE_EXHAUSTED",
    DDS_ROUTE_ERROR_INTERNAL: "INTERNAL/UNAVAILABLE",
    DDS_ROUTE_ERROR_ALREADY_EXISTS: "ALREADY_EXISTS",
}


def dds_route_error_name(error_code: int) -> str:
    """Return a human-readable name for a DDS route error code."""
    return DDS_ROUTE_ERROR_NAMES.get(int(error_code), f"UNKNOWN({int(error_code)})")


class DdsRouteError(Exception):
    """Raised when a dds_route_node RPC returns a non-zero response header.

    This mirrors the role of ``grpc.RpcError`` for the gRPC backend: it signals
    a transport/route level failure (as opposed to an application-level
    ``accepted=False`` payload). The transport-neutral lifecycle in
    ``BaseBackend`` catches it via the ``_TransportError`` hook.
    """

    def __init__(self, error_code: int, error_message: str = "") -> None:
        self.error_code = int(error_code)
        self.error_message = error_message or ""
        self.error_name = dds_route_error_name(self.error_code)
        super().__init__(f"{self.error_name} ({self.error_code}): {self.error_message}")
