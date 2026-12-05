class AirbotSdkError(Exception):
    """Base exception for arm_p7_sdk."""


class ConnectionInitError(AirbotSdkError):
    """Raised when the gRPC channel or stub cannot be initialized."""


class UnsupportedOperationError(AirbotSdkError):
    """Raised when an operation is not supported by the current backend."""


class ClientNameConflictError(AirbotSdkError):
    """Raised when another live process has registered the same client name."""


class BackendNotReadyError(AirbotSdkError):
    """Raised when backend is not ready or service is unavailable."""


class ProtocolImportError(AirbotSdkError):
    """Raised when generated protobuf modules cannot be imported."""
