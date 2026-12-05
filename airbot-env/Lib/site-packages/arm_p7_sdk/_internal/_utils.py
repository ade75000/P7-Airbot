from __future__ import annotations

import time
from dataclasses import field, fields
from functools import wraps
from typing import Any, Callable, ClassVar, TypeVar

import grpc

try:
    from typing import ParamSpec  # Python 3.10+
except ImportError:  # Python 3.8 / 3.9
    from typing_extensions import ParamSpec

P = ParamSpec("P")
R = TypeVar("R")


def retry_rpc(func: Callable[P, R]) -> Callable[P, R]:
    """Retry a synchronous RPC after a retryable transient failure.

    Backends provide ``_is_retryable_rpc_error(error)`` and may override
    ``_rpc_retry_count`` / ``_rpc_retry_delay_s``. The public default is one
    retry, while permanent application errors are raised immediately.
    """

    @wraps(func)
    def wrapper(self, *args: P.args, **kwargs: P.kwargs) -> R:  # type: ignore[misc]
        retry_count = max(int(getattr(self, "_rpc_retry_count", 1)), 0)
        retry_delay_s = max(float(getattr(self, "_rpc_retry_delay_s", 0.1)), 0.0)
        is_retryable = getattr(self, "_is_retryable_rpc_error", None)
        rpc_name = args[0] if args and isinstance(args[0], str) else func.__name__

        for attempt in range(retry_count + 1):
            try:
                return func(self, *args, **kwargs)
            except Exception as error:
                if (
                    attempt >= retry_count
                    or not callable(is_retryable)
                    or not is_retryable(error)
                ):
                    raise

                logger = getattr(self, "_logger", None)
                if logger is not None:
                    logger.warning(
                        f"[CLIENT] RPC {rpc_name} failed transiently: {error}; "
                        f"retrying ({attempt + 1}/{retry_count})"
                    )
                if retry_delay_s > 0:
                    time.sleep(retry_delay_s)

        raise RuntimeError("unreachable RPC retry state")

    return wrapper


def requires_control(
    *,
    auto_acquire: bool = True,
    return_on_fail: Any = False,
    allow_when_service_stopped: bool = False,
) -> Callable[[Callable[P, R]], Callable[P, R]]:
    """
    Decorator for AirbotClient instance methods that require exclusive control.
    - auto_acquire: if True, try to acquire control once when missing.
    - return_on_fail: what to return if control not available (default False).
    - allow_when_service_stopped: if False, will block control commands when service is not running.
    """

    def deco(func: Callable[P, R]) -> Callable[P, R]:
        @wraps(func)
        def wrapper(self, *args: P.args, **kwargs: P.kwargs) -> R:  # type: ignore[misc]
            if (not allow_when_service_stopped) and (
                hasattr(self, "is_service_running")
            ):
                if not self.is_service_running:
                    self._logger.warning(
                        f"[CLIENT] service stopped, reject: {func.__name__}"
                    )
                    return return_on_fail  # type: ignore[return-value]

            has_lease = getattr(self, "_lease_id", None) is not None
            if not has_lease and auto_acquire:
                try:
                    self.acquire_control()
                except Exception:
                    pass
                has_lease = getattr(self, "_lease_id", None) is not None

            if not has_lease:
                self._logger.warning(
                    f"[CLIENT] no control lease, reject: {func.__name__}"
                )
                return return_on_fail  # type: ignore[return-value]

            try:
                return func(self, *args, **kwargs)
            except grpc.RpcError as e:
                if e.code() in (
                    grpc.StatusCode.FAILED_PRECONDITION,
                    grpc.StatusCode.PERMISSION_DENIED,
                ):
                    self._logger.warning(
                        f"[CLIENT] lost control during {func.__name__}: {e.code()} - {e.details()}"
                    )
                    self._lease_id = None
                raise

        return wrapper

    return deco


def scalar(
    default: Any,
    *,
    min: float | int | None = None,
    max: float | int | None = None,
    doc: str = "",
) -> Any:
    return field(
        default=default, metadata={"kind": "scalar", "min": min, "max": max, "doc": doc}
    )


def vec(
    default_factory: Any,
    *,
    elem_min: float | None = None,
    elem_max: float | None = None,
    elem_limits: tuple[tuple[float | None, float | None], ...] | None = None,
    match_dof: bool = True,
    doc: str = "",
) -> Any:
    return field(
        default_factory=default_factory,
        metadata={
            "kind": "vec",
            "elem_min": elem_min,
            "elem_max": elem_max,
            "elem_limits": elem_limits,
            "match_dof": match_dof,
            "doc": doc,
        },
    )


def choice(default: str, *, values: tuple[str, ...], doc: str = "") -> Any:
    return field(
        default=default,
        metadata={"kind": "choice", "values": values, "doc": doc},
    )


class ValidatedDataclass:
    VALIDATE_ON_SET: ClassVar[bool] = True
    _READY_FIELD_NAME: ClassVar[str] = "_validated_ready"
    _CACHE_READY_NAME: ClassVar[str] = "_validated_cache_ready"
    _META_MAP_NAME: ClassVar[str] = "_validated_meta_map"
    _VEC_FIELDS_NAME: ClassVar[str] = "_validated_vec_fields"

    def __post_init__(self) -> None:
        object.__setattr__(self, self._READY_FIELD_NAME, False)

        self._build_validation_cache()
        self.validate()

        object.__setattr__(self, self._READY_FIELD_NAME, True)

    def __setattr__(self, name: str, value: Any) -> None:
        object.__setattr__(self, name, value)

        if not self.VALIDATE_ON_SET or name.startswith("_"):
            return
        if not getattr(self, self._READY_FIELD_NAME, False):
            return

        self._validate_field_fast(name)

    def validate(self) -> None:
        self._ensure_cache()
        meta_map: dict[str, dict[str, Any]] = getattr(self, self._META_MAP_NAME)
        for name in meta_map.keys():
            self._validate_field_fast(name)

    def _ensure_cache(self) -> None:
        if not getattr(self, self._CACHE_READY_NAME, False):
            self._build_validation_cache()

    def _build_validation_cache(self) -> None:
        meta_map: dict[str, dict[str, Any]] = {}
        vec_fields: list[str] = []

        for f in fields(self):
            meta = dict(f.metadata) if f.metadata else {}
            if not meta:
                continue
            meta_map[f.name] = meta
            if meta.get("kind") == "vec":
                vec_fields.append(f.name)

        object.__setattr__(self, self._META_MAP_NAME, meta_map)
        object.__setattr__(self, self._VEC_FIELDS_NAME, tuple(vec_fields))
        object.__setattr__(self, self._CACHE_READY_NAME, True)

    def _is_vec_name(self, name: str) -> bool:
        self._ensure_cache()
        vecs: tuple[str, ...] = getattr(self, self._VEC_FIELDS_NAME)
        return name in vecs

    def _validate_field_fast(self, name: str) -> None:
        self._ensure_cache()
        meta_map: dict[str, dict[str, Any]] = getattr(self, self._META_MAP_NAME)
        meta = meta_map.get(name)
        if not meta:
            return

        kind = meta.get("kind")
        value = getattr(self, name)

        if kind == "scalar":
            if isinstance(value, bool):
                return
            if not isinstance(value, (int, float)):
                raise TypeError(f"{name} must be int|float, got {type(value)}")

            min_v = meta.get("min")
            max_v = meta.get("max")
            if min_v is not None and value < min_v:
                raise ValueError(f"{name}={value} < min({min_v})")
            if max_v is not None and value > max_v:
                raise ValueError(f"{name}={value} > max({max_v})")
            return

        if kind == "vec":
            if not isinstance(value, list):
                raise TypeError(f"{name} must be list[float], got {type(value)}")

            if meta.get("match_dof") and len(value) != 7:
                raise ValueError(
                    f"{name} length must match arm_dof=7; got {len(value)}"
                )

            default_emin = meta.get("elem_min")
            default_emax = meta.get("elem_max")
            elem_limits = meta.get("elem_limits")
            for i, x in enumerate(value):
                if not isinstance(x, (int, float)):
                    raise TypeError(f"{name}[{i}] must be number, got {type(x)}")
                emin = default_emin
                emax = default_emax
                if elem_limits is not None and i < len(elem_limits):
                    emin, emax = elem_limits[i]
                if emin is not None and x < emin:
                    raise ValueError(f"{name}[{i}]={x} < min({emin})")
                if emax is not None and x > emax:
                    raise ValueError(f"{name}[{i}]={x} > max({emax})")
            return

        if kind == "choice":
            values = meta["values"]
            if value not in values:
                allowed = ", ".join(repr(item) for item in values)
                raise ValueError(f"{name} must be one of ({allowed}); got {value!r}")
            return


def _fmt_float(x: float, n_d: int = 4) -> str:
    return f"{x:.{n_d}f}"


def _fmt_seq(seq, n_d: int = 4, max_len: int = 10) -> str:
    """Pretty format for list/tuple of numbers."""
    n = len(seq)
    show = seq[:max_len]
    body = ", ".join(
        _fmt_float(v, n_d) if isinstance(v, (float, int)) else str(v) for v in show
    )
    if n > max_len:
        body += f", ... (+{n - max_len})"
    return f"({body})" if isinstance(seq, tuple) else f"[{body}]"
