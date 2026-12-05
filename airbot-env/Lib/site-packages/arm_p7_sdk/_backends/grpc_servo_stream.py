from __future__ import annotations

import queue
import threading
import time

from collections.abc import Iterator
from typing import Any

import grpc

from .._internal.airbot_proto import fsm_service_v2_pb2 as pb


class GrpcServoCommandStream:
    """One persistent latest-wins servo command stream."""

    _STOP = object()

    def __init__(
        self,
        stub: Any,
        metadata: tuple[tuple[str, str], ...],
        client_id: str,
        lease_id: int,
        session_id: str,
        mode: int,
        open_timeout_s: float,
    ) -> None:
        self.client_id = client_id
        self.lease_id = lease_id
        self.session_id = session_id
        self.mode = mode

        self._requests: queue.Queue[object] = queue.Queue(maxsize=1)
        self._state_lock = threading.Lock()
        self._closing = threading.Event()
        self._opened = threading.Event()
        self._closed = threading.Event()
        self._sequence = 0
        self._last_timestamp_ns = 0
        self._last_status: pb.ServoStreamStatus | None = None
        self._error: str | None = None

        self._requests.put_nowait(
            pb.ServoStreamRequest(
                type=pb.SERVO_STREAM_REQUEST_TYPE_OPEN,
                client_id=client_id,
                lease_id=lease_id,
                session_id=session_id,
                mode=mode,
            )
        )
        self._call = stub.StreamServoCommands(
            self._request_iterator(),
            metadata=metadata,
        )
        self._response_thread = threading.Thread(
            target=self._read_responses,
            name="arm-p7-servo-stream",
            daemon=True,
        )
        self._response_thread.start()

        if not self._opened.wait(timeout=max(float(open_timeout_s), 0.1)):
            self.close()
            raise TimeoutError("timed out opening servo command stream")

        with self._state_lock:
            error = self._error
        if error is not None:
            self.close()
            raise RuntimeError(error)

    @property
    def error(self) -> str | None:
        with self._state_lock:
            return self._error

    @property
    def last_status(self) -> pb.ServoStreamStatus | None:
        with self._state_lock:
            if self._last_status is None:
                return None
            status = pb.ServoStreamStatus()
            status.CopyFrom(self._last_status)
            return status

    def is_healthy(self) -> bool:
        with self._state_lock:
            return (
                self._opened.is_set()
                and not self._closing.is_set()
                and not self._closed.is_set()
                and self._error is None
            )

    def send_joint(
        self,
        positions: list[float],
        current_threshold: list[float],
    ) -> bool:
        if self.mode != pb.SERVO_CONTROL_MODE_JOINT:
            return False
        return self._send_target(
            joint_pos=positions,
            current_threshold=current_threshold,
        )

    def send_pose(
        self,
        pose: list[float],
        velocity: list[float],
        current_threshold: list[float],
    ) -> bool:
        if self.mode != pb.SERVO_CONTROL_MODE_CARTESIAN_POSE:
            return False
        return self._send_target(
            pose=pose,
            velocity=velocity,
            current_threshold=current_threshold,
        )

    def close(self) -> None:
        if self._closing.is_set():
            return

        self._closing.set()
        self._offer(self._STOP)
        cancel = getattr(self._call, "cancel", None)
        if callable(cancel):
            cancel()
        if (
            self._response_thread.is_alive()
            and self._response_thread is not threading.current_thread()
        ):
            self._response_thread.join(timeout=1.0)

    def _send_target(self, **target: Any) -> bool:
        with self._state_lock:
            if (
                not self._opened.is_set()
                or self._closing.is_set()
                or self._closed.is_set()
                or self._error is not None
            ):
                return False
            self._sequence += 1
            timestamp_ns = max(time.time_ns(), self._last_timestamp_ns + 1)
            self._last_timestamp_ns = timestamp_ns
            request = pb.ServoStreamRequest(
                type=pb.SERVO_STREAM_REQUEST_TYPE_COMMAND,
                sequence=self._sequence,
                timestamp_ns=timestamp_ns,
                **target,
            )

        return self._offer(request)

    def _offer(self, request: object) -> bool:
        while True:
            if request is not self._STOP and self._closing.is_set():
                return False
            try:
                self._requests.put_nowait(request)
                return True
            except queue.Full:
                if request is not self._STOP and self._closing.is_set():
                    return False
                try:
                    self._requests.get_nowait()
                except queue.Empty:
                    continue

    def _request_iterator(self) -> Iterator[pb.ServoStreamRequest]:
        while True:
            request = self._requests.get()
            if request is self._STOP:
                return
            if isinstance(request, pb.ServoStreamRequest):
                yield request

    def _read_responses(self) -> None:
        received_open_status = False
        try:
            for status in self._call:
                copied_status = pb.ServoStreamStatus()
                copied_status.CopyFrom(status)
                with self._state_lock:
                    self._last_status = copied_status
                    if not status.accepted:
                        self._error = status.message or "servo command stream rejected"

                if not received_open_status:
                    received_open_status = True
                    self._opened.set()
                if not status.accepted:
                    break
        except grpc.RpcError as error:
            if not self._closing.is_set():
                details = error.details() or str(error)
                with self._state_lock:
                    self._error = details
        except Exception as error:
            if not self._closing.is_set():
                with self._state_lock:
                    self._error = str(error)
        finally:
            if not received_open_status and not self._closing.is_set():
                with self._state_lock:
                    if self._error is None:
                        self._error = "servo command stream closed before open status"
            self._opened.set()
            self._closed.set()
