from dataclasses import asdict, dataclass
import json
import math
import os
import select
import sys
import termios
import threading
import time
import tty

import grpc

from arm_p7_sdk import ARM_JOINT_LIMITS, AirbotClient, Controller, JointMoveOptions

from ._entry import (
    EXAMPLE_BLOCKING_TIMEOUT_MS,
    make_example_client_from_options,
    simple_example,
)

ARM_DOF = 7
DEFAULT_REPLAY_EFFORT = 8.0
DEFAULT_RECORD_HZ = 250.0
DEFAULT_REPLAY_HZ = 100.0


def clamp_arm_joints(positions) -> tuple[list[float], int]:
    if len(positions) != ARM_DOF:
        raise RuntimeError(
            f"Trajectory point arm_pos length={len(positions)} does not match required joint count={ARM_DOF}"
        )

    clamped: list[float] = []
    clamp_count = 0
    for idx, (value, (min_v, max_v)) in enumerate(zip(positions, ARM_JOINT_LIMITS)):
        joint_value = float(value)
        if not math.isfinite(joint_value):
            raise RuntimeError(
                f"Trajectory point arm_pos joint[{idx}] is not finite: {value!r}"
            )

        bounded = max(min_v, min(joint_value, max_v))
        if bounded != joint_value:
            clamp_count += 1
        clamped.append(bounded)

    return clamped, clamp_count


def has_end_effector(client: AirbotClient) -> bool:
    try:
        eef_mode = client.get_eef_mode()
    except Exception:
        eef_mode = None
    if eef_mode is not None:
        return bool(eef_mode.get("has_eef", False))

    try:
        firmware = client.get_firmware_info()
    except Exception:
        return False
    if firmware is None:
        return False

    eef_type = firmware.eef_type.strip().lower()
    return bool(eef_type and eef_type != "none")


@dataclass
class TrajectoryPoint:
    timestamp: float
    arm_pos: list[float]
    arm_vel: list[float]
    arm_eff: list[float]
    eef_pos: list[float]
    eef_vel: list[float]
    eef_eff: list[float]

    def to_dict(self) -> dict:
        return asdict(self)


class Recorder:
    def __init__(
        self,
        client: AirbotClient,
        motion_timeout_ms: int = EXAMPLE_BLOCKING_TIMEOUT_MS,
    ):
        self.client = client
        self.motion_timeout_ms = int(motion_timeout_ms)
        self._thread = None
        self._stop_evt = threading.Event()
        self._lock = threading.Lock()
        self.points: list[TrajectoryPoint] = []
        self.rate = 100
        self.interval = 0.01
        self.save_path: str | None = None
        self._control_acquired = False
        self._has_eef = False
        self._eef_dof = 0
        self._eef_unavailable_warned = False

    @property
    def recording(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def start(self, rate: int, save_path: str) -> bool:
        if self.recording:
            return False
        if rate <= 0:
            raise ValueError("record rate must be positive")

        ok = self.client.acquire_control(lease_ms=60000, renew_period_s=2.0)
        if not ok:
            raise RuntimeError("Failed to acquire control")
        self._control_acquired = True

        if not self.client.enter_gravity_compensation_mode():
            raise RuntimeError("Failed to enter gravity compensation mode")

        self._has_eef = has_end_effector(self.client)
        self._eef_dof = 0
        self._eef_unavailable_warned = False
        if not self._has_eef:
            print("[Recorder] No EEF detected; recording arm joints only.")

        self.rate = int(rate)
        self.interval = 1.0 / float(self.rate)
        self.save_path = save_path

        with self._lock:
            self.points = []

        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._record_loop, daemon=True)
        self._thread.start()
        return True

    def stop(self):
        if not self.recording:
            return None

        self._stop_evt.set()
        self._thread.join(timeout=2.0)
        self._thread = None

        try:
            self.client.return_zero(timeout_ms=self.motion_timeout_ms)
        except Exception as e:
            print(f"[Recorder] return_zero failed: {e}")

        self._safe_release_control()
        self._save_to_json()
        with self._lock:
            return list(self.points)

    def _record_loop(self):
        next_t = time.monotonic()
        try:
            while not self._stop_evt.is_set():
                arm_state = self.client.get_arm_joint_state()
                if arm_state is None:
                    time.sleep(0.01)
                    continue
                if len(arm_state.angles) != ARM_DOF:
                    time.sleep(0.01)
                    continue

                eef_pos: list[float] = []
                eef_vel: list[float] = []
                eef_eff: list[float] = []
                if self._has_eef:
                    eef_state = self.client.get_eef_joint_state()
                    if eef_state is None:
                        if not self._eef_unavailable_warned:
                            print(
                                "[Recorder] EEF state unavailable; "
                                "continuing with arm-only samples."
                            )
                            self._eef_unavailable_warned = True
                    else:
                        eef_pos = list(eef_state.eef_pos)
                        eef_vel = list(eef_state.eef_vel)
                        eef_eff = list(eef_state.eef_eff)
                        self._eef_dof = max(self._eef_dof, len(eef_pos))

                point = TrajectoryPoint(
                    timestamp=time.time(),
                    arm_pos=list(arm_state.angles),
                    arm_vel=list(arm_state.velocities),
                    arm_eff=list(arm_state.efforts),
                    eef_pos=eef_pos,
                    eef_vel=eef_vel,
                    eef_eff=eef_eff,
                )
                with self._lock:
                    self.points.append(point)

                next_t += self.interval
                sleep_s = next_t - time.monotonic()
                if sleep_s > 0:
                    time.sleep(sleep_s)
                else:
                    next_t = time.monotonic()
        except Exception as e:
            print(f"[Recorder] record loop error: {e}")

    def _safe_release_control(self):
        if self._control_acquired:
            try:
                self.client.switch_controller(Controller.idle)
            except Exception as e:
                print(f"[Recorder] switch idle failed: {e}")

            try:
                self.client.release_control()
            except Exception as e:
                print(f"[Recorder] release_control failed: {e}")
            finally:
                self._control_acquired = False

    def _save_to_json(self):
        with self._lock:
            if not self.points:
                return
            points_copy = [point.to_dict() for point in self.points]

        data = {
            "info": {
                "joints": ARM_DOF,
                "rate": self.rate,
                "points": len(points_copy),
                "time": time.strftime("%Y-%m-%d %H:%M:%S"),
                "has_eef": self._has_eef,
                "eef_dof": self._eef_dof,
            },
            "data": points_copy,
        }

        assert self.save_path is not None
        os.makedirs(os.path.dirname(self.save_path) or ".", exist_ok=True)
        tmp_path = self.save_path + ".tmp"
        with open(tmp_path, "w") as f:
            json.dump(data, f, indent=2)
        os.replace(tmp_path, self.save_path)
        print(f"[Recorder] Saved {len(points_copy)} points to {self.save_path}")


class Replayer:
    def __init__(
        self,
        client: AirbotClient,
        replay_hz: float = DEFAULT_REPLAY_HZ,
        replay_speed: float = 1.0,
    ):
        if replay_hz <= 0.0:
            raise ValueError("replay_hz must be positive")
        if replay_speed <= 0.0:
            raise ValueError("replay_speed must be positive")

        self.client = client
        self._thread = None
        self._stop_evt = threading.Event()
        self._run_evt = threading.Event()
        self._cleanup_lock = threading.Lock()
        self._recover_lock = threading.Lock()
        self.trajectory: list[TrajectoryPoint] = []
        self.current_index = 0
        self.options = JointMoveOptions(blocking=False)
        self._control_acquired = False
        self._desired_controller = Controller.servo_control
        self.debug = False
        self._last_controller = None
        self.replay_hz = float(replay_hz)
        self.replay_speed = float(replay_speed)

    @property
    def playing(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    @property
    def paused(self) -> bool:
        return self.playing and not self._run_evt.is_set()

    def load_trajectory(self, file_path: str) -> bool:
        with open(file_path) as f:
            data = json.load(f)

        joints = int(data.get("info", {}).get("joints", ARM_DOF))
        if joints != ARM_DOF:
            raise RuntimeError(
                f"Trajectory joints={joints} does not match required joint count={ARM_DOF}"
            )

        trajectory: list[TrajectoryPoint] = []
        clamped_points = 0
        clamped_joints = 0
        for raw_point in data.get("data", []):
            arm_pos, clamp_count = clamp_arm_joints(raw_point["arm_pos"])
            if clamp_count:
                clamped_points += 1
                clamped_joints += clamp_count
            trajectory.append(
                TrajectoryPoint(
                    timestamp=raw_point["timestamp"],
                    arm_pos=arm_pos,
                    arm_vel=raw_point["arm_vel"],
                    arm_eff=raw_point["arm_eff"],
                    eef_pos=raw_point.get("eef_pos", []),
                    eef_vel=raw_point.get("eef_vel", []),
                    eef_eff=raw_point.get("eef_eff", []),
                )
            )

        if not trajectory:
            raise RuntimeError("Trajectory file is empty")

        self.trajectory = trajectory
        self.current_index = 0
        if clamped_points:
            print(
                "[Replayer] Clamped "
                f"{clamped_joints} joint value(s) in {clamped_points} "
                "trajectory point(s) to SDK arm joint limits."
            )
        return True

    def start(self, file_path: str):
        if self.playing:
            return False

        self.load_trajectory(file_path)
        if not self._recover_control(force=True):
            raise RuntimeError("Failed to acquire control for replay")

        self.client.set_arm_speed([math.pi * 2] * ARM_DOF)
        self._stop_evt.clear()
        self._run_evt.set()
        self._thread = threading.Thread(target=self._playback_loop, daemon=True)
        self._thread.start()
        print(
            f"[Replayer] replay started: {len(self.trajectory)} points, "
            f"duration={self._trajectory_duration():.3f}s, "
            f"control_hz={self.replay_hz:g}, speed={self.replay_speed:g}x"
        )
        return True

    def stop(self):
        if not self.playing:
            self.current_index = 0
            self._safe_release_control()
            return True

        self._stop_evt.set()
        self._run_evt.set()
        self._thread.join(timeout=2.0)
        self._thread = None
        self.current_index = 0
        self._safe_release_control()
        return True

    def pause(self):
        if self.playing:
            self._run_evt.clear()
            print(f"[Replayer] replay paused at point {self.current_index}")
            return True
        return False

    def resume(self):
        if self.playing:
            self._run_evt.set()
            print(f"[Replayer] replay resumed at point {self.current_index}")
            return True
        return False

    def _safe_release_control(self):
        with self._cleanup_lock:
            if self._control_acquired:
                try:
                    self.client.switch_controller(Controller.idle)
                except Exception as e:
                    print(f"[Replayer] switch idle failed: {e}")

                try:
                    self.client.release_control()
                except Exception as e:
                    print(f"[Replayer] release_control failed: {e}")
                finally:
                    self._control_acquired = False
                    self._last_controller = None

    def _backend(self):
        return getattr(self.client, "_backend", self.client)

    def _lease_present(self) -> bool:
        return getattr(self._backend(), "_lease_id", None) is not None

    def _dbg_state(self, tag: str):
        if not self.debug:
            return
        st = None
        try:
            st = self.client.get_service_state()
        except Exception:
            pass
        print(
            f"[DBG] {tag} idx={self.current_index} "
            f"lease_id={getattr(self._backend(), '_lease_id', None)} state={st}"
        )

    def _recover_control(self, force: bool = False) -> bool:
        with self._recover_lock:
            if self._stop_evt.is_set():
                return False

            if force or not self._lease_present():
                ok = self.client.acquire_control(lease_ms=60000, renew_period_s=2.0)
                if not ok:
                    self._dbg_state("recover: acquire failed")
                    return False
                self._control_acquired = True
                self._last_controller = None

            if force or self._last_controller != self._desired_controller:
                ok = self.client.switch_controller(self._desired_controller)
                if not ok:
                    self._dbg_state("recover: switch_controller failed")
                    return False
                self._last_controller = self._desired_controller

            self._dbg_state("recover: ok")
            return True

    def _is_no_controller_error(self, exc: Exception) -> bool:
        msg = str(exc).lower()
        if "no controller acquired" in msg:
            return True
        if isinstance(exc, grpc.RpcError):
            try:
                details = (exc.details() or "").lower()
                if "no controller acquired" in details:
                    return True
            except Exception:
                pass
        return False

    def _trajectory_duration(self) -> float:
        if len(self.trajectory) < 2:
            return 0.0
        return max(0.0, self.trajectory[-1].timestamp - self.trajectory[0].timestamp)

    def _sample_trajectory_at(
        self,
        elapsed_s: float,
        cursor: int,
    ) -> tuple[TrajectoryPoint, int]:
        if elapsed_s <= 0.0 or len(self.trajectory) == 1:
            return self.trajectory[0], 0

        target_ts = self.trajectory[0].timestamp + elapsed_s
        if target_ts >= self.trajectory[-1].timestamp:
            return self.trajectory[-1], len(self.trajectory) - 1

        cursor = max(0, min(cursor, len(self.trajectory) - 2))
        while (
            cursor + 1 < len(self.trajectory)
            and self.trajectory[cursor + 1].timestamp < target_ts
        ):
            cursor += 1

        start = self.trajectory[cursor]
        end = self.trajectory[cursor + 1]
        segment_s = end.timestamp - start.timestamp
        if segment_s <= 0.0:
            return end, cursor + 1

        alpha = max(0.0, min(1.0, (target_ts - start.timestamp) / segment_s))
        arm_pos = [
            start_value + (end_value - start_value) * alpha
            for start_value, end_value in zip(start.arm_pos, end.arm_pos)
        ]
        return (
            TrajectoryPoint(
                timestamp=target_ts,
                arm_pos=arm_pos,
                arm_vel=[],
                arm_eff=[],
                eef_pos=[],
                eef_vel=[],
                eef_eff=[],
            ),
            cursor,
        )

    def _playback_loop(self):
        try:
            duration_s = self._trajectory_duration()
            period_s = 1.0 / self.replay_hz
            start_mono = time.monotonic()
            next_send_mono = start_mono
            pause_started = None
            cursor = 0

            while not self._stop_evt.is_set():
                if not self._run_evt.is_set():
                    if pause_started is None:
                        pause_started = time.monotonic()
                    time.sleep(0.01)
                    continue

                if pause_started is not None:
                    paused_s = time.monotonic() - pause_started
                    start_mono += paused_s
                    next_send_mono += paused_s
                    pause_started = None

                elapsed_s = (time.monotonic() - start_mono) * self.replay_speed
                if elapsed_s >= duration_s:
                    self.current_index = len(self.trajectory) - 1
                    self.execute_point(self.trajectory[-1])
                    self.current_index = len(self.trajectory)
                    break

                point, cursor = self._sample_trajectory_at(elapsed_s, cursor)
                self.current_index = cursor

                if self.current_index % 200 == 0:
                    self._dbg_state("periodic")

                self.execute_point(point)

                next_send_mono += period_s
                sleep_s = next_send_mono - time.monotonic()
                if sleep_s > 0.0:
                    time.sleep(sleep_s)
                else:
                    next_send_mono = time.monotonic()

            if self.current_index >= len(self.trajectory):
                print("\n👋 replay 完成")

        except Exception as e:
            print(f"[Replayer] playback loop error: {e}")
        finally:
            self._safe_release_control()

    def execute_point(self, point: TrajectoryPoint):
        self.options.eff = [DEFAULT_REPLAY_EFFORT] * ARM_DOF

        if not self._lease_present() and not self._recover_control(force=True):
            raise RuntimeError("Lost lease and failed to reacquire")

        try:
            arm_pos, _ = clamp_arm_joints(point.arm_pos)
            ok = self.client.move_joint(arm_pos, self.options)
            if ok is False:
                raise RuntimeError("move_joint returned False")
            return
        except Exception as e:
            if self._is_no_controller_error(e) and self._recover_control(force=True):
                arm_pos, _ = clamp_arm_joints(point.arm_pos)
                ok_retry = self.client.move_joint(arm_pos, self.options)
                if ok_retry is False:
                    raise RuntimeError("move_joint retry returned False")
                return
            raise


class KeyboardReader:
    """Non-blocking single-key reader using only the standard library."""

    def __init__(self):
        self._fd = sys.stdin.fileno()
        self._old_settings = termios.tcgetattr(self._fd)
        self._stop_evt = threading.Event()
        self._lock = threading.Lock()
        self._last_key = None
        self._thread = None

    def start(self):
        tty.setcbreak(self._fd)
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self):
        while not self._stop_evt.is_set():
            rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
            if rlist:
                ch = sys.stdin.read(1)
                with self._lock:
                    self._last_key = ch

    def get_key(self):
        with self._lock:
            key = self._last_key
            self._last_key = None
            return key

    def stop(self):
        self._stop_evt.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=0.3)
        termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old_settings)


def print_instructions():
    print("控制指令:")
    print("  s - 开始录制")
    print("  e - 停止录制")
    print("  r - 开始回放")
    print("  p - 暂停回放")
    print("  c - 继续回放")
    print("  x - 停止回放")
    print("  q - 退出程序")


@simple_example(help="Example of recording and replaying arm movements.")
def run(
    host: str = "localhost",
    port: int = 50071,
    backend: str = "grpc",
    domain_id: int = 0,
    side: str = "none",
    participant_name: str = "",
    use_shared_memory: bool = True,
    use_udp: bool = True,
    default_timeout_ms: int = 3000,
    shutdown_on_close: bool = False,
    motion_timeout_ms: int = EXAMPLE_BLOCKING_TIMEOUT_MS,
    save_path: str = "./recorded_trajectory.json",
    record_hz: float = DEFAULT_RECORD_HZ,
    replay_hz: float = DEFAULT_REPLAY_HZ,
    replay_speed: float = 1.0,
):
    if record_hz <= 0.0:
        raise ValueError("record_hz must be positive")

    client = make_example_client_from_options(locals())
    save_path = os.path.abspath(save_path)
    recorder = Recorder(client, motion_timeout_ms=motion_timeout_ms)
    replayer = Replayer(client, replay_hz=replay_hz, replay_speed=replay_speed)

    if os.path.exists(save_path):
        os.remove(save_path)

    print_instructions()
    keyboard = KeyboardReader()
    keyboard.start()

    try:
        while True:
            key = keyboard.get_key()
            if key is None:
                time.sleep(0.02)
                continue

            if key == "s":
                if replayer.playing:
                    print("[Main] Replayer is playing. Stop it first.")
                else:
                    if recorder.start(
                        rate=max(1, int(round(record_hz))),
                        save_path=save_path,
                    ):
                        print("[Main] recording started")
            elif key == "e":
                if recorder.stop() is None:
                    print("[Main] Recorder is not recording.")
            elif key == "r":
                if recorder.recording:
                    print("[Main] Recorder is recording. Stop it first.")
                elif not os.path.exists(save_path):
                    print("[Main] No trajectory file to replay.")
                else:
                    if not replayer.start(save_path):
                        print("[Main] Replayer is already playing.")
            elif key == "p":
                if not replayer.pause():
                    print("[Main] Replayer is not playing.")
            elif key == "c":
                if not replayer.resume():
                    print("[Main] Replayer is not playing.")
            elif key == "x":
                if replayer.stop():
                    print("[Main] replay stopped")
            elif key == "q":
                break

            time.sleep(0.02)

    finally:
        keyboard.stop()
        try:
            if recorder.recording:
                recorder.stop()
        finally:
            try:
                if replayer.playing:
                    replayer.stop()
            finally:
                client.close()

    print("🎉 程序结束")
