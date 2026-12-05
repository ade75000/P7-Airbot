from dataclasses import dataclass
import math
import select
import signal
import sys
import termios
import threading
import time
import tty

from arm_p7_sdk import (
    AirbotClient,
    CartesianMoveOptions,
    CartesianPose,
    Controller,
    EEFControlMode,
    EEFMoveOptions,
)

from ._entry import make_example_client_from_options, simple_example

ARM_DOF = 7
CONTROL_HZ = 250.0
POSITION_KEY_BINDINGS = [("w", "s"), ("a", "d"), ("r", "f")]
ROTATION_KEY_BINDINGS = [("u", "j"), ("i", "k"), ("o", "l")]
DEFAULT_POS_STEP = 0.01
DEFAULT_ROT_STEP = math.radians(5.0)
POSITION_STEP_MIN = 0.001
POSITION_STEP_MAX = 0.05
ROTATION_STEP_MIN = math.radians(1.0)
ROTATION_STEP_MAX = math.radians(20.0)
EEF_MIN = 0.0
EEF_MAX = 90.0


def clamp(value, min_v, max_v):
    return max(min_v, min(value, max_v))


def parse_float_list(value: str) -> list[float]:
    items = [x.strip() for x in value.split(",") if x.strip()]
    if not items:
        return []
    return [float(x) for x in items]


def has_end_effector(client: AirbotClient) -> bool:
    eef_mode = client.get_eef_mode()
    if eef_mode is not None:
        return bool(eef_mode.get("has_eef", False))

    firmware = client.get_firmware_info()
    if firmware is None:
        return False

    eef_type = firmware.eef_type.strip().lower()
    return bool(eef_type and eef_type != "none")


def resolve_eef_dof(client: AirbotClient, *, fallback: int = 1) -> int:
    state = client.get_eef_joint_state()
    if state is not None and state.eef_pos:
        return len(state.eef_pos)
    return fallback


def expand_eef_values(values: list[float], eef_dof: int, name: str) -> list[float]:
    if len(values) == eef_dof:
        return list(values)
    if len(values) == 1:
        return [float(values[0])] * eef_dof
    raise ValueError(f"{name} must contain 1 value or exactly {eef_dof} values")


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def normalize_quaternion(
    orientation: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    qx, qy, qz, qw = orientation
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    return (qx / norm, qy / norm, qz / norm, qw / norm)


def quaternion_to_euler(
    orientation: tuple[float, float, float, float],
) -> tuple[float, float, float]:
    qx, qy, qz, qw = normalize_quaternion(orientation)

    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return (wrap_angle(roll), wrap_angle(pitch), wrap_angle(yaw))


def euler_to_quaternion(
    roll: float,
    pitch: float,
    yaw: float,
) -> tuple[float, float, float, float]:
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy
    return normalize_quaternion((qx, qy, qz, qw))


@dataclass
class PoseTargetState:
    position: list[float]
    rpy: list[float]
    eef: float
    pos_step: float = DEFAULT_POS_STEP
    rot_step: float = DEFAULT_ROT_STEP


class KeyboardReader:
    """Non-blocking single-key reader using only the standard library."""

    def __init__(self):
        self.running = True
        self._fd = sys.stdin.fileno()
        self._old_settings = termios.tcgetattr(self._fd)
        self._last_key = None
        self._lock = threading.Lock()
        self._setup_signal_handlers()

    def _setup_signal_handlers(self):
        signal.signal(signal.SIGINT, self._signal_handler)
        signal.signal(signal.SIGTERM, self._signal_handler)

    def _signal_handler(self, signum, frame):
        self.stop()
        sys.exit(0)

    def start(self):
        tty.setcbreak(self._fd)
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self):
        while self.running:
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
        self.running = False
        termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old_settings)


class KeyboardPoseController:
    def __init__(
        self,
        initial_pose: CartesianPose,
        initial_eef: float,
        enable_eef: bool,
    ):
        self.running = True
        self.enable_eef = enable_eef
        self.kbd = KeyboardReader()
        roll, pitch, yaw = quaternion_to_euler(initial_pose.orientation)
        self._initial_state = PoseTargetState(
            position=list(initial_pose.position),
            rpy=[roll, pitch, yaw],
            eef=initial_eef,
        )
        self.state = PoseTargetState(
            position=list(self._initial_state.position),
            rpy=list(self._initial_state.rpy),
            eef=self._initial_state.eef,
            pos_step=self._initial_state.pos_step,
            rot_step=self._initial_state.rot_step,
        )
        self._clamp()

    def show_values(self):
        print("-" * 48)
        print(
            "  position (m): "
            f"x={self.state.position[0]:.4f}, "
            f"y={self.state.position[1]:.4f}, "
            f"z={self.state.position[2]:.4f}"
        )
        print(
            "  rpy (deg):    "
            f"r={math.degrees(self.state.rpy[0]):.1f}, "
            f"p={math.degrees(self.state.rpy[1]):.1f}, "
            f"y={math.degrees(self.state.rpy[2]):.1f}"
        )
        if self.enable_eef:
            print(f"  eef(mm):      {self.state.eef:.2f}")
        print(
            "  step:         "
            f"pos={self.state.pos_step:.4f} m, "
            f"rot={math.degrees(self.state.rot_step):.1f} deg"
        )
        print("-" * 48)

    def print_instructions(self):
        print("\n=== Keyboard Pose Control ===")
        print("w/s : x +/-")
        print("a/d : y +/-")
        print("r/f : z +/-")
        print("u/j : roll +/-")
        print("i/k : pitch +/-")
        print("o/l : yaw +/-")
        if self.enable_eef:
            print("e/c : eef +/-")
        print("z/x : smaller / larger position step")
        print("n/m : smaller / larger rotation step")
        print("g   : sync target pose from current arm pose")
        print("h   : reset target pose to startup pose")
        print("Ctrl+C : exit\n")

    def start(self):
        self.print_instructions()
        self.show_values()
        self.kbd.start()

    def _clamp(self):
        if self.enable_eef:
            self.state.eef = clamp(self.state.eef, EEF_MIN, EEF_MAX)
        self.state.pos_step = clamp(
            self.state.pos_step, POSITION_STEP_MIN, POSITION_STEP_MAX
        )
        self.state.rot_step = clamp(
            self.state.rot_step, ROTATION_STEP_MIN, ROTATION_STEP_MAX
        )
        self.state.rpy = [wrap_angle(angle) for angle in self.state.rpy]

    def _after_update(self):
        self._clamp()
        self.show_values()

    def adjust_position(self, axis: int, direction: float):
        self.state.position[axis] += self.state.pos_step * direction
        self._after_update()

    def adjust_rotation(self, axis: int, direction: float):
        self.state.rpy[axis] += self.state.rot_step * direction
        self._after_update()

    def adjust_eef(self, direction: float):
        if not self.enable_eef:
            return
        self.state.eef += 10.0 * direction
        self._after_update()

    def adjust_pos_step(self, direction: float):
        self.state.pos_step += 0.002 * direction
        self._after_update()

    def adjust_rot_step(self, direction: float):
        self.state.rot_step += math.radians(1.0) * direction
        self._after_update()

    def reset(self):
        self.state = PoseTargetState(
            position=list(self._initial_state.position),
            rpy=list(self._initial_state.rpy),
            eef=self._initial_state.eef,
            pos_step=self._initial_state.pos_step,
            rot_step=self._initial_state.rot_step,
        )
        self._clamp()
        print("\n[RESET] Target pose restored to startup pose.")
        self.show_values()

    def sync_from_pose(self, pose: CartesianPose):
        roll, pitch, yaw = quaternion_to_euler(pose.orientation)
        self.state.position[:] = list(pose.position)
        self.state.rpy[:] = [roll, pitch, yaw]
        self._clamp()
        print("\n[SYNC] Target pose updated from current arm pose.")
        self.show_values()

    def update(self):
        key = self.kbd.get_key()
        if not key:
            return None

        for axis, (inc_key, dec_key) in enumerate(POSITION_KEY_BINDINGS):
            if key == inc_key:
                self.adjust_position(axis, +1.0)
                return "updated"
            if key == dec_key:
                self.adjust_position(axis, -1.0)
                return "updated"

        for axis, (inc_key, dec_key) in enumerate(ROTATION_KEY_BINDINGS):
            if key == inc_key:
                self.adjust_rotation(axis, +1.0)
                return "updated"
            if key == dec_key:
                self.adjust_rotation(axis, -1.0)
                return "updated"

        if self.enable_eef and key == "e":
            self.adjust_eef(+1.0)
            return "updated"
        if self.enable_eef and key == "c":
            self.adjust_eef(-1.0)
            return "updated"
        if key == "z":
            self.adjust_pos_step(-1.0)
            return "updated"
        if key == "x":
            self.adjust_pos_step(+1.0)
            return "updated"
        if key == "n":
            self.adjust_rot_step(-1.0)
            return "updated"
        if key == "m":
            self.adjust_rot_step(+1.0)
            return "updated"
        if key == "g":
            return "sync"
        if key == "h":
            self.reset()
            return "updated"

        return None

    def get_pose(self) -> CartesianPose:
        orientation = euler_to_quaternion(*self.state.rpy)
        return CartesianPose(
            position=tuple(self.state.position), orientation=orientation
        )

    def get_eef(self) -> float:
        return self.state.eef

    def get_eef_positions(self, eef_dof: int) -> list[float]:
        return [self.state.eef] * eef_dof

    def stop(self):
        self.running = False
        self.kbd.stop()


@simple_example(help="Keyboard control end pose (stdlib only).")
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
    position: tuple[float, float, float] = (0.3, 0.0, 0.3),
    orientation: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0),
    eef_pos: float = 70.0,
    eff: str = "",
    eef_eff: str = "",
):
    eff_list = parse_float_list(eff) if eff.strip() else [8.0] * ARM_DOF
    eef_eff_list = parse_float_list(eef_eff) if eef_eff.strip() else [6.0]

    if len(eff_list) != ARM_DOF:
        raise ValueError("eff input must be 7-dimensional")

    client = make_example_client_from_options(locals())
    dt = 1.0 / CONTROL_HZ
    controller_switched = False
    eef_mode_switched = False
    kbd = None

    initial_pose = client.get_end_pose()
    if initial_pose is None:
        initial_pose = CartesianPose(position=position, orientation=orientation)
        print(
            "[INIT] Current end pose unavailable, using fallback pose from arguments."
        )
    else:
        print("[INIT] Using current end pose as keyboard target origin.")

    try:
        ok = client.acquire_control()
        if not ok:
            raise RuntimeError(
                "Failed to acquire control (another client may be controlling)."
            )

        sw_ok = client.switch_controller(Controller.servo_control)
        if not sw_ok:
            raise RuntimeError("Failed to switch to servo_control")
        controller_switched = True

        spd = math.pi / 3
        client.set_arm_speed([spd] * ARM_DOF)

        enable_eef = has_end_effector(client)
        eef_dof = 0
        eef_options = None
        if enable_eef:
            if not eef_eff_list:
                raise ValueError("eef_eff input must contain at least one value")

            eef_dof = resolve_eef_dof(client)
            eef_eff_values = expand_eef_values(eef_eff_list, eef_dof, "eef_eff")

            sw_eef_ok = client.switch_eef_control_mode(EEFControlMode.csp)
            if not sw_eef_ok:
                raise RuntimeError("Failed to switch EEF control mode to CSP")
            eef_mode_switched = True

            if not client.set_eef_speed(200.0):
                raise RuntimeError("Failed to set EEF speed")
            eef_options = EEFMoveOptions(eff=eef_eff_values, blocking=False)
        else:
            print("No EEF detected; keyboard control will command arm pose only.")

        kbd = KeyboardPoseController(
            initial_pose=initial_pose,
            initial_eef=eef_pos,
            enable_eef=enable_eef,
        )
        kbd.start()
        last_arm_send_ok = None
        last_eef_send_ok = None

        while kbd.running:
            event = kbd.update()
            if event == "sync":
                current_pose = client.get_end_pose()
                if current_pose is None:
                    print("\n[SYNC] Current end pose unavailable.")
                else:
                    kbd.sync_from_pose(current_pose)

            options = CartesianMoveOptions(eff=list(eff_list), blocking=False)
            send_ok = client.move_end_pose(kbd.get_pose(), options)
            if send_ok is False and last_arm_send_ok is not False:
                print("[WARN] move_end_pose command was not accepted.")
            elif send_ok is True and last_arm_send_ok is False:
                print("[INFO] move_end_pose command accepted again.")
            last_arm_send_ok = send_ok

            if enable_eef and eef_options is not None:
                eef_ok = client.move_eef(kbd.get_eef_positions(eef_dof), eef_options)
                if eef_ok is False and last_eef_send_ok is not False:
                    print("[WARN] move_eef command was not accepted.")
                elif eef_ok is True and last_eef_send_ok is False:
                    print("[INFO] move_eef command accepted again.")
                last_eef_send_ok = eef_ok

            time.sleep(dt)

    except KeyboardInterrupt:
        pass
    finally:
        if kbd is not None:
            kbd.stop()
        if eef_mode_switched:
            try:
                client.switch_eef_control_mode(EEFControlMode.idle)
            except Exception:
                pass
        if controller_switched:
            try:
                client.switch_controller(Controller.idle)
            except Exception:
                pass
        client.close()
