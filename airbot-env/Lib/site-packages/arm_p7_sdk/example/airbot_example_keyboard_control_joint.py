from dataclasses import dataclass, field
import math
import select
import signal
import sys
import termios
import threading
import time
import tty

from arm_p7_sdk import (
    ARM_JOINT_LIMITS,
    AirbotClient,
    Controller,
    EEFControlMode,
    EEFMoveOptions,
    JointMoveOptions,
)

from ._entry import (
    EXAMPLE_BLOCKING_TIMEOUT_MS,
    make_example_client_from_options,
    simple_example,
)

ARM_DOF = 7
CONTROL_HZ = 250.0
DEFAULT_VEL_STEP = 0.05
VEL_STEP_MIN = 0.0
VEL_STEP_MAX = 0.1
EEF_MIN = 0.0
EEF_MAX = 90.0
JOINT_LIMITS = ARM_JOINT_LIMITS
JOINT_KEY_BINDINGS = [
    ("1", "2"),
    ("3", "4"),
    ("5", "6"),
    ("7", "8"),
    ("9", "0"),
    ("q", "w"),
    ("a", "s"),
]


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


@dataclass
class JointControlState:
    velocity_step: float = DEFAULT_VEL_STEP
    joints: list[float] = field(default_factory=lambda: [0.0] * ARM_DOF)
    eef: float = 0.0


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


class KeyboardController:
    def __init__(self, enable_eef: bool):
        self.running = True
        self.enable_eef = enable_eef
        self.kbd = KeyboardReader()
        self.state = JointControlState()

    def show_values(self):
        print("-" * 40)
        print(f"  vel: {self.state.velocity_step:.4f}")
        for i, value in enumerate(self.state.joints, start=1):
            print(f"  joint{i}: {value:.4f}")
        if self.enable_eef:
            print(f"  eef(mm): {self.state.eef:.2f}")
        print("-" * 40)

    def print_instructions(self):
        print("\n=== Keyboard Control ===")
        for i, (inc_key, dec_key) in enumerate(JOINT_KEY_BINDINGS, start=1):
            print(f"{inc_key}/{dec_key} : joint{i} +/-")
        if self.enable_eef:
            print("e/r : eef +/-")
        print("z/x : slower / faster")
        print("h   : reset")
        print("Ctrl+C : exit\n")

    def start(self):
        self.print_instructions()
        self.show_values()
        self.kbd.start()

    def _clamp(self):
        for i, (min_v, max_v) in enumerate(JOINT_LIMITS):
            self.state.joints[i] = clamp(self.state.joints[i], min_v, max_v)
        if self.enable_eef:
            self.state.eef = clamp(self.state.eef, EEF_MIN, EEF_MAX)
        self.state.velocity_step = clamp(
            self.state.velocity_step, VEL_STEP_MIN, VEL_STEP_MAX
        )

    def _after_update(self):
        self._clamp()
        self.show_values()

    def adjust_joint(self, index: int, direction: float):
        self.state.joints[index] += self.state.velocity_step * direction
        self._after_update()

    def adjust_eef(self, direction: float):
        if not self.enable_eef:
            return
        self.state.eef += 10.0 * direction
        self._after_update()

    def adjust_velocity(self, direction: float):
        self.state.velocity_step += 0.02 * direction
        self._after_update()

    def reset(self):
        self.state = JointControlState()
        print("\n[RESET]")
        self.show_values()

    def update(self):
        key = self.kbd.get_key()
        if not key:
            return

        for index, (inc_key, dec_key) in enumerate(JOINT_KEY_BINDINGS):
            if key == inc_key:
                self.adjust_joint(index, +1.0)
                return
            if key == dec_key:
                self.adjust_joint(index, -1.0)
                return

        if self.enable_eef and key == "e":
            self.adjust_eef(+1.0)
        elif self.enable_eef and key == "r":
            self.adjust_eef(-1.0)
        elif key == "z":
            self.adjust_velocity(-1.0)
        elif key == "x":
            self.adjust_velocity(+1.0)
        elif key == "h":
            self.reset()

    def get_joints(self) -> list[float]:
        return list(self.state.joints)

    def get_eef(self) -> float:
        return self.state.eef

    def stop(self):
        self.running = False
        self.kbd.stop()


@simple_example(help="Keyboard control joint (stdlib only).")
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
    eff: str = "",
    eef_eff: str = "",
    motion_timeout_ms: int = EXAMPLE_BLOCKING_TIMEOUT_MS,
):
    eff_list = parse_float_list(eff) if eff.strip() else [8.0] * ARM_DOF
    eef_eff_list = parse_float_list(eef_eff) if eef_eff.strip() else [4.0]

    if len(eff_list) != ARM_DOF:
        raise ValueError("eff input must be 7-dimensional")

    kbd = None
    client = make_example_client_from_options(locals())
    dt = 1.0 / CONTROL_HZ
    enable_eef = False
    controller_switched = False
    eef_mode_switched = False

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
        if enable_eef:
            if not eef_eff_list:
                raise ValueError("eef_eff input must contain at least one value")

            sw_eef_ok = client.switch_eef_control_mode(EEFControlMode.csp)
            if not sw_eef_ok:
                raise RuntimeError("Failed to switch EEF control mode to CSP")
            eef_mode_switched = True
            client.set_eef_speed(200.0)
        else:
            print("No EEF detected; keyboard control will command arm joints only.")

        joint_options = JointMoveOptions(eff=list(eff_list), blocking=False)
        eef_options = (
            EEFMoveOptions(eff=list(eef_eff_list), blocking=False)
            if enable_eef
            else None
        )

        kbd = KeyboardController(enable_eef=enable_eef)
        kbd.start()

        while kbd.running:
            kbd.update()
            client.move_joint(kbd.get_joints(), joint_options)
            if enable_eef and eef_options is not None:
                client.move_eef([kbd.get_eef()], eef_options)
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

        try:
            controller_switched = True
            client.return_zero(timeout_ms=motion_timeout_ms)
        except Exception:
            pass

        if controller_switched:
            try:
                client.switch_controller(Controller.idle, timeout_ms=motion_timeout_ms)
            except Exception:
                pass

        client.close()
