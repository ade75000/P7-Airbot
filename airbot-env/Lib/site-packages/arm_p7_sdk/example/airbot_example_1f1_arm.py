from arm_p7_sdk import (
    ARM_JOINT_LIMITS,
    AirbotClient,
    Controller,
    EEFControlMode,
    EEFMoveOptions,
    JointMoveOptions,
)
import math
import time

from ._entry import make_example_client, simple_example


ARM_DOF = 7


def parse_float_list(value: str) -> list[float]:
    items = [x.strip() for x in value.split(",") if x.strip()]
    if not items:
        return []
    return [float(x) for x in items]


def clamp_arm_joints(positions) -> list[float]:
    return [
        max(min_v, min(float(value), max_v))
        for value, (min_v, max_v) in zip(positions, ARM_JOINT_LIMITS)
    ]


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


def expand_eef_values(
    values: list[float],
    eef_dof: int,
    name: str,
) -> list[float]:
    if len(values) == eef_dof:
        return list(values)
    if len(values) == 1:
        return [float(values[0])] * eef_dof
    raise ValueError(f"{name} must contain 1 value or exactly {eef_dof} values")


def prepare_teacher_eef_mit_zero(client: AirbotClient, eef_dof: int) -> None:
    sw_ok = client.switch_eef_control_mode(EEFControlMode.mit)
    if not sw_ok:
        raise RuntimeError("Failed to switch TEACHER EEF control mode to MIT")

    if not client.set_eef_speed(0.0):
        raise RuntimeError("Failed to set TEACHER EEF speed to 0.0")

    zero = [0.0] * eef_dof
    ok = client.move_eef(
        zero,
        EEFMoveOptions(
            torque=zero,
            kp=zero,
            kd=zero,
            blocking=False,
        ),
    )
    if not ok:
        raise RuntimeError("Failed to send zero MIT command to TEACHER EEF")


@simple_example(help="Use one gravity-compensated arm to control another arm.")
def run(
    host: str = "",
    port: int = 0,
    host_teacher: str = "localhost",
    port_teacher: int = 50071,
    host_follower: str = "localhost",
    port_follower: int = 50052,
    backend: str = "grpc",
    domain_id: int = 0,
    side_teacher: str = "none",
    side_follower: str = "none",
    participant_name: str = "",
    use_shared_memory: bool = True,
    use_udp: bool = True,
    default_timeout_ms: int = 3000,
    shutdown_on_close: bool = False,
    eff: str = "",
    eef_eff: str = "",
    hz: float = 50.0,
    duration_s: float = 0.0,
):
    if host:
        host_teacher = host
    if port > 0:
        port_teacher = port

    eff_list = parse_float_list(eff) if eff.strip() else [12.0] * ARM_DOF
    eef_eff_list = parse_float_list(eef_eff) if eef_eff.strip() else [4.0]

    if len(eff_list) != ARM_DOF:
        raise ValueError("eff input must be 7-dimensional")

    client_teacher = make_example_client(
        host=host_teacher,
        port=port_teacher,
        backend=backend,
        domain_id=domain_id,
        side=side_teacher,
        participant_name=participant_name,
        use_shared_memory=use_shared_memory,
        use_udp=use_udp,
        default_timeout_ms=default_timeout_ms,
        shutdown_on_close=shutdown_on_close,
    )
    client_follower = make_example_client(
        host=host_follower,
        port=port_follower,
        backend=backend,
        domain_id=domain_id,
        side=side_follower,
        participant_name=participant_name,
        use_shared_memory=use_shared_memory,
        use_udp=use_udp,
        default_timeout_ms=default_timeout_ms,
        shutdown_on_close=shutdown_on_close,
    )

    dt = 1.0 / max(hz, 1.0)
    teacher_has_eef = False
    follower_has_eef = False
    teacher_eef_touched = False
    follower_eef_touched = False
    mirror_eef = False
    eef_options = None

    try:
        ok = client_teacher.acquire_control()
        if not ok:
            raise RuntimeError(
                "Failed to acquire control for TEACHER (another client may be controlling)."
            )

        teacher_has_eef = has_end_effector(client_teacher)
        if teacher_has_eef:
            teacher_eef_dof = resolve_eef_dof(client_teacher)
            prepare_teacher_eef_mit_zero(client_teacher, teacher_eef_dof)
            teacher_eef_touched = True
            print("TEACHER EEF switched to MIT and received one zero command.")
        else:
            print("TEACHER has no EEF; only arm joints will be used as input.")

        if not client_teacher.enter_gravity_compensation_mode():
            raise RuntimeError("Failed to enter TEACHER gravity compensation mode")

        follower_ok = client_follower.acquire_control()
        if not follower_ok:
            raise RuntimeError(
                "Failed to acquire control for FOLLOWER (another client may be controlling)."
            )

        if not client_follower.switch_controller(Controller.servo_control):
            raise RuntimeError("Failed to switch FOLLOWER to servo_control")

        arm_speed = math.pi * 2
        if not client_follower.set_arm_speed([arm_speed] * ARM_DOF):
            raise RuntimeError("Failed to set FOLLOWER arm speed")

        follower_has_eef = has_end_effector(client_follower)
        mirror_eef = teacher_has_eef and follower_has_eef

        if mirror_eef:
            follower_eef_dof = resolve_eef_dof(client_follower)
            follower_eef_eff = expand_eef_values(
                eef_eff_list,
                follower_eef_dof,
                "eef_eff",
            )

            if not client_follower.switch_eef_control_mode(EEFControlMode.csp):
                raise RuntimeError("Failed to switch FOLLOWER EEF control mode to CSP")
            follower_eef_touched = True

            if not client_follower.set_eef_speed(200.0):
                raise RuntimeError("Failed to set FOLLOWER EEF speed")
            eef_options = EEFMoveOptions(eff=follower_eef_eff, blocking=False)
            print("FOLLOWER EEF will mirror TEACHER EEF position.")
        elif follower_has_eef:
            print(
                "FOLLOWER has EEF, but TEACHER has no EEF; "
                "follower EEF is untouched."
            )
        elif teacher_has_eef:
            print(
                "TEACHER has EEF, but FOLLOWER has no EEF; EEF mirroring is disabled."
            )
        else:
            print("Neither arm reports an EEF; only arm joints will be mirrored.")

        arm_options = JointMoveOptions(eff=list(eff_list), blocking=False)
        t0 = time.time()
        last_warn_s = 0.0

        while True:
            now = time.time()
            if duration_s > 0.0 and (now - t0) >= duration_s:
                break

            states = client_teacher.get_arm_joint_state()
            if states is None or len(states.angles) != ARM_DOF:
                time.sleep(dt)
                continue

            arm_pos = clamp_arm_joints(states.angles)
            arm_ok = client_follower.move_joint(arm_pos, arm_options)
            if not arm_ok and now - last_warn_s >= 1.0:
                print(
                    "FOLLOWER arm command was rejected; "
                    "check joint limits or controller state."
                )
                last_warn_s = now

            if mirror_eef and eef_options is not None:
                eef_state = client_teacher.get_eef_joint_state()
                if eef_state is not None and eef_state.eef_pos:
                    eef_ok = client_follower.move_eef(
                        [pos * 1000.0 for pos in eef_state.eef_pos],
                        eef_options,
                    )
                    if not eef_ok and now - last_warn_s >= 1.0:
                        print("FOLLOWER EEF command was rejected; check EEF state.")
                        last_warn_s = now

            time.sleep(dt)

    except KeyboardInterrupt:
        pass
    finally:
        try:
            client_follower.switch_controller(Controller.idle)
        except Exception:
            pass

        if follower_eef_touched:
            try:
                client_follower.switch_eef_control_mode(EEFControlMode.idle)
            except Exception:
                pass

        if teacher_eef_touched:
            try:
                client_teacher.switch_eef_control_mode(EEFControlMode.idle)
            except Exception:
                pass

        try:
            client_teacher.switch_controller(Controller.idle)
        except Exception:
            pass

        client_follower.close()
        client_teacher.close()
