from arm_p7_sdk import (
    ARM_JOINT_LIMITS,
    AirbotClient,
    Controller,
    EEFControlMode,
    EEFMoveOptions,
    JointMoveOptions,
    utilities,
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


def expand_eef_values(values: list[float], eef_dof: int, name: str) -> list[float]:
    if len(values) == eef_dof:
        return list(values)
    if len(values) == 1:
        return [float(values[0])] * eef_dof
    raise ValueError(f"{name} must contain 1 value or exactly {eef_dof} values")


@simple_example(help="Replay controls Play with optional gripper mapping.")
def run(
    host: str = "",
    port: int = 0,
    host_play: str = "localhost",
    port_play: int = 50071,
    host_replay: str = "localhost",
    port_replay: int = 50052,
    backend: str = "grpc",
    domain_id: int = 0,
    side_play: str = "none",
    side_replay: str = "none",
    participant_name: str = "",
    use_shared_memory: bool = True,
    use_udp: bool = True,
    default_timeout_ms: int = 3000,
    shutdown_on_close: bool = False,
    pendant_model: str = "REPLAY",
    gripper_model: str = "G2",
    eff: str = "",
    eef_eff: str = "",
    hz: float = 50.0,
    duration_s: float = 0.0,
):
    if host:
        host_play = host
    if port > 0:
        port_play = port

    eff_list = parse_float_list(eff) if eff.strip() else [12.0] * ARM_DOF
    eef_eff_list = parse_float_list(eef_eff) if eef_eff.strip() else [4.0]

    if len(eff_list) != ARM_DOF:
        raise ValueError("eff input must be 7-dimensional")

    client_play = make_example_client(
        host=host_play,
        port=port_play,
        backend=backend,
        domain_id=domain_id,
        side=side_play,
        participant_name=participant_name,
        use_shared_memory=use_shared_memory,
        use_udp=use_udp,
        default_timeout_ms=default_timeout_ms,
        shutdown_on_close=shutdown_on_close,
    )
    client_replay = make_example_client(
        host=host_replay,
        port=port_replay,
        backend=backend,
        domain_id=domain_id,
        side=side_replay,
        participant_name=participant_name,
        use_shared_memory=use_shared_memory,
        use_udp=use_udp,
        default_timeout_ms=default_timeout_ms,
        shutdown_on_close=shutdown_on_close,
    )

    dt = 1.0 / max(hz, 1.0)
    play_has_eef = False
    play_eef_touched = False
    replay_has_eef = False
    mirror_eef = False
    eef_options = None

    try:
        ok = client_play.acquire_control()
        if not ok:
            raise RuntimeError(
                "Failed to acquire control for PLAY (another client may be controlling)."
            )

        if not client_play.switch_controller(Controller.servo_control):
            raise RuntimeError("Failed to switch PLAY to servo_control")

        arm_speed = math.pi * 2
        if not client_play.set_arm_speed([arm_speed] * ARM_DOF):
            raise RuntimeError("Failed to set PLAY arm speed")

        play_has_eef = has_end_effector(client_play)
        replay_has_eef = has_end_effector(client_replay)
        mirror_eef = play_has_eef and replay_has_eef

        if mirror_eef:
            play_eef_dof = resolve_eef_dof(client_play)
            play_eef_eff = expand_eef_values(eef_eff_list, play_eef_dof, "eef_eff")

            if not client_play.switch_eef_control_mode(EEFControlMode.csp):
                raise RuntimeError("Failed to switch PLAY EEF control mode to CSP")
            play_eef_touched = True

            if not client_play.set_eef_speed(200.0):
                raise RuntimeError("Failed to set PLAY EEF speed")

            eef_options = EEFMoveOptions(eff=play_eef_eff, blocking=False)
            print("PLAY EEF will follow REPLAY pendant/gripper position.")
        elif play_has_eef:
            print("PLAY has EEF, but REPLAY has no EEF; PLAY EEF is untouched.")
        elif replay_has_eef:
            print("REPLAY has EEF, but PLAY has no EEF; EEF mapping is disabled.")
        else:
            print("Neither side reports an EEF; only arm joints will be mirrored.")

        arm_options = JointMoveOptions(eff=eff_list, blocking=False)
        t0 = time.time()
        last_warn_s = 0.0

        while True:
            now = time.time()
            if duration_s > 0.0 and (now - t0) >= duration_s:
                break

            states = client_replay.get_arm_joint_state()
            if states is None or len(states.angles) != ARM_DOF:
                time.sleep(dt)
                continue

            arm_pos = clamp_arm_joints(states.angles)
            arm_ok = client_play.move_joint(arm_pos, arm_options)
            if not arm_ok and now - last_warn_s >= 1.0:
                print(
                    "PLAY arm command was rejected; "
                    "check joint limits or controller state."
                )
                last_warn_s = now

            if mirror_eef and eef_options is not None:
                replay_eef = client_replay.get_eef_joint_state()
                if replay_eef is not None and replay_eef.eef_pos:
                    gripper_pos = utilities.map_pendant_to_gripper(
                        pos=replay_eef.eef_pos[0] * 1000.0,
                        from_pendant=pendant_model,
                        to_gripper=gripper_model,
                    )
                    play_eef_pos = [gripper_pos] * len(eef_options.eff)
                    eef_ok = client_play.move_eef(play_eef_pos, eef_options)
                    if not eef_ok and now - last_warn_s >= 1.0:
                        print("PLAY EEF command was rejected; check EEF state.")
                        last_warn_s = now

            time.sleep(dt)

    except KeyboardInterrupt:
        pass
    finally:
        if play_eef_touched:
            try:
                client_play.switch_eef_control_mode(EEFControlMode.idle)
            except Exception:
                pass

        try:
            client_play.switch_controller(Controller.idle)
        except Exception:
            pass

        client_play.close()
        client_replay.close()
