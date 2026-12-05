from arm_p7_sdk import AirbotClient, Controller
import time
from ._entry import make_example_client_from_options, simple_example


@simple_example(help="Example of getting eef joint states.")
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
    hz: float = 20.0,
    duration_s: float = 0.0,
):
    client_arm = make_example_client_from_options(locals())
    dt = 1.0 / max(hz, 1.0)

    try:
        firmware = client_arm.get_firmware_info()
        if firmware is not None and not firmware.eef_type:
            print(
                "No end effector is reported by the service, EEF joint states are unavailable."
            )

        # ok = client_arm.acquire_control()
        # if not ok:
        #     raise RuntimeError(
        #         "Failed to acquire control (another client may be controlling)."
        #     )

        # res = client_arm.enter_gravity_compensation_mode()
        # if not res:
        #     raise RuntimeError("Failed to enter gravity compensation mode")

        t0 = time.time()

        while True:
            if duration_s > 0.0 and (time.time() - t0) >= duration_s:
                break

            states = client_arm.get_eef_joint_state()
            if states is not None:
                print("--------------------------------------------------------")
                print("eef_pos", states.eef_pos)
                print("eef_vel", states.eef_vel)
                print("eef_eff", states.eef_eff)
            else:
                print(
                    "Failed to get eef joint states. "
                    "The service may have no EEF, or GetJointState may not include EEF joints."
                )

            time.sleep(dt)

    except KeyboardInterrupt:
        pass
    finally:
        # try:
        #     client_arm.switch_controller(controller=Controller.idle)
        # except Exception:
        #     pass
        client_arm.close()
