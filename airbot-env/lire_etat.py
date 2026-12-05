import time
from arm_p7_sdk import AirbotClient

# Lecture seule : aucune prise de controle, aucun mouvement.
with AirbotClient(backend="grpc", host="192.168.25.201", port=50071) as client:
    service = None
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        service = client.get_service_state()
        if service is not None:
            break
        time.sleep(0.1)
    print("SERVICE:", service)
    print("JOINTS:", client.get_arm_joint_state())
