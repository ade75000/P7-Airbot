from arm_p7_sdk import AirbotClient, Controller

# Remet le bras en IDLE. Aucun ordre de mouvement.
c = AirbotClient(backend="grpc", host="192.168.25.201", port=50071, client_name="reset-idle")
try:
    print("avant:", c.get_service_state())
    ok = c.acquire_control(preempt=True)
    sw = c.switch_controller(Controller.idle, timeout_ms=5000)
    print("acquired:", ok, "idle:", sw)
finally:
    try:
        c.release_control()
    except Exception as e:
        print("release:", e)
    print("apres:", c.get_service_state())
    c.close()
