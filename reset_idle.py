"""Remet l'AIRBOT P7 en IDLE sans aucun ordre de mouvement.

1. Efface l'arrêt d'urgence logiciel et les erreurs moteur.
2. Tente une prise de bail standard ; si le bail est déjà détenu par un autre client,
   tente une reprise prioritaire (`source_name="teleoperation"`, `preempt=True`).
3. N'appelle `switch_controller(Controller.idle)` QUE si le bail a bien été acquis.
"""

from arm_p7_sdk import AirbotClient, Controller, EEFControlMode

HOST = "192.168.25.201"
PORT = 50071


def _try_switch_idle(client: AirbotClient, *, preempt: bool) -> bool:
    try:
        client.set_arm_emergency_stop(False)
    except Exception:
        pass
    try:
        client.clear_error()
    except Exception:
        pass
    try:
        client.clear_eef_motor_err()
    except Exception:
        pass

    ok = bool(client.acquire_control(lease_ms=10_000, renew_period_s=5.0, preempt=preempt))
    print(f"acquire_control(preempt={preempt}):", ok)
    if not ok:
        return False

    sw = bool(client.switch_controller(Controller.idle, timeout_ms=5000))
    print("switch_controller(idle):", sw)
    try:
        client.switch_eef_control_mode(EEFControlMode.idle, timeout_ms=3000)
    except Exception:
        pass
    try:
        client.release_control()
    except Exception as exc:
        print("release_control:", exc)
    return sw


def main() -> None:
    c = AirbotClient(backend="grpc", host=HOST, port=PORT, client_name="reset-idle")
    try:
        print("avant:", c.get_service_state())
        done = _try_switch_idle(c, preempt=False)
    finally:
        c.close()

    if not done:
        print("Bail détenu par un autre client — tentative de reprise (source_name='teleoperation')...")
        ho = AirbotClient(
            backend="grpc",
            host=HOST,
            port=PORT,
            source_name="teleoperation",
            client_name="reset-idle-handover",
        )
        try:
            _try_switch_idle(ho, preempt=True)
            state = ho.get_service_state()
        finally:
            ho.close()
    else:
        check = AirbotClient(backend="grpc", host=HOST, port=PORT, client_name="reset-idle-check")
        try:
            state = check.get_service_state()
        finally:
            check.close()

    print("apres:", state)
    if getattr(state, "fsm_state", "").upper() != "IDLE":
        print(
            "ATTENTION: le bras n'est pas revenu en IDLE. "
            "Vérifiez le bouton d'arrêt d'urgence physique ou redémarrez le contrôleur du bras."
        )


if __name__ == "__main__":
    main()
