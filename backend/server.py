"""Starlette + Uvicorn web & WebSocket server for AIRBOT P7 Safe Control Interface.

Supports Windows and Linux:
  python -m backend.server --backend p7_grpc --host 192.168.25.201 --port 50071
  python -m backend.server --backend simulation
"""

from __future__ import annotations

import argparse
import asyncio
from contextlib import asynccontextmanager
import logging
import os
from pathlib import Path
from typing import Any, AsyncIterator, Dict, Optional

LOGGER = logging.getLogger("airbot_p7_ui")

from starlette.applications import Starlette
from starlette.requests import Request
from starlette.responses import FileResponse, JSONResponse
from starlette.routing import Mount, Route, WebSocketRoute
from starlette.staticfiles import StaticFiles
from starlette.websockets import WebSocket, WebSocketDisconnect

from .controller import RobotController
from .drivers import AirbotP7Driver, SimDriver

FRONTEND_DIR = Path(__file__).resolve().parent.parent / "frontend"


class NoCacheStaticFiles(StaticFiles):
    async def get_response(self, path: str, scope: Any) -> Any:
        response = await super().get_response(path, scope)
        response.headers["Cache-Control"] = "no-store"
        return response


def build_initial_controller(
    backend: Optional[str] = None,
    host: Optional[str] = None,
    port: Optional[int] = None,
    domain_id: Optional[int] = None,
    side: Optional[str] = None,
) -> RobotController:
    chosen = (backend or os.environ.get("AIRBOT_BACKEND", "simulation")).strip().lower()
    p7_host = host or os.environ.get("AIRBOT_HOST", "192.168.25.201")
    p7_port = int(port or os.environ.get("AIRBOT_PORT", "50071"))
    p7_domain = int(domain_id if domain_id is not None else os.environ.get("AIRBOT_DOMAIN_ID", "0"))
    p7_side = side or os.environ.get("AIRBOT_SIDE", "none")

    if chosen in ("p7_grpc", "grpc"):
        try:
            print(
                f"[P7-UI] Connexion initiale AIRBOT P7 gRPC ({p7_host}:{p7_port}) "
                f"depuis {Path(__file__).resolve()} (PID={os.getpid()})...",
                flush=True,
            )
            drv = AirbotP7Driver(backend="grpc", host=p7_host, port=p7_port)
            ctrl = RobotController(drv, endpoint_label=f"AIRBOT P7 gRPC ({p7_host}:{p7_port})")
            print(
                f"[P7-UI] Connecté P7 gRPC en LECTURE SEULE (control_armed={ctrl.control_armed}, "
                f"fsm={ctrl.state.fsm_state}, controller={ctrl.state.controller_state}).",
                flush=True,
            )
            return ctrl
        except Exception as exc:
            print(
                f"[P7-UI] ERREUR connexion initiale P7 gRPC ({p7_host}:{p7_port}) : {exc!r} "
                "— basculement en Simulation (control_armed=False).",
                flush=True,
            )
            ctrl = RobotController(SimDriver())
            ctrl.log_event(
                "warn",
                f"Connexion initiale P7 gRPC ({p7_host}:{p7_port}) impossible ({exc}) — démarrage en Simulation.",
            )
            return ctrl

    if chosen in ("p7_dds", "dds"):
        try:
            print(
                f"[P7-UI] Connexion initiale AIRBOT P7 DDS (domain={p7_domain}) "
                f"depuis {Path(__file__).resolve()} (PID={os.getpid()})...",
                flush=True,
            )
            drv = AirbotP7Driver(backend="dds", domain_id=p7_domain, side=p7_side)
            ctrl = RobotController(drv, endpoint_label=f"AIRBOT P7 DDS (domain={p7_domain})")
            print(
                f"[P7-UI] Connecté P7 DDS en LECTURE SEULE (control_armed={ctrl.control_armed}, "
                f"fsm={ctrl.state.fsm_state}, controller={ctrl.state.controller_state}).",
                flush=True,
            )
            return ctrl
        except Exception as exc:
            print(
                f"[P7-UI] ERREUR connexion initiale P7 DDS (domain={p7_domain}) : {exc!r} "
                "— basculement en Simulation (control_armed=False).",
                flush=True,
            )
            ctrl = RobotController(SimDriver())
            ctrl.log_event(
                "warn",
                f"Connexion initiale P7 DDS impossible ({exc}) — démarrage en Simulation.",
            )
            return ctrl

    print(
        f"[P7-UI] Démarrage en Simulation (control_armed=False) "
        f"depuis {Path(__file__).resolve()} (PID={os.getpid()}).",
        flush=True,
    )
    return RobotController(SimDriver())


def create_app(controller: RobotController | None = None) -> Starlette:
    ctrl = controller or build_initial_controller()

    @asynccontextmanager
    async def lifespan(_app: Starlette) -> AsyncIterator[None]:
        await ctrl.start()
        try:
            yield
        finally:
            await ctrl.stop()

    async def index(_: Request) -> FileResponse:
        return FileResponse(FRONTEND_DIR / "index.html", headers={"Cache-Control": "no-store"})

    async def get_state(_: Request) -> JSONResponse:
        return JSONResponse(ctrl.get_snapshot(), headers={"Cache-Control": "no-store"})

    async def post_arm(request: Request) -> JSONResponse:
        try:
            body: Dict[str, Any] = await request.json()
        except Exception:
            body = {}
        client_host = request.client.host if request.client else "unknown"
        user_agent = request.headers.get("user-agent", "")
        origin = request.headers.get("origin", "")
        referer = request.headers.get("referer", "")
        source_info = (
            f"ip={client_host} ua={user_agent!r} origin={origin!r} "
            f"referer={referer!r} keys={sorted(body.keys())}"
        )
        LOGGER.warning("[P7-UI] POST /api/arm reçu | %s", source_info)
        print(f"[P7-UI] POST /api/arm reçu | {source_info}", flush=True)

        if body.get("confirm") is not True:
            msg = "Confirmation explicite requise (`{\"confirm\": true}`) pour activer le pilotage."
            LOGGER.warning("[P7-UI] POST /api/arm REFUSÉ (confirm manquant) | %s", source_info)
            ctrl.log_event("warn", msg)
            return JSONResponse({"ok": False, "error": msg}, status_code=400)
        if body.get("arm_token") != ctrl.arm_token:
            msg = (
                "Jeton d'armement invalide ou expiré (rechargez la page avant d'activer le pilotage)."
            )
            LOGGER.warning("[P7-UI] POST /api/arm REFUSÉ (arm_token invalide) | %s", source_info)
            ctrl.log_event("warn", msg)
            return JSONResponse({"ok": False, "error": msg}, status_code=400)
        try:
            ctrl.arm_control(source=source_info)
            return JSONResponse({"ok": True, "snapshot": ctrl.get_snapshot()})
        except Exception as exc:
            LOGGER.warning("[P7-UI] POST /api/arm ÉCHEC : %r | %s", exc, source_info)
            ctrl.log_event("warn", f"Activation pilotage refusée : {exc}")
            return JSONResponse({"ok": False, "error": str(exc)}, status_code=400)

    async def post_disarm(_: Request) -> JSONResponse:
        ctrl.disarm_control()
        return JSONResponse({"ok": True, "snapshot": ctrl.get_snapshot()})

    async def post_gripper(request: Request) -> JSONResponse:
        body: Dict[str, Any] = await request.json()
        try:
            ctrl.supervisor.heartbeat()
            ctrl.handle_gripper_command(body)
            return JSONResponse({"ok": True, "snapshot": ctrl.get_snapshot()})
        except Exception as exc:
            return JSONResponse({"ok": False, "error": str(exc)}, status_code=400)

    async def post_ptp(request: Request) -> JSONResponse:
        body: Dict[str, Any] = await request.json()
        try:
            ctrl.supervisor.heartbeat()
            ctrl.handle_ptp_command(body)
            return JSONResponse({"ok": True, "snapshot": ctrl.get_snapshot()})
        except Exception as exc:
            return JSONResponse({"ok": False, "error": str(exc)}, status_code=400)

    async def post_cartesian(request: Request) -> JSONResponse:
        body: Dict[str, Any] = await request.json()
        try:
            ctrl.supervisor.heartbeat()
            ctrl.handle_cartesian_command(body)
            return JSONResponse({"ok": True, "snapshot": ctrl.get_snapshot()})
        except Exception as exc:
            return JSONResponse({"ok": False, "error": str(exc)}, status_code=400)

    async def post_command(request: Request) -> JSONResponse:
        body: Dict[str, Any] = await request.json()
        try:
            ctrl.supervisor.heartbeat()
            if "q" in body:
                ctrl.set_target_joint_q(body["q"])
            if "v" in body:
                ctrl.set_target_joint_v(body["v"])
            if "gripper" in body:
                ctrl.set_gripper(body["gripper"])
            if "pose" in body:
                ctrl.apply_pose(str(body["pose"]))
            return JSONResponse({"ok": True, "snapshot": ctrl.get_snapshot()})
        except Exception as exc:
            return JSONResponse({"ok": False, "error": str(exc)}, status_code=400)

    async def post_profile(request: Request) -> JSONResponse:
        body = await request.json()
        try:
            ctrl.set_profile(str(body["profile_id"]))
            return JSONResponse({"ok": True, "snapshot": ctrl.get_snapshot()})
        except Exception as exc:
            return JSONResponse({"ok": False, "error": str(exc)}, status_code=400)

    async def post_limits(request: Request) -> JSONResponse:
        body = await request.json()
        try:
            ctrl.update_limits(body)
            return JSONResponse({"ok": True, "snapshot": ctrl.get_snapshot()})
        except Exception as exc:
            return JSONResponse({"ok": False, "error": str(exc)}, status_code=400)

    async def post_mode(request: Request) -> JSONResponse:
        body = await request.json()
        try:
            ctrl.set_mode(str(body["mode"]))
            return JSONResponse({"ok": True, "snapshot": ctrl.get_snapshot()})
        except Exception as exc:
            return JSONResponse({"ok": False, "error": str(exc)}, status_code=400)

    async def post_estop(request: Request) -> JSONResponse:
        try:
            body = await request.json()
        except Exception:
            body = {}
        ctrl.trigger_estop(body.get("reason"))
        return JSONResponse({"ok": True, "snapshot": ctrl.get_snapshot()})

    async def post_reset(_: Request) -> JSONResponse:
        ctrl.reset_faults()
        return JSONResponse({"ok": True, "snapshot": ctrl.get_snapshot()})

    async def post_reset_idle(request: Request) -> JSONResponse:
        try:
            body: Dict[str, Any] = await request.json()
        except Exception:
            body = {}
        if body.get("confirm") is not True:
            return JSONResponse(
                {
                    "ok": False,
                    "error": "Confirmation opérateur explicite requise (confirm: true) pour le Reset IDLE.",
                    "snapshot": ctrl.get_snapshot(),
                },
                status_code=400,
            )
        allow_preempt = body.get("allow_preempt") is True
        preempt_source = "teleoperation" if allow_preempt else ""
        try:
            result = await asyncio.to_thread(ctrl.reset_to_idle, preempt_source=preempt_source)
            return JSONResponse(
                {
                    "ok": bool(result.get("ok")),
                    "result": result,
                    "snapshot": ctrl.get_snapshot(),
                },
                status_code=200 if result.get("ok") else 409,
            )
        except Exception as exc:
            ctrl.log_event("warn", f"Reset IDLE impossible : {exc}")
            return JSONResponse({"ok": False, "error": str(exc)}, status_code=400)

    async def post_obstacle(request: Request) -> JSONResponse:
        try:
            body = await request.json()
        except Exception:
            body = {}
        try:
            ctrl.inject_obstacle(
                joint_index=int(body.get("joint_index", 1)),
                torque_nm=body.get("torque_nm"),
            )
            return JSONResponse({"ok": True, "snapshot": ctrl.get_snapshot()})
        except Exception as exc:
            return JSONResponse({"ok": False, "error": str(exc)}, status_code=400)

    async def post_connect(request: Request) -> JSONResponse:
        body = await request.json()
        try:
            client_host = request.client.host if request.client else "unknown"
            print(
                f"[P7-UI] POST /api/connect depuis {client_host} : {body}",
                flush=True,
            )
            info = ctrl.switch_driver(body)
            return JSONResponse({"ok": True, "connection": info, "snapshot": ctrl.get_snapshot()})
        except Exception as exc:
            ctrl.log_event("warn", f"Connexion refusée : {exc}")
            return JSONResponse({"ok": False, "error": str(exc)}, status_code=400)

    async def ws_endpoint(websocket: WebSocket) -> None:
        await websocket.accept()
        ctrl._listeners.add(websocket)
        try:
            await websocket.send_json(ctrl.get_snapshot())
            while True:
                msg = await websocket.receive_json()
                ctrl.supervisor.heartbeat()
                action = msg.get("action")
                try:
                    if action == "set_q" and "q" in msg:
                        ctrl.set_target_joint_q(msg["q"])
                    elif action == "set_v" and "v" in msg:
                        ctrl.set_target_joint_v(msg["v"])
                    elif action == "set_cartesian":
                        ctrl.handle_cartesian_command(msg)
                    elif action == "set_gripper" and "gripper" in msg:
                        ctrl.set_gripper(msg["gripper"])
                    elif action == "estop":
                        ctrl.trigger_estop()
                    elif action == "ping":
                        await websocket.send_json({"type": "pong"})
                except Exception as exc:
                    await websocket.send_json({"type": "error", "error": str(exc)})
        except WebSocketDisconnect:
            pass
        finally:
            ctrl._listeners.discard(websocket)

    routes = [
        Route("/", index),
        Route("/api/state", get_state, methods=["GET"]),
        Route("/api/arm", post_arm, methods=["POST"]),
        Route("/api/disarm", post_disarm, methods=["POST"]),
        Route("/api/gripper", post_gripper, methods=["POST"]),
        Route("/api/ptp", post_ptp, methods=["POST"]),
        Route("/api/cartesian", post_cartesian, methods=["POST"]),
        Route("/api/command", post_command, methods=["POST"]),
        Route("/api/profile", post_profile, methods=["POST"]),
        Route("/api/limits", post_limits, methods=["POST"]),
        Route("/api/mode", post_mode, methods=["POST"]),
        Route("/api/estop", post_estop, methods=["POST"]),
        Route("/api/reset", post_reset, methods=["POST"]),
        Route("/api/reset-idle", post_reset_idle, methods=["POST"]),
        Route("/api/obstacle", post_obstacle, methods=["POST"]),
        Route("/api/connect", post_connect, methods=["POST"]),
        WebSocketRoute("/ws", ws_endpoint),
        Mount("/static", NoCacheStaticFiles(directory=str(FRONTEND_DIR)), name="static"),
    ]

    app = Starlette(
        routes=routes,
        lifespan=lifespan,
    )
    app.state.controller = ctrl
    return app


def main() -> None:
    import uvicorn

    parser = argparse.ArgumentParser(description="AIRBOT P7 Safe Control Web Interface")
    parser.add_argument(
        "--backend",
        choices=["simulation", "p7_grpc", "p7_dds"],
        default=os.environ.get("AIRBOT_BACKEND", "simulation"),
    )
    parser.add_argument("--host", default=os.environ.get("AIRBOT_HOST", "192.168.25.201"))
    parser.add_argument("--port", type=int, default=int(os.environ.get("AIRBOT_PORT", "50071")))
    parser.add_argument("--domain-id", type=int, default=int(os.environ.get("AIRBOT_DOMAIN_ID", "0")))
    parser.add_argument("--side", default=os.environ.get("AIRBOT_SIDE", "none"))
    parser.add_argument("--web-host", default=os.environ.get("HOST", "0.0.0.0"))
    parser.add_argument("--web-port", type=int, default=int(os.environ.get("PORT", "8080")))
    args = parser.parse_args()

    ctrl = build_initial_controller(
        backend=args.backend,
        host=args.host,
        port=args.port,
        domain_id=args.domain_id,
        side=args.side,
    )
    run_app = create_app(ctrl)
    uvicorn.run(run_app, host=args.web_host, port=args.web_port, log_level="info")


if __name__ == "__main__":
    main()
