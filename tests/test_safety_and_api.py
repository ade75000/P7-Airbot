"""Automated tests for 7-DOF AIRBOT P7 safety supervisor, arm-p7-sdk read-only/arm gating, and HTTP/WS API."""

from __future__ import annotations

import asyncio
import json
import socket
import threading
import time
from dataclasses import dataclass
from typing import Any, List
import urllib.error
import urllib.request

import uvicorn
import websockets

from backend.controller import RobotController
from backend.drivers import AirbotP7Driver
from backend.kinematics import NUM_JOINTS
from backend.safety import SafetyLimits, SafetySupervisor
from backend.server import create_app


@dataclass
class _FakeServiceState:
    fsm_state: str = "IDLE"
    controller_state: str = "idle"
    service_state: bool = True
    valid: bool = True


@dataclass
class _FakeJointState:
    angles: List[float]
    velocities: List[float]
    efforts: List[float]


@dataclass
class _FakeMotorState:
    motor_temperatures: List[float]
    error_ids: List[int]


@dataclass
class _FakeFirmware:
    arm_sn: str = "P7-TEST-1234"
    eef_type: str = "G2P"
    eef_dof: int = 1


@dataclass
class _FakeEEFJointState:
    eef_pos: List[float]
    eef_vel: List[float]
    eef_eff: List[float]


@dataclass
class _FakeEEFMotorState:
    eef_motor_temp: List[float]
    eef_error_id: List[int]


class FakeP7Client:
    """Mock of `arm_p7_sdk.AirbotClient` recording every SDK call to prove read-only safety."""

    def __init__(self) -> None:
        self.calls: List[str] = []
        self.moved: bool = False
        self.control_acquired: bool = False
        self.controller_state: str = "idle"
        self.fsm_state: str = "IDLE"
        self.last_speeds: List[float] = []
        self.last_move_opts: Any = None
        self.last_eef_pos: List[float] = []
        self.last_eef_opts: Any = None
        self.last_eef_speed: float = 0.0
        self.eef_mode: str = "idle"
        self.eef_pos_mm: float = 0.0
        self.q = [0.0, -0.45, 0.0, -0.95, 0.0, 0.35, 0.0]

    def get_service_state(self) -> _FakeServiceState:
        self.calls.append("get_service_state")
        return _FakeServiceState(
            fsm_state=self.fsm_state,
            controller_state=self.controller_state,
            service_state=True,
            valid=True,
        )

    def get_firmware_info(self) -> _FakeFirmware:
        self.calls.append("get_firmware_info")
        return _FakeFirmware()

    def get_arm_joint_state(self) -> _FakeJointState:
        effs = list(self.spike_torque) if getattr(self, "spike_torque", None) is not None else [0.5] * NUM_JOINTS
        return _FakeJointState(
            angles=list(self.q),
            velocities=[0.0] * NUM_JOINTS,
            efforts=effs,
        )

    def get_arm_motor_state(self) -> _FakeMotorState:
        return _FakeMotorState(
            motor_temperatures=[32.0] * NUM_JOINTS,
            error_ids=[0] * NUM_JOINTS,
        )

    def get_eef_joint_state(self) -> _FakeEEFJointState:
        return _FakeEEFJointState(
            eef_pos=[self.eef_pos_mm],
            eef_vel=[0.0],
            eef_eff=[0.4],
        )

    def get_eef_motor_state(self) -> _FakeEEFMotorState:
        return _FakeEEFMotorState(
            eef_motor_temp=[30.5],
            eef_error_id=[0],
        )

    def get_eef_mode(self) -> dict:
        return {"has_eef": True, "current_mode": self.eef_mode}

    def switch_eef_control_mode(self, target_mode: Any, timeout_ms: int = 3000) -> bool:
        self.calls.append(f"switch_eef_control_mode:{target_mode}")
        self.eef_mode = str(target_mode)
        return True

    def set_eef_speed(self, speed: float) -> bool:
        self.calls.append("set_eef_speed")
        self.last_eef_speed = float(speed)
        return True

    def move_eef(self, pos: List[float], options: Any = None, timeout_ms: int = 500) -> bool:
        self.calls.append("move_eef")
        self.last_eef_pos = list(pos)
        self.last_eef_opts = options
        self.eef_pos_mm = float(pos[0])
        return True

    def clear_eef_motor_err(self) -> bool:
        self.calls.append("clear_eef_motor_err")
        return True

    def get_end_pose(self) -> Any:
        if getattr(self, "end_pose", None) is not None:
            return self.end_pose
        return None

    def move_end_pose(self, pose: Any, options: Any = None, timeout_ms: int = 500) -> bool:
        self.calls.append("move_end_pose")
        self.moved = True
        self.last_cartesian_pose = pose
        self.last_cartesian_opts = options
        if isinstance(pose, dict):
            from types import SimpleNamespace
            self.end_pose = SimpleNamespace(
                position=tuple(pose["position"]),
                orientation=tuple(pose["orientation"]),
            )
        return True

    def acquire_control(self, lease_ms: int = 15000, renew_period_s: float = 5.0) -> bool:
        self.calls.append("acquire_control")
        self.control_acquired = True
        self.fsm_state = "RUNNING"
        return True

    def release_control(self) -> None:
        self.calls.append("release_control")
        self.control_acquired = False
        self.fsm_state = "IDLE"

    def switch_controller(self, controller: Any, timeout_ms: int = 5000) -> bool:
        self.calls.append(f"switch_controller:{controller}")
        self.controller_state = str(controller)
        return True

    def set_arm_speed(self, speeds: List[float]) -> bool:
        self.calls.append("set_arm_speed")
        self.last_speeds = list(speeds)
        return True

    def move_joint(self, q: List[float], options: Any = None, timeout_ms: int = 500) -> bool:
        self.calls.append("move_joint")
        self.moved = True
        self.last_move_opts = options
        self.q = list(q)
        return True

    def set_arm_emergency_stop(self, mode: bool) -> bool:
        self.calls.append(f"set_arm_emergency_stop:{mode}")
        if mode:
            self.fsm_state = "ESTOP"
            self.controller_state = "idle"
        return True

    def clear_error(self) -> bool:
        self.calls.append("clear_error")
        return True

    def close(self) -> None:
        self.calls.append("close")


def test_7dof_velocity_and_acceleration_clamping():
    sup = SafetySupervisor(SafetyLimits())
    sup.apply_profile("debutant")
    dt = 0.02
    q_curr = [0.0, -0.45, 0.0, -0.95, 0.0, 0.35, 0.0]
    q_goal = [1.5, -0.45, 0.0, -0.95, 0.0, 0.35, 0.0]

    cmd = sup.compute_safe_position_command(q_curr, q_goal, dt)
    assert len(cmd.q_cmd) == 7
    assert cmd.clamped_velocity
    assert abs(cmd.v_cmd[0]) <= sup.limits.effective_max_vel()[0] + 1e-6


def test_7dof_torque_window_and_collision_trip():
    sup = SafetySupervisor(SafetyLimits())
    sup.apply_profile("debutant")
    eff_t = sup.limits.effective_max_torque()
    assert len(eff_t) == 7

    tripped, reason, _ = sup.check_torque_and_collision([0.5] * 7)
    assert not tripped and reason is None

    over = [0.5] * 7
    over[1] = eff_t[1] * 1.25
    tripped, reason, _ = sup.check_torque_and_collision(over)
    assert tripped
    assert "J2" in (reason or "")
    assert sup.collision_tripped
    assert not sup.is_safe_to_move


def test_p7_driver_strictly_readonly_on_connect_and_safe_on_arm():
    fake = FakeP7Client()
    drv = AirbotP7Driver(
        backend="grpc",
        host="192.168.25.201",
        port=50071,
        client_factory=lambda: fake,
    )
    ctrl = RobotController(drv, endpoint_label="AIRBOT P7 gRPC (192.168.25.201:50071)")

    # 1) After connect + 20 control loop ticks: MUST NOT acquire control, switch controller, or move!
    assert ctrl.control_armed is False
    for _ in range(20):
        ctrl.step_once(0.02)
    assert fake.moved is False
    assert "acquire_control" not in fake.calls
    assert "move_joint" not in fake.calls
    assert not any(c.startswith("switch_controller") for c in fake.calls)

    # 2) Motion commands while disarmed MUST be rejected
    try:
        ctrl.apply_pose("gauche")
        assert False, "Expected RuntimeError when disarmed"
    except RuntimeError:
        pass
    assert fake.moved is False

    # 3) Explicit arming acquires lease, sets speed limits, and allows torque-capped motion
    ctrl.arm_control()
    assert ctrl.control_armed is True
    assert "acquire_control" in fake.calls
    assert "set_arm_speed" in fake.calls
    assert len(fake.last_speeds) == 7

    ctrl.apply_pose("gauche")
    ctrl.step_once(0.02)
    assert fake.moved is True
    assert fake.last_move_opts is not None
    assert len(fake.last_move_opts["eff"]) == 7

    # 4) Disarm returns to idle and releases control lease
    ctrl.disarm_control()
    assert ctrl.control_armed is False
    assert "release_control" in fake.calls
    assert any("idle" in c for c in fake.calls if c.startswith("switch_controller"))


def test_obstacle_simulation_triggers_collision_stop_7dof():
    ctrl = RobotController()
    assert ctrl.control_armed is False
    assert ctrl.state.q and len(ctrl.state.q) == 7
    ctrl.arm_control()
    assert ctrl.control_armed is True
    ctrl.inject_obstacle(joint_index=1)
    for _ in range(15):
        ctrl.step_once(0.02)
        if ctrl.supervisor.collision_tripped:
            break
    assert ctrl.supervisor.collision_tripped
    assert not ctrl.control_armed
    ctrl.reset_faults()
    assert ctrl.supervisor.is_safe_to_move
    # Must stay locked after reset until explicitly armed
    assert ctrl.control_armed is False


def _find_free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _http_json(url: str, method: str = "GET", payload: dict | None = None) -> tuple[int, dict]:
    data = json.dumps(payload).encode("utf-8") if payload is not None else None
    req = urllib.request.Request(
        url,
        data=data,
        method=method,
        headers={"Content-Type": "application/json"} if data is not None else {},
    )
    try:
        with urllib.request.urlopen(req, timeout=5) as resp:
            return resp.status, json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read().decode("utf-8"))


def test_http_and_websocket_api_7dof():
    port = _find_free_port()
    app = create_app(RobotController())
    config = uvicorn.Config(app, host="127.0.0.1", port=port, log_level="error")
    server = uvicorn.Server(config)
    thread = threading.Thread(target=server.run, daemon=True)
    thread.start()

    base = f"http://127.0.0.1:{port}"
    for _ in range(40):
        try:
            code, snap = _http_json(f"{base}/api/state")
            if code == 200:
                break
        except Exception:
            time.sleep(0.05)

    try:
        assert snap["state"]["num_joints"] == 7
        assert len(snap["state"]["q"]) == 7
        # MUST ALWAYS start locked (control_armed=False) on every backend
        assert snap["control_armed"] is False

        # Pose command while locked must be rejected with 400
        code, res = _http_json(f"{base}/api/command", "POST", {"pose": "gauche"})
        assert code == 400 and res["ok"] is False

        # POST /api/arm without explicit {"confirm": true} MUST be rejected
        code, res = _http_json(f"{base}/api/arm", "POST", {})
        assert code == 400 and res["ok"] is False

        # POST /api/arm with confirm=True but missing/stale arm_token MUST be rejected
        code, res = _http_json(f"{base}/api/arm", "POST", {"confirm": True})
        assert code == 400 and res["ok"] is False
        code, res = _http_json(f"{base}/api/arm", "POST", {"confirm": True, "arm_token": "stale-token"})
        assert code == 400 and res["ok"] is False

        # Arm with explicit confirmation + fresh arm_token -> pose command succeeds
        token1 = snap["arm_token"]
        code, res = _http_json(f"{base}/api/arm", "POST", {"confirm": True, "arm_token": token1})
        assert code == 200 and res["snapshot"]["control_armed"] is True

        # Disarm -> pose command rejected again AND arm_token rotates
        code, res = _http_json(f"{base}/api/disarm", "POST", {})
        assert code == 200 and res["snapshot"]["control_armed"] is False
        token2 = res["snapshot"]["arm_token"]
        assert token2 != token1
        code, res = _http_json(f"{base}/api/arm", "POST", {"confirm": True, "arm_token": token1})
        assert code == 400 and res["ok"] is False
        code, res = _http_json(f"{base}/api/command", "POST", {"pose": "gauche"})
        assert code == 400 and res["ok"] is False

        # Re-arm with rotated arm_token -> pose command succeeds
        code, res = _http_json(f"{base}/api/arm", "POST", {"confirm": True, "arm_token": token2})
        assert code == 200 and res["snapshot"]["control_armed"] is True

        code, res = _http_json(f"{base}/api/command", "POST", {"pose": "gauche"})
        assert code == 200 and res["ok"] is True

        # Gripper API: open / speed & effort limits / half / close / idle
        code, res = _http_json(f"{base}/api/gripper", "POST", {"speed_mms": 80, "effort_limit": 4.5})
        assert code == 200 and res["snapshot"]["state"]["gripper_limits"]["max_speed_mms"] == 80.0
        assert res["snapshot"]["state"]["gripper_limits"]["max_effort"] == 4.5

        code, res = _http_json(f"{base}/api/gripper", "POST", {"action": "open"})
        assert code == 200 and res["snapshot"]["state"]["target_gripper"] == 1.0

        code, res = _http_json(f"{base}/api/gripper", "POST", {"action": "idle"})
        assert code == 200 and res["snapshot"]["state"]["eef_mode"] == "idle"

        # PTP mode via HTTP API (preview then execute)
        code, res = _http_json(f"{base}/api/mode", "POST", {"mode": "ptp"})
        assert code == 200 and res["snapshot"]["mode"] == "ptp"
        code, res = _http_json(f"{base}/api/ptp", "POST", {"pose": "droite", "velocity_scaling": 0.15, "acceleration_scaling": 0.2})
        assert code == 200 and res["snapshot"]["ptp"]["velocity_scaling"] == 0.15
        assert res["snapshot"]["ptp"]["acceleration_scaling"] == 0.2

        # E-Stop & Reset -> must stay locked after reset
        code, res = _http_json(f"{base}/api/estop", "POST", {})
        assert code == 200 and res["snapshot"]["safety"]["estop_active"] is True
        code, res = _http_json(f"{base}/api/reset", "POST", {})
        assert code == 200 and res["snapshot"]["safety"]["safe_to_move"] is True
        assert res["snapshot"]["control_armed"] is False

        # Reset IDLE endpoint requires explicit confirmation and keeps control locked in IDLE
        code, res = _http_json(f"{base}/api/reset-idle", "POST", {})
        assert code == 400 and res["ok"] is False
        code, res = _http_json(f"{base}/api/reset-idle", "POST", {"confirm": True})
        assert code == 200 and res["ok"] is True
        assert res["result"]["fsm_state"] == "IDLE"
        assert res["snapshot"]["control_armed"] is False

        # WebSocket snapshot has 7 joints
        async def check_ws():
            async with websockets.connect(f"ws://127.0.0.1:{port}/ws") as ws:
                first = json.loads(await ws.recv())
                assert len(first["state"]["q"]) == 7

        asyncio.run(check_ws())
    finally:
        server.should_exit = True
        thread.join(timeout=3)


def test_p7_gripper_readonly_then_armed_csp():
    fake = FakeP7Client()
    drv = AirbotP7Driver(
        backend="grpc",
        host="192.168.25.201",
        port=50071,
        client_factory=lambda: fake,
    )
    ctrl = RobotController(drv, endpoint_label="AIRBOT P7 gRPC (192.168.25.201:50071)")

    # Connect must NOT switch EEF mode or move gripper
    assert "move_eef" not in fake.calls
    assert not any(c.startswith("switch_eef_control_mode") for c in fake.calls)
    assert ctrl.state.eef_detected is True
    assert ctrl.state.eef_dof == 1

    # Disarmed gripper command must be rejected
    try:
        ctrl.handle_gripper_command({"action": "open"})
        assert False, "Expected RuntimeError when disarmed"
    except RuntimeError:
        pass
    assert "move_eef" not in fake.calls

    # Arm, adjust gripper limits, open -> switches EEF to csp, sets speed & effort ceiling
    ctrl.arm_control()
    ctrl.handle_gripper_command({"speed_mms": 65, "effort_limit": 4.0})
    ctrl.handle_gripper_command({"action": "open"})
    assert "switch_eef_control_mode:csp" in fake.calls
    assert fake.last_eef_speed == 65.0
    assert fake.last_eef_pos == [70.0]
    assert fake.last_eef_opts["eff"] == [4.0]

    # Disarm must return EEF to idle
    ctrl.disarm_control()
    assert "switch_eef_control_mode:idle" in fake.calls


def test_p7_ptp_mode_readonly_then_armed_planning():
    fake = FakeP7Client()
    drv = AirbotP7Driver(
        backend="grpc",
        host="192.168.25.201",
        port=50071,
        client_factory=lambda: fake,
    )
    ctrl = RobotController(drv, endpoint_label="AIRBOT P7 gRPC (192.168.25.201:50071)")

    # Preview-only staging while disarmed must NEVER move or switch controller
    ctrl.handle_ptp_command({"pose": "gauche", "preview_only": True})
    assert fake.moved is False
    assert not any(c.startswith("switch_controller") for c in fake.calls)

    # Execute PTP while disarmed must be rejected
    try:
        ctrl.handle_ptp_command({"pose": "gauche"})
        assert False, "Expected RuntimeError when disarmed"
    except RuntimeError:
        pass
    assert fake.moved is False

    # Arm -> execute PTP -> switches to planning_control & sends clamped velocity/accel/eff
    ctrl.arm_control()
    ctrl.handle_ptp_command({"pose": "gauche", "velocity_scaling": 0.99, "acceleration_scaling": 0.99})
    assert "switch_controller:planning_control" in fake.calls
    assert fake.moved is True
    assert fake.last_move_opts["motion_type"] == "ptp"
    assert fake.last_move_opts["velocity_scaling_factor"] <= 0.50
    assert fake.last_move_opts["acceleration_scaling_factor"] <= 0.50
    assert len(fake.last_move_opts["eff"]) == 7

    # Disarm returns to idle
    ctrl.disarm_control()
    assert "switch_controller:idle" in fake.calls


def test_p7_reset_to_idle_normal_and_handover_preempt():
    from types import SimpleNamespace

    # Scenario 1: Another client holds the lease (default acquire fails),
    # handover client with source_name='teleoperation' preempts and switches to IDLE with zero motion.
    shared_state = {"fsm": "SERVO_CONTROL", "ctrl": "csp", "hard_estop": False}
    handover_sources = []

    class StuckClient(FakeP7Client):
        def __init__(self, source_name: str = "default"):
            super().__init__()
            self.source_name = source_name

        def get_service_state(self):
            return SimpleNamespace(
                fsm_state=shared_state["fsm"],
                controller_state=shared_state["ctrl"],
                valid=True,
                service_state=True,
            )

        def acquire_control(self, lease_ms: int = 15000, renew_period_s: float = 5.0, preempt: bool = False) -> bool:
            self.calls.append(f"acquire:{self.source_name}:preempt={preempt}")
            if self.source_name == "teleoperation" and preempt:
                return True
            return False

        def switch_controller(self, controller, timeout_ms: int = 5000) -> bool:
            self.calls.append(f"switch_controller:{controller}")
            if str(controller) == "idle" and not shared_state["hard_estop"]:
                shared_state["fsm"] = "IDLE"
                shared_state["ctrl"] = "idle"
                return True
            return False

    clients = []

    def factory(source_name: str = "default"):
        handover_sources.append(source_name)
        c = StuckClient(source_name=source_name)
        clients.append(c)
        return c

    drv = AirbotP7Driver(backend="grpc", host="192.168.25.201", port=50071, client_factory=factory)
    ctrl = RobotController(drv, endpoint_label="AIRBOT P7 gRPC (192.168.25.201:50071)")
    assert ctrl.control_armed is False
    assert ctrl.state.fsm_state == "SERVO_CONTROL"

    res = ctrl.reset_to_idle()
    assert res["ok"] is True
    assert res["preempted"] is True
    assert res["fsm_state"] == "IDLE"
    assert res["needs_physical_reboot"] is False
    assert ctrl.control_armed is False
    assert "teleoperation" in handover_sources
    # Main client must NEVER have called switch_controller when acquire_control returned False
    assert not any(c.startswith("switch_controller") for c in clients[0].calls)
    # Zero motion commands on every client
    assert all(c.moved is False for c in clients)

    # Scenario 2: Still stuck in EMERGENCY_STOPPED -> reports needs_physical_reboot=True honestly
    shared_state["hard_estop"] = True
    shared_state["fsm"] = "EMERGENCY_STOPPED"
    shared_state["ctrl"] = "idle"
    res2 = ctrl.reset_to_idle()
    assert res2["ok"] is False
    assert res2["needs_physical_reboot"] is True
    assert res2["fsm_state"] == "EMERGENCY_STOPPED"
    assert "EMERGENCY_STOPPED" in res2["message"]
    assert ctrl.control_armed is False

    # Scenario 3: Gripper fails to switch to IDLE or retains a motor fault -> must NOT mask as ok=True
    class FaultyGripperClient(FakeP7Client):
        def __init__(self, fail_idle: bool = False, fault_code: int = 0):
            super().__init__()
            self.fail_idle = fail_idle
            self.fault_code = fault_code
            self.eef_mode = "csp"

        def clear_eef_motor_err(self):
            raise NotImplementedError("unsupported on gRPC")

        def switch_eef_control_mode(self, mode, timeout_ms: int = 3000) -> bool:
            if self.fail_idle:
                return False
            self.eef_mode = str(mode)
            return True

        def get_eef_mode(self):
            return {"has_eef": True, "current_mode": self.eef_mode}

        def get_eef_motor_state(self):
            return SimpleNamespace(valid=True, eef_temp=[30.0], eef_error_id=[self.fault_code])

    drv_eef_stuck = AirbotP7Driver(
        backend="grpc", host="192.168.25.201", port=50071, client_factory=lambda: FaultyGripperClient(fail_idle=True)
    )
    ctrl_eef_stuck = RobotController(drv_eef_stuck, endpoint_label="AIRBOT P7 gRPC")
    res_eef_stuck = ctrl_eef_stuck.reset_to_idle()
    assert res_eef_stuck["ok"] is False
    assert res_eef_stuck["eef_idle"] is False
    assert res_eef_stuck["needs_physical_reboot"] is True

    drv_eef_err = AirbotP7Driver(
        backend="grpc", host="192.168.25.201", port=50071, client_factory=lambda: FaultyGripperClient(fault_code=42)
    )
    ctrl_eef_err = RobotController(drv_eef_err, endpoint_label="AIRBOT P7 gRPC")
    res_eef_err = ctrl_eef_err.reset_to_idle()
    assert res_eef_err["ok"] is False
    assert res_eef_err["eef_error"] == 42
    assert res_eef_err["needs_physical_reboot"] is True


def test_p7_readonly_never_trips_estop_on_j2_gravity_or_spike():
    class SpikeClient(FakeP7Client):
        def __init__(self):
            super().__init__()
            self.spike_torque = [0.0, 25.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        def get_arm_joint_state(self):
            return _FakeJointState(angles=list(self.q), velocities=[0.0] * 7, efforts=list(self.spike_torque))

    fake = SpikeClient()
    drv = AirbotP7Driver(backend="grpc", host="192.168.25.201", port=50071, client_factory=lambda: fake)
    ctrl = RobotController(drv, endpoint_label="AIRBOT P7 gRPC (192.168.25.201:50071)")
    assert ctrl.control_armed is False

    # Even with a huge transient torque spike while disarmed / after reset_to_idle,
    # step_once MUST NEVER trip collision_tripped or send set_arm_emergency_stop(True).
    for _ in range(10):
        ctrl.step_once(0.02)
    assert ctrl.supervisor.collision_tripped is False
    assert ctrl.supervisor.estop_active is False
    assert "set_arm_emergency_stop:True" not in fake.calls

    # And when armed, normal static J2 gravity torque (9.59 N·m) must NOT false-trip in debutant profile
    fake.spike_torque = [0.0, 9.59, 0.0, 0.0, 0.0, 0.0, 0.0]
    ctrl.arm_control()
    ctrl.step_once(0.02)
    assert ctrl.supervisor.collision_tripped is False
    assert ctrl.control_armed is True

    # Real over-torque above ceiling while armed MUST still trip immediately
    fake.spike_torque = [0.0, 25.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    ctrl.step_once(0.02)
    assert ctrl.supervisor.collision_tripped is True
    assert ctrl.control_armed is False
    assert "set_arm_emergency_stop:True" in fake.calls


def test_p7_real_driver_j4_moves_both_directions_without_fk_z_floor_block():
    fake = FakeP7Client()
    fake.q = [1.153, -1.291, -0.092, -0.994, -0.084, -0.377, -1.531]
    drv = AirbotP7Driver(backend="grpc", host="192.168.25.201", port=50071, client_factory=lambda: fake)
    ctrl = RobotController(drv, endpoint_label="AIRBOT P7 gRPC (192.168.25.201:50071)")
    ctrl.arm_control()

    # Command J4 more negative (raising elbow on real P7, which approximate FK falsely flagged as z_floor)
    q_up = list(fake.q)
    q_up[3] -= 0.25
    ctrl.set_target_joint_q(q_up)
    snap = ctrl.step_once(0.02)
    assert snap["safety"]["active_clamps"]["z_floor"] is False
    assert fake.q[3] < -0.994

    # Command J4 more positive (other direction) -> also moves cleanly after smooth accel ramp
    prev_j4 = fake.q[3]
    q_down = list(fake.q)
    q_down[3] += 0.25
    ctrl.set_target_joint_q(q_down)
    for _ in range(5):
        snap2 = ctrl.step_once(0.02)
    assert snap2["safety"]["active_clamps"]["z_floor"] is False
    assert fake.q[3] > prev_j4


def test_p7_cartesian_pose_control_readonly_and_armed_limits():
    from types import SimpleNamespace
    import math

    fake = FakeP7Client()
    fake.end_pose = SimpleNamespace(
        position=(0.30, 0.05, 0.35),
        orientation=(0.0, 0.0, 0.0, 1.0),
    )
    drv = AirbotP7Driver(backend="grpc", host="192.168.25.201", port=50071, client_factory=lambda: fake)
    ctrl = RobotController(drv, endpoint_label="AIRBOT P7 gRPC (192.168.25.201:50071)")

    # Must start read-only and reject Cartesian motion commands
    assert ctrl.control_armed is False
    try:
        ctrl.handle_cartesian_command({"delta": {"z_mm": 20}})
        assert False, "Cartesian move must fail while disarmed"
    except RuntimeError:
        pass
    assert "move_end_pose" not in fake.calls

    # Arm and switch to cartesian mode -> zero jump on first tick
    ctrl.arm_control()
    ctrl.set_mode("cartesian")
    snap0 = ctrl.step_once(0.02)
    assert snap0["mode"] == "cartesian"
    assert "move_end_pose" in fake.calls
    assert abs(fake.last_cartesian_pose["position"][2] - 0.35) < 1e-4

    # Command a large +100 mm Z and +30 deg pitch move -> strictly rate-limited in linear & angular velocity
    ctrl.handle_cartesian_command({"delta": {"z_mm": 100.0, "pitch_deg": 30.0}})
    snap1 = ctrl.step_once(0.02)
    assert snap1["safety"]["active_clamps"]["velocity"] is True
    dz = fake.last_cartesian_pose["position"][2] - 0.35
    max_step = ctrl.supervisor.limits.effective_max_linear_vel() * 0.02
    assert 0.0 < dz <= max_step + 1e-6
    assert len(fake.last_cartesian_opts["eff"]) == 7
    assert fake.last_cartesian_opts["eff"] == ctrl.supervisor.limits.effective_max_torque()

    # Over-torque collision stop must still trip immediately in Cartesian mode
    fake.spike_torque = [0.0, 25.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    ctrl.step_once(0.02)
    assert ctrl.supervisor.collision_tripped is True
    assert ctrl.control_armed is False
    assert "set_arm_emergency_stop:True" in fake.calls


def test_sim_cartesian_moves_tcp_xyz_and_rpy():
    ctrl = RobotController()
    ctrl.arm_control()
    ctrl.set_mode("cartesian")
    snap0 = ctrl.get_snapshot()
    start_pos = list(snap0["cartesian"]["position"])
    start_pitch = snap0["cartesian"]["rpy_deg"][1]

    # Move +40 mm in Z and -15 deg in Pitch in Simulation
    ctrl.handle_cartesian_command({"delta": {"z_mm": 40.0, "pitch_deg": -15.0}})
    for _ in range(120):
        # Advance simulator wall clock by one 20 ms tick
        ctrl.driver._last_t -= 0.02
        snap = ctrl.step_once(0.02)

    end_pos = snap["cartesian"]["position"]
    end_pitch = snap["cartesian"]["rpy_deg"][1]
    assert end_pos[2] > start_pos[2] + 0.015
    assert end_pitch < start_pitch - 3.0


def test_p7_startup_tolerates_initial_joint_state_error_and_fallback_stays_disarmed():
    """Transient get_arm_joint_state error must not drop P7 to Simulation, and any Sim fallback stays disarmed."""
    from backend.server import build_initial_controller

    class FlakyInitialJointClient(FakeP7Client):
        def __init__(self) -> None:
            super().__init__()
            self.js_calls = 0

        def get_arm_joint_state(self) -> Any:
            self.js_calls += 1
            if self.js_calls == 1:
                raise RuntimeError("UNAVAILABLE: initial joint state stream not ready")
            return super().get_arm_joint_state()

    fake = FlakyInitialJointClient()
    drv = AirbotP7Driver(backend="grpc", host="192.168.25.201", port=50071, client_factory=lambda: fake)
    ctrl = RobotController(drv, endpoint_label="AIRBOT P7 gRPC (test)")
    snap = ctrl.get_snapshot()
    assert snap["connection"]["driver"] == "p7_grpc"
    assert snap["control_armed"] is False
    assert snap["meta"]["pid"] > 0
    assert "controller.py" in snap["meta"]["controller_file"]

    # Fallback to Simulation when P7 is unreachable MUST stay disarmed (IDLE)
    sim_ctrl = build_initial_controller(backend="p7_grpc", host="127.0.0.1", port=1)
    sim_snap = sim_ctrl.get_snapshot()
    assert sim_snap["connection"]["driver"] == "simulation"
    assert sim_snap["control_armed"] is False
    assert sim_snap["service"]["fsm_state"] == "IDLE"


def test_sensitive_contact_detection_baseline_and_sensitivity_slider():
    """Dynamic contact detection must stop on light touch above gravity baseline without false-tripping at rest."""
    fake = FakeP7Client()
    fake.spike_torque = [0.0, 9.59, 0.0, -4.2, 0.0, 0.0, 0.0]
    drv = AirbotP7Driver(backend="grpc", host="192.168.25.201", port=50071, client_factory=lambda: fake)
    ctrl = RobotController(drv, endpoint_label="AIRBOT P7 gRPC (test)")

    # Read-only mode: even a sudden spike never trips
    fake.spike_torque = [0.0, 14.0, 0.0, -4.2, 0.0, 0.0, 0.0]
    snap = ctrl.step_once(0.02)
    assert snap["safety"]["collision_tripped"] is False
    assert "set_arm_emergency_stop:True" not in fake.calls

    # Return to static gravity and arm control
    fake.spike_torque = [0.0, 9.59, 0.0, -4.2, 0.0, 0.0, 0.0]
    ctrl.step_once(0.02)
    ctrl.arm_control()
    for _ in range(10):
        snap = ctrl.step_once(0.02)
        assert snap["safety"]["collision_tripped"] is False

    # Light human push (+2.5 N·m on J2 -> 12.09 N·m, well below 18 N·m absolute ceiling) MUST trip within 2 ticks
    fake.spike_torque = [0.0, 12.09, 0.0, -4.2, 0.0, 0.0, 0.0]
    ctrl.step_once(0.02)
    snap = ctrl.step_once(0.02)
    assert snap["safety"]["collision_tripped"] is True
    assert snap["control_armed"] is False
    assert snap["safety"]["trip_joint"] == 1
    assert "set_arm_emergency_stop:True" in fake.calls

    # Reset, increase sensitivity to 200%, and verify an even lighter touch (+1.6 N·m on J2) trips
    ctrl.reset_faults()
    ctrl.update_limits({"contact_sensitivity": 2.0})
    fake.spike_torque = [0.0, 9.59, 0.0, -4.2, 0.0, 0.0, 0.0]
    ctrl.step_once(0.02)
    ctrl.arm_control()
    fake.spike_torque = [0.0, 11.19, 0.0, -4.2, 0.0, 0.0, 0.0]
    ctrl.step_once(0.02)
    snap = ctrl.step_once(0.02)
    assert snap["safety"]["collision_tripped"] is True
    assert snap["safety"]["trip_joint"] == 1


def test_singularity_detection_and_avoidance():
    """Kinematic singularity avoidance must guard elbow/wrist/overhead singularities without trapping escape."""
    import math
    from backend.kinematics import assess_singularity, forward_kinematics_pose, solve_cartesian_ik_step

    # Safe bent posture -> risk ok, full speed
    safe_q = [0.0, -0.45, 0.0, -0.95, 0.0, 0.35, 0.0]
    s_ok = assess_singularity(safe_q)
    assert s_ok["risk"] == "ok"
    assert s_ok["velocity_scale"] == 1.0

    # Elbow (J4≈0) and wrist (J6≈0) singular posture -> critical risk, reduced velocity
    sing_q = [0.0, -0.45, 0.0, -0.02, 0.0, 0.01, 0.0]
    s_crit = assess_singularity(sing_q)
    assert s_crit["risk"] == "critical"
    assert s_crit["velocity_scale"] < 0.5
    assert s_crit["near_elbow"] is True
    assert s_crit["near_wrist"] is True

    # Joint-space guard: block moving into J4/J6 singularity from safe posture, but allow escaping away from 0
    sup = SafetySupervisor(SafetyLimits())
    q_near = [0.0, -0.45, 0.0, -0.15, 0.0, 0.12, 0.0]
    q_into_sing = [0.0, -0.45, 0.0, 0.0, 0.0, 0.0, 0.0]
    for _ in range(40):
        cmd = sup.compute_safe_position_command(q_near, q_into_sing, 0.02, enforce_z_floor=False)
        q_near = cmd.q_cmd
    assert abs(q_near[3]) >= 0.119
    assert abs(q_near[5]) >= 0.079
    assert cmd.clamped_singularity is True

    # Starting inside singularity (J4=0, J6=0): moving AWAY from 0 must be allowed (never trapped)
    q_in = [0.0, -0.45, 0.0, 0.0, 0.0, 0.0, 0.0]
    q_escape = [0.0, -0.45, 0.0, -0.60, 0.0, 0.30, 0.0]
    for _ in range(80):
        cmd = sup.compute_safe_position_command(q_in, q_escape, 0.02, enforce_z_floor=False)
        q_in = cmd.q_cmd
    assert q_in[3] < -0.10
    assert q_in[5] > 0.05

    # Cartesian workspace guard: prevent full-extension (> 0.78m) and overhead base-axis (< 0.12m) singularities
    c_ext = sup.compute_safe_cartesian_command(
        [0.45, 0.0, 0.45], [0.0, 0.0, 0.0, 1.0],
        [0.85, 0.0, 0.60], [0.0, 0.0, 0.0, 1.0],
        0.5, enforce_z_floor=False, q_curr=safe_q,
    )
    assert c_ext.clamped_singularity is True

    c_overhead = sup.compute_safe_cartesian_command(
        [0.20, 0.0, 0.55], [0.0, 0.0, 0.0, 1.0],
        [0.01, 0.0, 0.55], [0.0, 0.0, 0.0, 1.0],
        2.0, enforce_z_floor=False, q_curr=safe_q,
    )
    assert math.hypot(c_overhead.position[0], c_overhead.position[1]) >= 0.119
    assert c_overhead.clamped_singularity is True

    # 7-DOF DLS IK with null-space singularity avoidance stays bounded near singular seed
    _, pos, quat = forward_kinematics_pose(safe_q)
    q_ik = solve_cartesian_ik_step(
        safe_q, [pos[0] + 0.02, pos[1], pos[2]], quat,
        sup.limits.soft_lower(), sup.limits.soft_upper(),
        iterations=6, avoid_singularities=True,
    )
    assert all(math.isfinite(x) for x in q_ik)
    assert abs(q_ik[3]) > 0.2


