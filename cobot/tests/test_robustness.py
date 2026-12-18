"""Frenata morbida, rilascio dei controlli, gripper, diagnostica, durate e anteprima delle traiettorie."""

import gc
import json
import weakref
from types import SimpleNamespace

import numpy as np
import pytest

import franka_controller.gripper as gripper_module
import franka_controller.motion as motion_module
from franka_controller import FrankaRobot, RobotMode
from franka_controller.braking import (
    CartesianBrake,
    QuinticToRest,
    brake_cartesian_pose_control,
    brake_joint_position_control,
    brake_joint_velocity_control,
    joint_brake_profile,
)
from franka_controller.diagnostics import classify_failure, describe_errors, explain, robot_diagnostics
from franka_controller.fly_path import plan_fly_trajectory, simplify_vertices
from franka_controller.gripper import GripperController, GripperNotHomed
from franka_controller.timed import START_TOLERANCE, TimedTrajectory
from franka_controller.trajectory_timing import (
    StopAndGoTrajectory,
    direct_cartesian_duration,
    direct_joint_duration,
    split_duration,
)
from franka_controller.trajectory_validation import (
    FR3_DDQ_MAX,
    FR3_DQ_MAX,
    TrajectoryValidationError,
    ValidationLimits,
    validate_sampled_trajectory,
)

READY = np.array([0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785])


# ---------------------------------------------------------------------------
# Frenata morbida (bug 2: discontinuità allo STOP)
# ---------------------------------------------------------------------------


def test_quintic_brake_boundary_conditions():
    profile = QuinticToRest([0.1, -0.2], [0.8, -0.5], [0.3, 0.0], 0.6)
    assert profile.position(0) == pytest.approx([0.1, -0.2])
    assert profile.velocity(0) == pytest.approx([0.8, -0.5])
    assert profile.acceleration(0) == pytest.approx([0.3, 0.0])
    assert profile.velocity(0.6) == pytest.approx([0.0, 0.0], abs=1e-9)
    assert profile.acceleration(0.6) == pytest.approx([0.0, 0.0], abs=1e-9)
    assert profile.position(0.6) == pytest.approx(np.array([0.1, -0.2]) + np.array([0.8, -0.5]) * 0.3)


def test_brake_profile_respects_deceleration_limit_and_skips_resting_robot():
    state = SimpleNamespace(q_d=np.zeros(7), dq_d=np.full(7, 1.5), ddq_d=np.zeros(7))
    profile = joint_brake_profile(state)
    times = np.linspace(0, profile.duration, 400)
    peak = max(np.max(np.abs(profile.acceleration(t))) for t in times)
    assert peak <= FR3_DDQ_MAX[0] * 0.55
    assert 0.2 <= profile.duration <= 1.5
    resting = SimpleNamespace(q_d=np.zeros(7), dq_d=np.zeros(7), ddq_d=np.zeros(7))
    assert joint_brake_profile(resting) is None


class _Cmd:
    def __init__(self, values):
        self.values = np.asarray(values, dtype=float)
        self.motion_finished = False


class _Period:
    def to_sec(self):
        return 0.001


class _MovingControl:
    """Segue i comandi come farebbe il robot: q_d e dq_d dello stato sono l'ultimo comando."""

    def __init__(self, q0, v0):
        self.q_d = np.asarray(q0, dtype=float)
        self.v = np.asarray(v0, dtype=float)
        self.written = []

    def state(self):
        return SimpleNamespace(q_d=self.q_d, dq_d=self.v, ddq_d=np.zeros(7), q=self.q_d, dq=self.v)

    def readOnce(self):
        return self.state(), _Period()

    def writeOnce(self, command):
        self.v = (command.values - self.q_d) / 0.001
        self.q_d = command.values
        self.written.append(command)


def test_joint_brake_is_continuous_and_ends_at_rest():
    control = _MovingControl(READY, np.full(7, 0.6))
    state, period = control.readOnce()
    duration = brake_joint_position_control(control, state, period, _Cmd)
    commands = np.array([c.values for c in control.written])
    velocity = np.diff(np.vstack([READY, commands]), axis=0) / 0.001
    assert velocity[0] == pytest.approx(np.full(7, 0.6), abs=0.02)  # nessun salto di velocità
    assert np.max(np.abs(np.diff(velocity, axis=0))) < 0.01  # accelerazione continua (per ciclo)
    assert velocity[-1] == pytest.approx(np.zeros(7), abs=0.02)
    assert [c.motion_finished for c in control.written][-1] is True
    assert not any(c.motion_finished for c in control.written[:-1])
    assert len(control.written) == pytest.approx(duration / 0.001, abs=2)


def test_cartesian_brake_is_smooth_and_stops():
    pose = np.eye(4)
    pose[:3, 3] = [0.4, 0.0, 0.3]
    twist = np.array([0.3, 0.0, 0.0, 0.0, 0.0, 0.5])
    brake = CartesianBrake(pose, twist)
    assert brake.pose(0)[:3, 3] == pytest.approx(pose[:3, 3])
    dt = 0.001
    positions = np.array([brake.pose(t)[:3, 3] for t in np.arange(0, brake.duration + dt, dt)])
    velocity = np.diff(positions, axis=0) / dt
    assert velocity[0][0] == pytest.approx(0.3, abs=0.01)
    assert velocity[-1] == pytest.approx(np.zeros(3), abs=0.01)
    assert np.linalg.det(brake.pose(brake.duration / 2)[:3, :3]) == pytest.approx(1.0)

    class Control:
        def __init__(self):
            self.written = []

        def readOnce(self):
            return SimpleNamespace(O_dP_EE_d=twist), _Period()

        def writeOnce(self, command):
            self.written.append(command)

    control = Control()
    brake_cartesian_pose_control(control, SimpleNamespace(O_dP_EE_d=twist), _Period(), pose, lambda p: _Cmd(p.reshape(-1)))
    assert control.written[-1].motion_finished is True and len(control.written) > 150


def test_velocity_brake_ramps_to_zero():
    control = _MovingControl(READY, np.zeros(7))
    brake_joint_velocity_control(control, [0.4] * 7, _Period(), _Cmd)
    values = np.array([c.values for c in control.written])
    assert values[0][0] < 0.4 and values[-1] == pytest.approx(np.zeros(7))
    assert np.all(np.diff(values[:, 0]) <= 1e-9)
    assert control.written[-1].motion_finished is True


# ---------------------------------------------------------------------------
# Controllo rilasciato dopo un movimento interrotto (bug 3)
# ---------------------------------------------------------------------------


class _Hw:
    def __init__(self):
        self.control = None

    def read_once(self):
        return SimpleNamespace(q=READY, q_d=READY, dq=np.zeros(7), robot_mode="Idle")


def _make_franka(monkeypatch):
    def fake_connect(self):
        self._robot = _Hw()
        self.mode = RobotMode.READY

    monkeypatch.setattr(motion_module, "pylibfranka", SimpleNamespace(), raising=False)
    monkeypatch.setattr(gripper_module, "GripperController", lambda *a, **k: SimpleNamespace())
    monkeypatch.setattr(FrankaRobot, "_connect", fake_connect)
    return FrankaRobot(robot_ip="127.0.0.1")


def test_recorded_error_does_not_keep_the_control_alive(monkeypatch):
    franka = _make_franka(monkeypatch)

    class ActiveControl:
        pass

    refs = []

    def failing_motion():
        active_control = ActiveControl()
        refs.append(weakref.ref(active_control))
        try:
            raise RuntimeError("Move command aborted!")
        except RuntimeError as exc:
            franka._enter_error_locked("motion", exc, recoverable=False)
            return False
        finally:
            active_control = None

    assert failing_motion() is False
    gc.collect()
    assert refs[0]() is None  # libfranka lo considera attivo finché l'oggetto è referenziato
    assert franka.last_error.original_exception is None
    assert franka.last_error.exception_type == "RuntimeError"


# ---------------------------------------------------------------------------
# Gripper (bug 4 e 5)
# ---------------------------------------------------------------------------


class _FakeGripperLib:
    max_width = 0.08
    fail_stop = False
    instances = []

    def __init__(self, ip):
        self.calls = []
        _FakeGripperLib.instances.append(self)

    def read_once(self):
        return SimpleNamespace(width=0.04, max_width=_FakeGripperLib.max_width, is_grasped=False, temperature=30)

    def stop(self):
        self.calls.append("stop")
        if _FakeGripperLib.fail_stop:
            raise RuntimeError("Connection reset by peer")
        return True

    def move(self, width, speed):
        self.calls.append("move")
        return True

    def grasp(self, *args):
        self.calls.append("grasp")
        return True

    def homing(self):
        self.calls.append("homing")
        return True


@pytest.fixture
def gripper_lib(monkeypatch):
    _FakeGripperLib.max_width = 0.08
    _FakeGripperLib.fail_stop = False
    _FakeGripperLib.instances.clear()
    monkeypatch.setattr(gripper_module.pylibfranka, "Gripper", _FakeGripperLib, raising=False)
    return _FakeGripperLib


def test_gripper_reads_homing_from_the_device(gripper_lib):
    assert GripperController("ip").is_homed is True
    gripper_lib.max_width = 0.0
    assert GripperController("ip").is_homed is False
    assert GripperController("ip", assume_homed=True).is_homed is True  # snapshot prima della cessione FCI


def test_grasp_is_refused_instead_of_homing_by_itself(gripper_lib):
    gripper_lib.max_width = 0.0
    gripper = GripperController("ip")
    with pytest.raises(GripperNotHomed, match="homing"):
        gripper.grasp(0.04)
    assert "homing" not in gripper.gripper.calls and "grasp" not in gripper.gripper.calls
    assert gripper.mode != gripper_module.GripperMode.ERROR_LOCKED  # un rifiuto non blocca il gripper
    assert gripper.homing() is True
    assert gripper.grasp(0.04) is True


def test_close_does_not_stop_the_gripper_during_fci_handoff(gripper_lib):
    gripper = GripperController("ip")
    inner = gripper.gripper
    gripper.release_connection(stop=False)
    assert "stop" not in inner.calls
    assert gripper.mode == gripper_module.GripperMode.DISCONNECTED


def test_close_releases_even_when_the_connection_is_dead(gripper_lib):
    gripper = GripperController("ip")
    gripper_lib.fail_stop = True
    gripper.release_connection()  # non deve sollevare
    assert gripper.mode == gripper_module.GripperMode.DISCONNECTED
    assert gripper._gripper is None


def test_finger_close_still_closes_the_fingers(gripper_lib):
    gripper = GripperController("ip")
    assert gripper.close(speed=0.1) is True  # non è la disconnessione
    assert gripper.gripper.calls[-1] == "move"


def test_robot_close_frees_everything_with_a_dead_gripper(monkeypatch):
    franka = _make_franka(monkeypatch)

    class DeadGripper:
        def release_connection(self, stop=True):
            raise OSError("I/O error")

    franka.gripper = DeadGripper()
    franka.close()
    assert franka.mode == RobotMode.DISCONNECTED and franka.gripper is None and franka._robot is None
    assert franka.last_error.operation == "close/gripper"


def test_connect_in_reflex_is_reported(monkeypatch):
    def fake_connect(self):
        self._robot = SimpleNamespace(read_once=lambda: SimpleNamespace(robot_mode="Reflex", current_errors=["cartesian_reflex"]))
        self.mode = RobotMode.READY
        self._check_initial_mode()

    monkeypatch.setattr(motion_module, "pylibfranka", SimpleNamespace(), raising=False)
    monkeypatch.setattr(gripper_module, "GripperController", lambda *a, **k: SimpleNamespace())
    monkeypatch.setattr(FrankaRobot, "_connect", fake_connect)
    franka = FrankaRobot(robot_ip="127.0.0.1")
    assert franka.mode == RobotMode.ERROR_LOCKED
    assert "Reflex" in franka.last_error.message and "Recovery" in franka.last_error.message


# ---------------------------------------------------------------------------
# RobotManager: cessione FCI, disconnessione, esito delle operazioni
# ---------------------------------------------------------------------------


@pytest.fixture
def manager():
    from app.robot_manager import RobotManager

    RobotManager._instance = None
    mgr = RobotManager()
    yield mgr
    RobotManager._instance = None


def test_lease_keeps_gripper_state_and_reports_joint_positions(manager, monkeypatch):
    monkeypatch.setenv("COBOT_ENABLE_MOVEIT_DELEGATION", "true")
    created = []

    class Robot:
        def __init__(self, robot_ip="ip", enforce_realtime=True, gripper_homed=False):
            self.robot_ip, self.enforce_realtime = robot_ip, enforce_realtime
            self.mode = SimpleNamespace(value="ready")
            self.stop_requested = False
            self.gripper = SimpleNamespace(is_homed=gripper_homed)
            self.close_args = None
            created.append(self)

        def get_state(self):
            return SimpleNamespace(q=list(READY))

        def close(self, stop_gripper=True):
            self.close_args = stop_gripper

    monkeypatch.setattr("app.robot_manager.FrankaRobot", Robot)
    original = Robot(gripper_homed=True)
    manager.robot = original
    lease = manager.acquire_moveit_lease("lease-1")
    assert original.close_args is False  # il gripper non viene fermato
    assert lease["joint_positions"] == pytest.approx(list(READY))
    manager.release_moveit_lease("lease-1")
    assert manager.robot.gripper.is_homed is True  # l'homing non va perso a ogni Plan


def test_disconnect_frees_the_robot_even_if_close_fails(manager):
    class Robot:
        mode = SimpleNamespace(value="ready")

        def close(self):
            raise RuntimeError("Connection reset by peer")

    manager.robot = Robot()
    manager.disconnect_robot()
    assert manager.robot is None


def test_connection_loss_is_detected_while_idle(manager):
    class Hw:
        def read_once(self):
            raise RuntimeError("libfranka: Connection reset by peer")

    robot = SimpleNamespace(mode=SimpleNamespace(value="ready"), robot=Hw(), connection_lost=False,
                            connection_error=None, stop_requested=False, errors=[])
    manager.robot = robot
    status = manager.status_dict()
    assert status["connection_lost"] is True and "reset" in status["connection_error"]


def test_failed_operation_carries_reason_code_and_diagnostics(manager):
    errors = []
    robot = SimpleNamespace(
        mode=SimpleNamespace(value="error_locked"), errors=errors, stop_requested=False, connection_lost=False,
        read_diagnostics=lambda: {"robot_mode": "Idle", "current_errors": [], "last_motion_errors": []})
    manager.robot = robot
    info = manager.failure_info(0, RuntimeError("libfranka: Move command aborted!"))
    assert info["error_code"] == "safety_rule"
    assert "regola di sicurezza" in info["error"]

    limits = manager.failure_info(0, TrajectoryValidationError("Limiti non rispettati: velocità: giunto 3"))
    assert limits["error_code"] == "limits_rejected" and "giunto 3" in limits["error"]

    errors.append(SimpleNamespace(message="Collisione cartesiana rilevata.", error_type=SimpleNamespace(value="runtime")))
    assert manager.failure_info(0)["error_code"] == "collision"


def test_busy_message_tells_what_is_running(manager):
    manager._current_operation = "execute_trajectory_fly (31 waypoint)"
    manager._cached_state = {"progress": 72.4}
    assert "72%" in manager.busy_message() and "STOP" in manager.busy_message()


# ---------------------------------------------------------------------------
# Diagnostica
# ---------------------------------------------------------------------------


def test_describe_errors_from_objects_and_text():
    assert describe_errors(SimpleNamespace(joint_velocity_violation=True, other=False)) == ["joint_velocity_violation"]
    assert describe_errors("[cartesian_reflex, self_collision_avoidance_violation]") == [
        "cartesian_reflex", "self_collision_avoidance_violation"]
    assert describe_errors("[]") == []
    state = SimpleNamespace(robot_mode="RobotMode.kReflex", current_errors=["a"], last_motion_errors=None)
    assert robot_diagnostics(state) == {"robot_mode": "Reflex", "current_errors": ["a"], "last_motion_errors": []}


def test_classification_and_explanation():
    assert classify_failure("Move command aborted!", {"current_errors": [], "last_motion_errors": []}) == "safety_rule"
    assert classify_failure("Move command aborted!", {"last_motion_errors": ["cartesian_reflex"]}) == "reflex"
    assert classify_failure("Connection reset by peer") == "connection_lost"
    assert classify_failure("x", emergency_stop=True) == "emergency_stop"
    text = explain("Move command aborted!", {"robot_mode": "Idle", "current_errors": [], "last_motion_errors": []}, "safety_rule")
    assert "Desk" in text and "robot_mode=Idle" in text


# ---------------------------------------------------------------------------
# "Tempi MoveIt" (bug 6 e 7)
# ---------------------------------------------------------------------------


def _timed(points):
    names = [f"fr3_joint{i}" for i in range(1, 8)]
    return {"joint_names": names, "points": [
        {"time_from_start": t, "positions": list(READY + np.array([q] * 7) * 0), "velocities": [v] * 7,
         "accelerations": [0.0] * 7} for t, q, v in points]}


def _timed_with_positions(rows):
    data = {"joint_names": [f"fr3_joint{i}" for i in range(1, 8)], "points": []}
    for t, q, v in rows:
        position = READY.copy()
        position[0] = q
        velocity = [0.0] * 7
        velocity[0] = v
        data["points"].append({"time_from_start": t, "positions": position.tolist(),
                               "velocities": velocity, "accelerations": [0.0] * 7})
    return data


def test_limit_violation_names_joint_time_and_value(tmp_path, monkeypatch):
    monkeypatch.setenv("COBOT_REJECTED_DIR", str(tmp_path))
    data = _timed_with_positions([(0, 0.0, 0.0), (0.2, 0.9, 4.5), (0.4, 1.0, 0.0)])
    with pytest.raises(TrajectoryValidationError) as excinfo:
        TimedTrajectory(data).check_limits(ValidationLimits())
    message = str(excinfo.value)
    assert "velocità: giunto 1" in message and "t=" in message and "rad/s" in message
    saved = list(tmp_path.glob("timed_rejected_*.json"))
    assert len(saved) == 1 and json.loads(saved[0].read_text())["trajectory"]["points"]
    assert str(saved[0]) in message


def test_short_final_segment_is_accepted_when_the_real_limits_are_respected():
    # lento ovunque, con un ultimo tratto brevissimo: il poligono di controllo lo avrebbe rifiutato
    rows = [(0.0, 0.0, 0.0), (1.0, 0.1, 0.2), (2.0, 0.2, 0.1), (2.02, 0.201, 0.0)]
    path = TimedTrajectory(_timed_with_positions(rows))
    bound = path.degree * np.diff(path.controls, axis=1) / path.dt[:, None]
    polygon = (path.degree - 1) * np.diff(bound, axis=1) / path.dt[:, None]
    assert np.max(np.abs(polygon)) > 0.8 * FR3_DDQ_MAX[0]  # la stima sui punti di controllo lo rifiutava
    path.check_limits(ValidationLimits())


def test_start_tolerance_accepts_tracking_error_and_names_the_joint_otherwise():
    path = TimedTrajectory(_timed_with_positions([(0.0, 0.0, 0.0), (1.0, 0.1, 0.0)]))
    start = READY.copy()
    path.check_start(start + 1.4e-4)  # scarto tipico a fine movimento: prima falliva (soglia 1e-4)
    bad = start.copy()
    bad[2] += 0.02
    with pytest.raises(ValueError, match=r"giunto 3 si discosta di 0\.0200"):
        path.check_start(bad)
    assert START_TOLERANCE >= 0.001


def test_start_offset_makes_the_first_command_match_the_actual_position():
    path = TimedTrajectory(_timed_with_positions([(0.0, 0.0, 0.0), (1.0, 0.1, 0.0)]))
    actual = READY + 1.4e-4
    path.apply_start_offset(actual)
    assert path.q_at(0.0) == pytest.approx(actual, abs=1e-12)
    assert path.q_at(1.0) == pytest.approx(path.end_point, abs=1e-12)  # a fine corsa nessuno scarto
    first_steps = np.abs(np.diff([path.q_at(t) for t in np.arange(0, 0.01, 0.001)], axis=0))
    assert first_steps.max() < 1e-4  # nessun salto iniziale


# ---------------------------------------------------------------------------
# Durate (C)
# ---------------------------------------------------------------------------


def test_direct_duration_depends_on_distance():
    near = direct_joint_duration(READY, READY + np.array([0.2, 0, 0, 0, 0, 0, 0]), 0.2)
    far = direct_joint_duration(READY, READY + np.array([1.2, 0, 0, 0, 0, 0, 0]), 0.2)
    assert far > 3 * near > 0
    assert far < 25.0  # prima: sempre 5 / 0.2
    assert far == pytest.approx(1.875 * 1.2 / (0.2 * FR3_DQ_MAX[0]), rel=1e-6)
    assert direct_cartesian_duration(0.13, 0.0, 0.2) < direct_cartesian_duration(0.6, 0.0, 0.2)
    assert direct_joint_duration(READY, READY, 0.2) == 1.0  # durata minima


def test_total_duration_is_split_by_joint_distance_and_stretched_when_needed():
    waypoints = [READY + [0.1, 0, 0, 0, 0, 0, 0], READY + [0.4, 0, 0, 0, 0, 0, 0]]
    durations, info = split_duration(READY, waypoints, 8.0)
    assert durations[1] == pytest.approx(3 * durations[0])
    assert info["duration"] == pytest.approx(8.0) and not info["lengthened"]
    short, info = split_duration(READY, waypoints, 0.3)
    assert info["lengthened"] and info["duration"] > 0.3 and info["min_duration"] == pytest.approx(info["duration"], rel=0.5)
    assert all(d > 0 for d in short)


def test_stop_and_go_trajectory_is_one_continuous_session_that_stops_at_every_waypoint():
    waypoints = [READY + [0.1, 0, 0, 0, 0, 0, 0], READY + [0.3, 0.1, 0, 0, 0, 0, 0]]
    durations, _ = split_duration(READY, waypoints, 6.0)
    trajectory = StopAndGoTrajectory(READY, waypoints, durations)
    assert trajectory.q_at(0) == pytest.approx(READY)
    assert trajectory.q_at(durations[0]) == pytest.approx(waypoints[0])
    assert trajectory.q_at(trajectory.duration) == pytest.approx(waypoints[1])
    times, samples = trajectory.sample(0.02)
    assert np.all(np.diff(times) > 0) and times[-1] == pytest.approx(trajectory.duration)
    validate_sampled_trajectory(times, samples)
    near_waypoint = np.abs(trajectory.q_at(durations[0] + 1e-3) - trajectory.q_at(durations[0])).max()
    assert near_waypoint < 1e-6  # velocità nulla nel waypoint


def _dense_moveit_like_path(count, noise=3e-3):
    """Punti fitti all'inizio e alla fine (come MoveIt) con un piccolo scarto casuale tra un punto e l'altro."""
    s = 0.5 - 0.5 * np.cos(np.linspace(0, np.pi, count))
    direction = np.array([0.6, -0.2, 0.3, 0.2, -0.3, 0.2, 0.4])
    rng = np.random.RandomState(1)
    return [READY + direction * x + rng.randn(7) * (noise if 0 < i < count - 1 else 0.0) for i, x in enumerate(s)]


def test_simplified_fly_is_much_faster_than_using_every_moveit_point():
    waypoints = _dense_moveit_like_path(31)[1:]
    full = plan_fly_trajectory(READY, waypoints, blend_radius=0.15, requested_duration=15.5)
    reduced = plan_fly_trajectory(READY, waypoints, blend_radius=0.15, requested_duration=15.5,
                                  simplify_tolerance=0.05)
    assert full.duration > 1.3 * 15.5  # raccordi minuscoli: la curvatura rallenta molto il percorso
    assert reduced.duration == pytest.approx(15.5, rel=0.05)
    assert np.max(np.abs(reduced.end_point - waypoints[-1])) < 1e-9
    # il percorso semplificato resta vicino a quello originale
    times, samples = reduced.sample(0.05)
    original = np.array(waypoints)
    distance = max(np.min(np.linalg.norm(original - q, axis=1)) for q in samples[::5])
    assert distance < 0.15


def test_simplify_keeps_endpoints_and_requested_vertices():
    vertices = [np.array([x, 0.0, 0, 0, 0, 0, 0]) for x in np.linspace(0, 1, 11)]
    assert len(simplify_vertices(vertices, 0.01)) == 2  # tutti allineati
    kept = simplify_vertices(vertices, 0.01, keep=[5])
    assert [round(v[0], 1) for v in kept] == [0.0, 0.5, 1.0]
    assert len(simplify_vertices(vertices, 0.0)) == 11


# ---------------------------------------------------------------------------
# Rotte: la risposta 202 porta la durata vera (bug 11)
# ---------------------------------------------------------------------------


def test_fly_route_returns_real_duration_and_warning(monkeypatch):
    from flask import Flask
    from app.routes import robot as robot_routes

    class Motion:
        def preview_trajectory(self, waypoints, fly, **kwargs):
            assert kwargs["total_duration"] == 15.5 and kwargs["simplify_tolerance"] == 0.05
            return {"duration": 20.1, "requested_duration": 15.5, "lengthened": True,
                    "limited_by": ["curvatura dei raccordi"]}

        def execute_trajectory_fly(self, *a, **k):
            return True

    started = {}
    robot = SimpleNamespace(motion=Motion(), mode=SimpleNamespace(value="ready"), errors=[],
                            stop_requested=False, connection_lost=False)
    manager = robot_routes.manager
    monkeypatch.setattr(manager, "robot", robot, raising=False)
    monkeypatch.setattr(type(manager), "is_busy", property(lambda self: False))
    monkeypatch.setattr(manager, "run_async", lambda func, *a, **k: started.update(kwargs=k) or True)
    app = Flask(__name__)
    app.register_blueprint(robot_routes.robot_bp)
    client = app.test_client()
    waypoints = [[0.0] * 7, [0.1] * 7]
    response = client.post("/api/motion/execute-trajectory-fly", json={
        "waypoints": waypoints, "total_duration": 15.5, "simplify_tolerance": 0.05, "keep_indices": [0]})
    assert response.status_code == 202
    body = response.get_json()
    assert body["duration"] == 20.1 and body["lengthened"] is True
    assert "20.1" in body["warning"] and "15.5" in body["warning"]
    assert started["kwargs"]["total_duration"] == 15.5 and started["kwargs"]["keep_indices"] == [0]
    bad = client.post("/api/motion/execute-trajectory-fly", json={"waypoints": waypoints, "total_duration": -1})
    assert bad.status_code == 400
