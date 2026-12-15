"""Tests for transferring the single FCI owner from Cobot to MoveIt and back."""

import pytest
import time
from types import SimpleNamespace

from app.robot_manager import RobotManager
from franka_controller.motion import MotionController


class FakeRobot:
    def __init__(self, robot_ip, enforce_realtime=True):
        self.robot_ip = robot_ip
        self.enforce_realtime = enforce_realtime
        self.mode = type("Mode", (), {"value": "ready"})()
        self.stop_requested = False
        self.closed = False

    def close(self):
        self.closed = True


@pytest.mark.parametrize('method', ['execute_trajectory', 'execute_trajectory_fly'])
def test_reject_changed_plan_start(method):
    controller = MotionController(SimpleNamespace(_ensure_can_command=lambda: None,
        get_state=lambda: SimpleNamespace(q_d=[.2]*7)))
    with pytest.raises(ValueError, match='ripianificare'):
        getattr(controller, method)([[0.]*7], check_plan_start=True)


def test_session_survives_delegation(monkeypatch):
    monkeypatch.setenv('COBOT_ENABLE_MOVEIT_DELEGATION','true')
    monkeypatch.setattr('app.robot_manager.FrankaRobot',FakeRobot)
    manager = RobotManager()
    manager.robot = FakeRobot('sim')
    session = manager.sessions.open('pipeline')['session_id']
    manager.acquire_moveit_lease('pipeline')
    try:
        assert not manager.sessions.expire_idle(time.monotonic()+manager.sessions.idle_timeout+1)
    finally:
        manager.release_moveit_lease('pipeline')
        manager.sessions.close(session)
        manager.robot = None


def test_moveit_lease_releases_and_restores_robot(monkeypatch):
    monkeypatch.setenv("COBOT_ENABLE_MOVEIT_DELEGATION", "true")
    monkeypatch.setattr("app.robot_manager.FrankaRobot", FakeRobot)
    manager = RobotManager()
    manager.robot = FakeRobot("172.16.0.2", False)
    manager._moveit_lease = None

    lease = manager.acquire_moveit_lease("moveit-test-lease")

    assert manager.robot is None
    assert manager.status_dict()["delegated_to_moveit"] is True
    assert manager.status_dict()["mode"] == "moveit_delegated"

    restored = manager.release_moveit_lease(lease["lease_id"])

    assert manager.robot.robot_ip == "172.16.0.2"
    assert manager.robot.enforce_realtime is False
    assert restored["status"] == "connected"
    assert manager.status_dict()["delegated_to_moveit"] is False
    manager.robot = None


def test_moveit_lease_rejects_busy_robot(monkeypatch):
    monkeypatch.setenv("COBOT_ENABLE_MOVEIT_DELEGATION", "true")
    manager = RobotManager()
    manager.robot = FakeRobot("172.16.0.2")
    manager._moveit_lease = None
    manager._operation_lock.acquire()
    try:
        with pytest.raises(RuntimeError, match="occupato"):
            manager.acquire_moveit_lease("busy-test-lease")
    finally:
        manager._operation_lock.release()
        manager.robot = None
