"""Tests for transferring the single FCI owner from Cobot to MoveIt and back."""

import pytest

from app.robot_manager import RobotManager


class FakeRobot:
    def __init__(self, robot_ip, enforce_realtime=True):
        self.robot_ip = robot_ip
        self.enforce_realtime = enforce_realtime
        self.mode = type("Mode", (), {"value": "ready"})()
        self.stop_requested = False
        self.closed = False

    def close(self):
        self.closed = True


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
