import threading
import time

import pytest

from app.session_manager import (
    NotYourTurn,
    SessionManager,
    SessionState,
    UnknownSession,
)


@pytest.fixture
def events():
    return []


@pytest.fixture
def sessions(events):
    mgr = SessionManager(notify=lambda e, p, room: events.append((e, p["session_id"], room)))
    return mgr


def test_first_session_is_active_next_ones_wait_in_fifo_order(sessions, events):
    a = sessions.open("A")
    b = sessions.open("B")
    c = sessions.open("A")  # stesso client, seconda sessione

    assert (a["state"], b["state"], c["state"]) == ("active", "waiting", "waiting")
    assert (b["position"], c["position"]) == (1, 2)

    sessions.close(a["session_id"])
    assert sessions.get(b["session_id"])["state"] == "active"
    assert sessions.get(c["session_id"])["position"] == 1
    assert ("session_active", b["session_id"], "B") in events

    sessions.close(b["session_id"])
    assert sessions.get(c["session_id"])["state"] == "active"


def test_waiting_session_cannot_command_robot(sessions):
    sessions.open("A")
    b = sessions.open("B")

    with pytest.raises(NotYourTurn) as exc:
        sessions.require_active(b["session_id"])
    assert exc.value.state is SessionState.WAITING and exc.value.position == 1
    with pytest.raises(UnknownSession):
        sessions.require_active("nope")


def test_failure_only_invalidates_own_session(sessions):
    a = sessions.open("A")
    b = sessions.open("B")

    sessions.mark_failed(a["session_id"], "boom")
    with pytest.raises(NotYourTurn) as exc:
        sessions.require_active(a["session_id"])
    assert exc.value.state is SessionState.FAILED and exc.value.error == "boom"
    assert sessions.get(b["session_id"])["state"] == "waiting"

    sessions.close(a["session_id"])
    assert sessions.require_active(b["session_id"]).id == b["session_id"]


def test_client_disconnect_closes_queued_and_active_sessions(sessions):
    a1 = sessions.open("A")
    b = sessions.open("B")
    a2 = sessions.open("A")

    sessions.close_client("A")

    assert sessions.get(a1["session_id"])["state"] == "closed"
    assert sessions.get(a2["session_id"])["state"] == "closed"
    assert sessions.get(b["session_id"])["state"] == "active"


def test_cancel_all_drains_queue(sessions, events):
    a = sessions.open("A")
    b = sessions.open("B")

    sessions.cancel_all("emergency_stop")

    assert sessions.get(a["session_id"])["state"] == "cancelled"
    assert sessions.get(b["session_id"])["state"] == "cancelled"
    assert sessions.snapshot() == {"active": None, "queue": []}
    assert ("session_cancelled", b["session_id"], "B") in events


def test_next_session_waits_until_robot_is_idle():
    busy = {"v": True}
    mgr = SessionManager(busy_fn=lambda: busy["v"])
    a = mgr.open("A")  # robot occupato: non parte
    assert a["state"] == "waiting"

    busy["v"] = False
    mgr.poke()
    assert mgr.get(a["session_id"])["state"] == "active"

    b = mgr.open("B")
    busy["v"] = True
    mgr.close(a["session_id"])  # chiusa mentre il robot si muove ancora
    assert mgr.get(b["session_id"])["state"] == "waiting"
    busy["v"] = False
    mgr.poke()
    assert mgr.get(b["session_id"])["state"] == "active"


def test_idle_session_expires_but_not_while_busy():
    busy = {"v": True}
    mgr = SessionManager(busy_fn=lambda: busy["v"], idle_timeout=10)
    busy["v"] = False
    a = mgr.open("A")
    b = mgr.open("B")
    later = time.monotonic() + 11

    busy["v"] = True
    assert mgr.expire_idle(now=later) == []
    busy["v"] = False
    assert mgr.expire_idle(now=later)[0]["state"] == "expired"
    assert mgr.get(b["session_id"])["state"] == "active"


# ---------------------------------------------------------------------------
# Integrazione con RobotManager e route
# ---------------------------------------------------------------------------

flask = pytest.importorskip("flask")


@pytest.fixture
def api(monkeypatch):
    monkeypatch.setenv("COBOT_REQUIRE_SESSION", "1")
    from app.robot_manager import RobotManager
    from app.routes import robot as robot_routes
    from app.routes import sessions as session_routes

    RobotManager._instance = None
    mgr = RobotManager()
    mgr.robot = type("R", (), {
        "mode": type("M", (), {"value": "ready"})(),
        "clear_stop": lambda self: None,
        "stop_requested": False,
        "motion": type("Mo", (), {"go_to_home": lambda self, speed_factor=0.2, progress_callback=None: True})(),
    })()
    monkeypatch.setattr(robot_routes, "manager", mgr)
    monkeypatch.setattr(session_routes, "manager", mgr)
    app = flask.Flask(__name__)
    app.register_blueprint(robot_routes.robot_bp)
    app.register_blueprint(session_routes.sessions_bp)
    yield app.test_client(), mgr
    RobotManager._instance = None


def test_routes_require_active_session(api):
    client, mgr = api

    assert client.post("/api/motion/move-home").status_code == 400

    a = client.post("/api/sessions", json={"client_id": "A"})
    b = client.post("/api/sessions", json={"client_id": "B"})
    assert a.status_code == 201 and b.status_code == 202

    waiting = client.post("/api/motion/move-home", headers={"X-Session-Id": b.json["session_id"]})
    assert waiting.status_code == 409
    assert waiting.json["state"] == "waiting" and waiting.json["position"] == 1

    ok = client.post("/api/motion/move-home", headers={"X-Session-Id": a.json["session_id"]})
    assert ok.status_code == 202
    deadline = time.time() + 5
    while mgr.is_busy and time.time() < deadline:
        time.sleep(0.01)

    assert client.delete(f"/api/sessions/{a.json['session_id']}").status_code == 200
    assert client.get(f"/api/sessions/{b.json['session_id']}").json["state"] == "active"
    assert client.get("/api/sessions/unknown").status_code == 404


def test_failed_operation_marks_session_failed(api):
    client, mgr = api
    mgr.robot.motion.go_to_home = lambda speed_factor=0.2, progress_callback=None: False
    a = client.post("/api/sessions", json={"client_id": "A"}).json
    b = client.post("/api/sessions", json={"client_id": "B"}).json

    client.post("/api/motion/move-home", headers={"X-Session-Id": a["session_id"]})
    deadline = time.time() + 5
    while client.get(f"/api/sessions/{a['session_id']}").json["state"] != "failed":
        assert time.time() < deadline
        time.sleep(0.01)

    again = client.post("/api/motion/move-home", headers={"X-Session-Id": a["session_id"]})
    assert again.status_code == 409 and again.json["state"] == "failed"
    assert client.get(f"/api/sessions/{b['session_id']}").json["state"] == "waiting"


def test_open_session_requires_connected_robot(api):
    client, mgr = api
    mgr.robot = None

    assert client.post("/api/sessions").status_code == 503


def test_debug_state_exposes_sessions_and_timeline(api):
    from app.routes import debug as debug_routes

    client, mgr = api
    debug_routes.manager = mgr
    app = flask.Flask(__name__)
    app.register_blueprint(debug_routes.debug_bp)
    app.register_blueprint(__import__("app.routes.sessions", fromlist=["x"]).sessions_bp)
    web = app.test_client()

    a = web.post("/api/sessions", json={"client_id": "A"}).json
    web.post("/api/sessions", json={"client_id": "B"})
    state = web.get("/api/debug/state").json

    assert state["queue"]["active"]["session_id"] == a["session_id"]
    assert [s["client_id"] for s in state["sessions"]] == ["A", "B"]
    assert [e["event"] for e in state["events"]] == ["session_active", "queue_position"]
    assert b"session debugger" in web.get("/debug").data
