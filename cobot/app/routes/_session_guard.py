"""
Decorator che consente i comandi al robot solo alla sessione ACTIVE.

Il session_id arriva dall'header `X-Session-Id` o dal campo `session_id` del body.
Con COBOT_REQUIRE_SESSION=0 il controllo è disattivato (test, uso single-client).
"""

import os
from functools import wraps

from flask import g, jsonify, make_response, request

from app.robot_manager import RobotManager
from app.session_manager import NotYourTurn, UnknownSession


def sessions_required() -> bool:
    return os.getenv("COBOT_REQUIRE_SESSION", "1") != "0"


def _log_command(session_id, status, body, reason=None):
    """Registra ogni comando ricevuto (anche i sincroni, come il gripper, e i rifiutati)."""
    RobotManager().log_event("command", {
        "session_id": session_id,
        "endpoint": request.path,
        "status": status,
        "reason": reason,
        "body": (str(body)[:200] if body else None),
    })


def require_session(view):
    @wraps(view)
    def wrapper(*args, **kwargs):
        body = request.get_json(silent=True) or {}
        session_id = request.headers.get("X-Session-Id") or body.get("session_id")

        def run(sid):
            response = make_response(view(*args, **kwargs))
            _log_command(sid, response.status_code, body)
            return response

        if not sessions_required():
            return run(session_id)

        if not session_id:
            _log_command(None, 400, body, "session_id mancante")
            return jsonify(
                {"error": "session_id richiesto (header X-Session-Id): apri una sessione con POST /api/sessions"}
            ), 400

        try:
            RobotManager().sessions.require_active(session_id)
        except UnknownSession:
            _log_command(session_id, 404, body, "sessione sconosciuta")
            return jsonify({"error": "sessione sconosciuta"}), 404
        except NotYourTurn as exc:
            _log_command(session_id, 409, body, f"sessione non attiva ({exc.state.value})")
            return jsonify(
                {
                    "error": "la sessione non è attiva",
                    "state": exc.state.value,
                    "position": exc.position,
                    "session_error": exc.error,
                }
            ), 409

        g.session_id = session_id
        return run(session_id)

    return wrapper
