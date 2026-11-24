"""
Decorator che consente i comandi al robot solo alla sessione ACTIVE.

Il session_id arriva dall'header `X-Session-Id` o dal campo `session_id` del body.
Con COBOT_REQUIRE_SESSION=0 il controllo è disattivato (test, uso single-client).
"""

import os
from functools import wraps

from flask import g, jsonify, request

from app.robot_manager import RobotManager
from app.session_manager import NotYourTurn, UnknownSession


def sessions_required() -> bool:
    return os.getenv("COBOT_REQUIRE_SESSION", "1") != "0"


def require_session(view):
    @wraps(view)
    def wrapper(*args, **kwargs):
        if not sessions_required():
            return view(*args, **kwargs)

        session_id = request.headers.get("X-Session-Id") or (
            request.get_json(silent=True) or {}
        ).get("session_id")
        if not session_id:
            return jsonify(
                {"error": "session_id richiesto (header X-Session-Id): apri una sessione con POST /api/sessions"}
            ), 400

        try:
            RobotManager().sessions.require_active(session_id)
        except UnknownSession:
            return jsonify({"error": "sessione sconosciuta"}), 404
        except NotYourTurn as exc:
            return jsonify(
                {
                    "error": "la sessione non è attiva",
                    "state": exc.state.value,
                    "position": exc.position,
                    "session_error": exc.error,
                }
            ), 409

        g.session_id = session_id
        return view(*args, **kwargs)

    return wrapper
