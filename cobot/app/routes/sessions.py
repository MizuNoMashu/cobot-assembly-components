"""
Endpoint REST per le sessioni (coda FIFO di accesso esclusivo al robot).

POST   /api/sessions        apre una sessione (201 se subito attiva, 202 se in coda)
GET    /api/sessions        stato della coda
GET    /api/sessions/<id>   stato della sessione (funge anche da heartbeat)
DELETE /api/sessions/<id>   chiude la sessione e passa il turno alla successiva

Quando arriva il turno il client riceve l'evento WebSocket `session_active`
(room = client_id, vedi connect?client_id=...).
"""

from flask import Blueprint, request, jsonify

from app.robot_manager import RobotManager
from app.session_manager import UnknownSession

sessions_bp = Blueprint("sessions", __name__, url_prefix="/api/sessions")
manager = RobotManager()


def _unknown():
    return jsonify({"error": "sessione sconosciuta"}), 404


@sessions_bp.route("", methods=["POST"])
def open_session():
    """Open a session.

    Mette in coda una nuova sessione. Se il robot è libero la sessione è
    subito ACTIVE (201), altrimenti WAITING (202) e il client riceve
    l'evento `session_active` al proprio turno.
    ---
    tags:
      - Sessions
    parameters:
      - in: body
        name: body
        schema:
          type: object
          properties:
            client_id:
              type: string
    responses:
      201:
        description: Session active.
      202:
        description: Session queued.
      503:
        description: Robot not connected or locked.
    """
    if not manager.is_connected:
        return jsonify({"error": "robot non connesso"}), 503
    if manager.robot.mode.value == "error_locked":
        return jsonify({"error": "robot in ERROR_LOCKED: eseguire POST /api/robot/recovery"}), 503

    body = request.get_json(silent=True) or {}
    session = manager.sessions.open(client_id=body.get("client_id"))
    return jsonify(session), 201 if session["state"] == "active" else 202


@sessions_bp.route("", methods=["GET"])
def list_sessions():
    """Get the session queue.
    ---
    tags:
      - Sessions
    responses:
      200:
        description: Active session and waiting queue.
    """
    return jsonify(manager.sessions.snapshot()), 200


@sessions_bp.route("/<session_id>", methods=["GET"])
def get_session(session_id):
    """Get a session (also refreshes its idle timer).
    ---
    tags:
      - Sessions
    responses:
      200:
        description: Session state and queue position.
      404:
        description: Unknown session.
    """
    try:
        return jsonify(manager.sessions.get(session_id, touch=True)), 200
    except UnknownSession:
        return _unknown()


@sessions_bp.route("/<session_id>", methods=["DELETE"])
def close_session(session_id):
    """Close a session and hand the turn to the next one.

    Se un'operazione è ancora in corso il turno successivo parte solo
    quando il robot torna libero.
    ---
    tags:
      - Sessions
    responses:
      200:
        description: Session closed.
      404:
        description: Unknown session.
    """
    try:
        return jsonify(manager.sessions.close(session_id)), 200
    except UnknownSession:
        return _unknown()
