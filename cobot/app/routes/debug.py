"""
Debugger: pagina /debug e GET /api/debug/state per monitorare esecuzioni e sessioni.
"""

from pathlib import Path

from flask import Blueprint, jsonify, send_from_directory

from app.robot_manager import RobotManager

debug_bp = Blueprint("debug", __name__)
manager = RobotManager()

_STATIC_DIR = Path(__file__).resolve().parents[1] / "static"


@debug_bp.route("/debug", methods=["GET"])
def debug_page():
    return send_from_directory(_STATIC_DIR, "debug.html")


@debug_bp.route("/api/debug/state", methods=["GET"])
def debug_state():
    return jsonify(
        {
            "status": manager.status_dict(),
            "queue": manager.sessions.snapshot(),
            "sessions": manager.sessions.list_all(),
            "idle_timeout": manager.sessions.idle_timeout,
            "events": list(manager.event_log),
        }
    ), 200
