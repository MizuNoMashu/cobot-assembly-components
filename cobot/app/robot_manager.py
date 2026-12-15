"""
Singleton che gestisce il ciclo di vita di FrankaRobot e serializza le operazioni.

Una sola operazione hardware può girare alla volta (lock). Le operazioni di
movimento vengono eseguite in un thread di background; il WebSocket riceve
la telemetria live via progress_callback.
"""

import inspect
import os
import itertools
import secrets
import traceback
from collections import deque
from contextlib import contextmanager
from datetime import datetime, timezone
from typing import Optional, Callable, Any

import numpy as np

try:
    from eventlet.patcher import original as original_module

    threading = original_module("threading")
except ImportError:
    import threading

from flask import g, has_app_context

from app.session_manager import SessionManager
from franka_controller import FrankaRobot
from franka_controller.robot import EMERGENCY_STOP_MESSAGE, EmergencyStop


class RobotManager:
    _instance: Optional["RobotManager"] = None
    _init_lock = threading.Lock()

    def __new__(cls):
        with cls._init_lock:
            if cls._instance is None:
                cls._instance = super().__new__(cls)
                cls._instance._initialized = False
        return cls._instance

    def __init__(self):
        if self._initialized:
            return
        self._initialized = True

        self.robot: Optional[FrankaRobot] = None
        self._operation_lock = threading.Lock()
        self._ownership_lock = threading.RLock()
        self._moveit_lease: Optional[dict[str, Any]] = None
        self._current_operation: Optional[str] = None
        self._last_operation: dict = {}
        self._cached_state: dict = {}
        self._socketio = None
        self.event_log: deque = deque(maxlen=int(os.getenv("COBOT_EVENT_LOG_SIZE", "2000")))
        self._event_seq = itertools.count(1)
        self.sessions = SessionManager(
            notify=self._on_session_event, busy_fn=lambda: self.is_busy or self.is_moveit_delegated
        )

    # ------------------------------------------------------------------
    # Wiring
    # ------------------------------------------------------------------

    def set_socketio(self, socketio) -> None:
        self._socketio = socketio

    def log_event(self, event: str, data: dict) -> None:
        """Timeline per il debugger (GET /api/debug/state)."""
        self.event_log.append({
            "seq": next(self._event_seq),
            "ts": datetime.now(timezone.utc).isoformat(),
            "event": event,
            "data": data,
        })

    def _on_session_event(self, event: str, data: dict, room: str) -> None:
        self.log_event(event, data)
        self._emit(event, data, room=room)

    # ------------------------------------------------------------------
    # Status helpers
    # ------------------------------------------------------------------

    @property
    def is_connected(self) -> bool:
        return self.robot is not None

    @property
    def is_moveit_delegated(self) -> bool:
        return self._moveit_lease is not None

    @property
    def is_busy(self) -> bool:
        return self._operation_lock.locked()

    def status_dict(self) -> dict:
        busy = self.is_busy
        progress = self._cached_state.get("progress") if busy else None
        return {
            "connected": self.is_connected,
            "busy": busy,
            "mode": self.robot.mode.value if self.is_connected else (
                "moveit_delegated" if self.is_moveit_delegated else "disconnected"
            ),
            "delegated_to_moveit": self.is_moveit_delegated,
            "stop_requested": self.robot.stop_requested if self.is_connected else False,
            "current_operation": self._current_operation if busy else None,
            "progress": progress,
            "last_operation": dict(self._last_operation) if self._last_operation else None,
        }

    def acquire_moveit_lease(self, lease_id: str) -> dict[str, str]:
        if os.getenv("COBOT_ENABLE_MOVEIT_DELEGATION", "").lower() != "true":
            raise PermissionError("La delega FCI a MoveIt non è abilitata.")
        if not isinstance(lease_id, str) or not lease_id:
            raise ValueError("lease_id richiesto.")

        with self._ownership_lock:
            if self._moveit_lease is not None:
                if secrets.compare_digest(self._moveit_lease["id"], lease_id):
                    return {
                        "lease_id": lease_id,
                        "status": "delegated_to_moveit",
                        "robot_ip": self._moveit_lease["robot_ip"],
                    }
                raise RuntimeError("Una lease FCI MoveIt è già attiva.")
            if self.is_busy:
                raise RuntimeError("Impossibile cedere la FCI mentre il cobot è occupato.")
            robot = self.robot
            if robot is None:
                raise RuntimeError("Connettere prima il cobot; nessuna sessione FCI da cedere.")
            if robot.mode.value != "ready" or robot.stop_requested:
                raise RuntimeError(
                    "Il robot deve essere READY e senza stop richiesto prima di cedere la FCI."
                )

            lease = {
                "id": lease_id,
                "robot_ip": robot.robot_ip,
                "enforce_realtime": robot.enforce_realtime,
            }
            robot.close()
            self.robot = None
            self._moveit_lease = lease
            return {
                "lease_id": lease["id"],
                "status": "delegated_to_moveit",
                "robot_ip": lease["robot_ip"],
            }

    def release_moveit_lease(self, lease_id: str) -> dict[str, str]:
        with self._ownership_lock:
            lease = self._moveit_lease
            if lease is None or not secrets.compare_digest(lease["id"], lease_id):
                raise ValueError("Lease FCI MoveIt inesistente o non valida.")
            if self.is_busy:
                raise RuntimeError("Impossibile riprendere la FCI mentre il cobot è occupato.")

            robot = FrankaRobot(
                robot_ip=lease["robot_ip"],
                enforce_realtime=lease["enforce_realtime"],
            )
            self.robot = robot
            active = self.sessions.snapshot()['active']
            if active:
                self.sessions.poke(active['session_id'])
            self._moveit_lease = None
            self.sessions.poke()
            return {
                "status": "connected",
                "mode": robot.mode.value,
                "robot_ip": robot.robot_ip,
            }

    @contextmanager
    def fci_access(self):
        with self._ownership_lock:
            if self._moveit_lease is not None:
                raise RuntimeError("FCI ceduta a MoveIt per il task corrente.")
            yield

    def connect_robot(self, robot_ip: str, enforce_realtime: bool) -> FrankaRobot:
        with self._ownership_lock:
            if self._moveit_lease is not None:
                raise RuntimeError("FCI attualmente posseduta da MoveIt.")
            if self.robot is not None:
                return self.robot
            robot = FrankaRobot(
                robot_ip=robot_ip,
                enforce_realtime=enforce_realtime,
            )
            self.robot = robot
            return robot

    def disconnect_robot(self) -> None:
        with self._ownership_lock:
            if self._moveit_lease is not None:
                raise RuntimeError("FCI ceduta a MoveIt per il task corrente.")
            if self.is_busy:
                raise RuntimeError("Robot occupato.")
            robot = self.robot
            if robot is None:
                raise RuntimeError("Robot non connesso.")
            robot.close()
            self.robot = None

    def automatic_error_recovery(self) -> dict[str, Any]:
        with self._ownership_lock:
            if self._moveit_lease is not None:
                raise RuntimeError("FCI ceduta a MoveIt per il task corrente.")
            robot = self.robot
            if robot is None:
                raise RuntimeError("Robot non connesso.")
            if not self._operation_lock.acquire(blocking=False):
                raise RuntimeError("Robot occupato.")
            try:
                success = robot.automatic_error_recovery()
                return {"success": success, "mode": robot.mode.value}
            finally:
                self._operation_lock.release()

    # ------------------------------------------------------------------
    # SocketIO emit (thread-safe)
    # ------------------------------------------------------------------

    def _emit(self, event: str, data: Any, room: Optional[str] = None) -> None:
        if self._socketio is None:
            return
        if room is not None:
            self._socketio.emit(event, data, to=room)
        else:
            self._socketio.emit(event, data)

    # ------------------------------------------------------------------
    # progress_callback – chiamata dal loop real-time di motion.py
    # ------------------------------------------------------------------

    def _progress_callback(self, data: dict) -> None:
        self._cached_state = data
        self._emit("motion_progress", data)

    # ------------------------------------------------------------------
    # Async motion runner
    # ------------------------------------------------------------------

    def run_async(
        self,
        func: Callable,
        *args,
        on_complete_event: str = "motion_complete",
        **kwargs,
    ) -> bool:
        """
        Prova ad acquisire il lock e lancia func in un thread di background.

        Ritorna True se il thread è stato avviato, False se il robot è occupato.
        Inietta progress_callback=self._progress_callback solo se il target lo supporta.
        """
        with self._ownership_lock:
            if self._moveit_lease is not None:
                return False
            if not self._operation_lock.acquire(blocking=False):
                return False

        # uno stop richiesto per l'operazione precedente non deve fermare questa
        if self.robot is not None:
            self.robot.clear_stop()

        operation_name = func.__name__
        if operation_name == "_workflow":
            operation_name = "pick_and_place"
        elif operation_name in ("execute_trajectory", "execute_trajectory_fly") and args:
            operation_name = f"{operation_name} ({len(args[0])} waypoint)"
        elif operation_name == "run_force_task" and args:
            operation_name = f"force_{args[0].mode}"
        elif operation_name == "run_screw_passes" and len(args) >= 3:
            operation_name = f"force_screw ({args[2]} passate)"
        self._current_operation = operation_name
        session_id = g.get("session_id") if has_app_context() else None
        room = self.sessions.client_of(session_id)
        signature = inspect.signature(func)
        injected_kwargs = dict(kwargs)
        if "progress_callback" in signature.parameters or any(
            p.kind == inspect.Parameter.VAR_KEYWORD for p in signature.parameters.values()
        ):
            injected_kwargs["progress_callback"] = self._progress_callback

        self.log_event("op_started", {"operation": operation_name, "session_id": session_id})

        def _run():
            try:
                print(
                    f"[RobotManager] Async task started: {func.__name__} args={args} "
                    f"kwargs={list(injected_kwargs.keys())}"
                )
                result = func(*args, **injected_kwargs)
                self._last_operation = {
                    "operation": operation_name,
                    "success": bool(result),
                    "completed_at": datetime.now(timezone.utc).isoformat(),
                    "error": None if result else "Operazione terminata con esito negativo.",
                }
                self.log_event("op_finished", {
                    "operation": operation_name, "session_id": session_id,
                    "success": bool(result), "error": self._last_operation["error"],
                })
                self._emit(on_complete_event, {"success": bool(result)}, room=room)
                if not result:
                    self.sessions.mark_failed(session_id, self._last_operation["error"])
            except Exception as exc:
                error_info = traceback.format_exc()
                print(f"[RobotManager] Async task failed: {exc!r}\n{error_info}")
                self._last_operation = {
                    "operation": operation_name,
                    "success": False,
                    "completed_at": datetime.now(timezone.utc).isoformat(),
                    "error": str(exc),
                }
                self.log_event("op_finished", {
                    "operation": operation_name, "session_id": session_id,
                    "success": False, "error": str(exc),
                })
                self._emit("motion_error", {"error": str(exc), "traceback": error_info}, room=room)
                self.sessions.mark_failed(session_id, str(exc))
            finally:
                self._apply_emergency_stop()
                self._cached_state = {}
                self._current_operation = None
                self._operation_lock.release()
                self.sessions.poke(session_id)

        thread = threading.Thread(target=_run, daemon=True)
        thread.start()
        return True

    # ------------------------------------------------------------------
    # Arresto software
    # ------------------------------------------------------------------

    def request_stop(self) -> dict:
        """
        Chiede di fermare subito l'operazione in corso, qualunque sia il tipo.

        Non prende il lock (lo tiene l'operazione da fermare): imposta solo un
        flag che i loop di controllo leggono a ogni ciclo (1 kHz). Il robot va
        in ERROR_LOCKED e si sblocca solo con POST /api/robot/recovery.
        Se non c'è nessuna operazione in corso non fa nulla.
        """
        if not self.is_connected:
            raise RuntimeError("Robot non connesso.")

        operation = self._current_operation
        if not self.is_busy:
            return {"stop_requested": False, "operation": None,
                    "message": "Nessuna operazione in corso."}

        self.robot.request_stop()
        if not self.is_busy:  # l'operazione è finita proprio ora
            self.robot.clear_stop()
            return {"stop_requested": False, "operation": None,
                    "message": "Nessuna operazione in corso."}

        if operation == "homing":
            # l'homing è una chiamata bloccante che non legge il flag
            try:
                self.robot.gripper.stop()
            except Exception as exc:
                print(f"[RobotManager] Stop gripper fallito: {exc}")

        print(f"[RobotManager] ARRESTO richiesto durante: {operation}")
        self.log_event("stop_requested", {"operation": operation})
        self.sessions.cancel_all("emergency_stop")
        return {"stop_requested": True, "operation": operation,
                "message": "Arresto richiesto: il robot resta in ERROR_LOCKED "
                           "fino a POST /api/robot/recovery."}

    def _apply_emergency_stop(self) -> None:
        """
        A fine operazione: se è stato richiesto lo stop il robot resta bloccato.

        Vale per qualunque tipo di operazione (anche quelle che non leggono il
        flag, come l'homing, o che sono finite nel frattempo).
        """
        robot = self.robot
        if robot is None or not robot.stop_requested:
            return
        if robot.mode.value != "error_locked":
            robot._enter_error_locked(
                operation="emergency_stop",
                exception=EmergencyStop(EMERGENCY_STOP_MESSAGE),
                recoverable=False,
            )
        last = dict(self._last_operation) if self._last_operation else {}
        last["emergency_stop"] = True
        if not last.get("success"):
            last["error"] = EMERGENCY_STOP_MESSAGE
        self._last_operation = last
        self._emit("emergency_stop", {
            "operation": last.get("operation"),
            "message": EMERGENCY_STOP_MESSAGE,
        })

    # ------------------------------------------------------------------
    # State reading (safe anche durante il movimento)
    # ------------------------------------------------------------------

    def get_robot_state(self) -> dict:
        """
        Ritorna lo stato del robot.

        - Se il robot è in movimento restituisce la cache aggiornata dal loop.
        - Se è idle acquisisce il lock ed esegue una read diretta.
        """
        with self._ownership_lock:
            robot = self.robot
            if robot is None:
                raise RuntimeError("Robot non connesso.")

            if robot.mode.value == "error_locked":
                error = robot.last_error
                message = error.message if error is not None else "Robot in ERROR_LOCKED."
                raise RuntimeError(f"Robot in ERROR_LOCKED: {message}")

            if self.is_busy:
                if self._cached_state:
                    return dict(self._cached_state)
                raise RuntimeError("Robot occupato, nessuno stato in cache ancora.")

            with self._operation_lock:
                state = robot.get_state()
                pose = np.array(state.O_T_EE).reshape(4, 4, order="F")
                pos = pose[:3, 3]
                orientation = pose[:3, :3]
                return {
                    "mode": robot.mode.value,
                    "joint_positions": list(state.q),
                    "joint_velocities": list(state.dq),
                    "cartesian_pose": {
                        "position": {
                            "x": float(pos[0]),
                            "y": float(pos[1]),
                            "z": float(pos[2]),
                        },
                        "orientation": {
                            "matrix": orientation.tolist(),
                        },
                    },
                    "external_forces": list(robot.get_external_forces()),
                    "cartesian_contact": list(robot.get_cartesian_contact()),
                    "cartesian_collision": list(robot.get_cartesian_collision()),
                }
