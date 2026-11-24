"""
Coda FIFO di sessioni per l'accesso esclusivo al robot.

Più client possono essere connessi insieme, ma solo la sessione in testa alla
coda (ACTIVE) può comandare il robot. Una sessione è una transazione di
operazioni: finché non viene chiusa (o scade) le altre restano in WAITING.

Se un'operazione della sessione attiva fallisce la sessione passa a FAILED:
le operazioni successive della stessa sessione vengono rifiutate, le altre
sessioni non sono toccate.

Le notifiche (session_active, queue_position, session_closed, ...) sono
consegnate tramite la callback `notify(event, payload, room)` fuori dal lock.
"""

import os
import time
import uuid
from collections import deque
from dataclasses import dataclass, field
from enum import Enum
from typing import Callable, Dict, List, Optional, Tuple

try:
    from eventlet.patcher import original as original_module

    threading = original_module("threading")
except ImportError:
    import threading


class SessionState(str, Enum):
    WAITING = "waiting"
    ACTIVE = "active"
    FAILED = "failed"  # tiene ancora il turno ma rifiuta nuove operazioni
    CLOSED = "closed"
    EXPIRED = "expired"
    CANCELLED = "cancelled"


_TERMINAL = {SessionState.CLOSED, SessionState.EXPIRED, SessionState.CANCELLED}


class SessionError(Exception):
    pass


class UnknownSession(SessionError):
    pass


class NotYourTurn(SessionError):
    """La sessione esiste ma non può comandare il robot ora."""

    def __init__(self, state: SessionState, position: Optional[int], error: Optional[str]):
        super().__init__(f"sessione non attiva: {state.value}")
        self.state = state
        self.position = position
        self.error = error


@dataclass
class Session:
    id: str
    client_id: str
    state: SessionState = SessionState.WAITING
    created_at: float = field(default_factory=time.time)
    last_activity: float = field(default_factory=time.monotonic)
    reason: Optional[str] = None
    error: Optional[str] = None
    notified_position: Optional[int] = None


Event = Tuple[str, dict, str]


class SessionManager:
    def __init__(
        self,
        notify: Optional[Callable[[str, dict, str], None]] = None,
        busy_fn: Optional[Callable[[], bool]] = None,
        idle_timeout: Optional[float] = None,
        history: int = 200,
    ):
        self._lock = threading.RLock()
        self._queue: deque = deque()
        self._active: Optional[Session] = None
        self._sessions: Dict[str, Session] = {}
        self._finished: deque = deque()
        self._history = history
        self._notify = notify
        self._busy_fn = busy_fn or (lambda: False)
        self.idle_timeout = (
            idle_timeout
            if idle_timeout is not None
            else float(os.getenv("COBOT_SESSION_IDLE_TIMEOUT", "60"))
        )

    def set_notify(self, notify: Optional[Callable[[str, dict, str], None]]) -> None:
        self._notify = notify

    # ------------------------------------------------------------------
    # API pubblica
    # ------------------------------------------------------------------

    def open(self, client_id: Optional[str] = None) -> dict:
        events: List[Event] = []
        with self._lock:
            session = Session(id=uuid.uuid4().hex, client_id=client_id or uuid.uuid4().hex)
            self._sessions[session.id] = session
            self._queue.append(session)
            self._promote_locked(events)
            result = self._to_dict(session)
        self._flush(events)
        return result

    def close(self, session_id: str, reason: str = "closed") -> dict:
        events: List[Event] = []
        with self._lock:
            session = self._get_locked(session_id)
            self._finish_locked(session, SessionState.CLOSED, reason, events)
            self._promote_locked(events)
            result = self._to_dict(session)
        self._flush(events)
        return result

    def close_client(self, client_id: str, reason: str = "client_disconnected") -> List[dict]:
        events: List[Event] = []
        with self._lock:
            targets = [
                s for s in self._sessions.values()
                if s.client_id == client_id and s.state not in _TERMINAL
            ]
            for session in targets:
                self._finish_locked(session, SessionState.CLOSED, reason, events)
            self._promote_locked(events)
            result = [self._to_dict(s) for s in targets]
        self._flush(events)
        return result

    def cancel_all(self, reason: str = "emergency_stop") -> List[dict]:
        """Svuota la coda e chiude la sessione attiva (arresto di emergenza)."""
        events: List[Event] = []
        with self._lock:
            targets = list(self._queue) + ([self._active] if self._active else [])
            for session in targets:
                self._finish_locked(session, SessionState.CANCELLED, reason, events)
            result = [self._to_dict(s) for s in targets]
        self._flush(events)
        return result

    def require_active(self, session_id: str) -> Session:
        with self._lock:
            session = self._get_locked(session_id)
            if session.state is SessionState.ACTIVE:
                session.last_activity = time.monotonic()
                return session
            raise NotYourTurn(session.state, self._position_locked(session), session.error)

    def mark_failed(self, session_id: Optional[str], error: Optional[str] = None) -> None:
        if not session_id:
            return
        with self._lock:
            session = self._sessions.get(session_id)
            if session is not None and session.state is SessionState.ACTIVE:
                session.state = SessionState.FAILED
                session.error = error
                session.last_activity = time.monotonic()

    def client_of(self, session_id: Optional[str]) -> Optional[str]:
        if not session_id:
            return None
        with self._lock:
            session = self._sessions.get(session_id)
            return session.client_id if session else None

    def get(self, session_id: str, touch: bool = False) -> dict:
        with self._lock:
            session = self._get_locked(session_id)
            if touch and session.state not in _TERMINAL:
                session.last_activity = time.monotonic()
            return self._to_dict(session)

    def list_all(self) -> List[dict]:
        """Tutte le sessioni note (anche chiuse, ultime `history`), in ordine di creazione."""
        with self._lock:
            ordered = sorted(self._sessions.values(), key=lambda s: s.created_at)
            return [self._to_dict(s) for s in ordered]

    def snapshot(self) -> dict:
        with self._lock:
            return {
                "active": self._to_dict(self._active) if self._active else None,
                "queue": [self._to_dict(s) for s in self._queue],
            }

    def poke(self, session_id: Optional[str] = None) -> None:
        """Da chiamare a fine operazione: aggiorna l'attività e promuove se il robot è libero."""
        events: List[Event] = []
        with self._lock:
            session = self._sessions.get(session_id) if session_id else None
            if session is not None and session.state not in _TERMINAL:
                session.last_activity = time.monotonic()
            self._promote_locked(events)
        self._flush(events)

    def expire_idle(self, now: Optional[float] = None) -> List[dict]:
        """Chiude la sessione attiva inattiva da troppo tempo (non durante un'operazione)."""
        events: List[Event] = []
        expired: List[dict] = []
        with self._lock:
            now = time.monotonic() if now is None else now
            active = self._active
            if (
                active is not None
                and not self._busy_fn()
                and now - active.last_activity > self.idle_timeout
            ):
                self._finish_locked(active, SessionState.EXPIRED, "idle_timeout", events)
                expired.append(self._to_dict(active))
                self._promote_locked(events)
        self._flush(events)
        return expired

    # ------------------------------------------------------------------
    # Interni (chiamati con il lock acquisito)
    # ------------------------------------------------------------------

    def _get_locked(self, session_id: str) -> Session:
        session = self._sessions.get(session_id)
        if session is None:
            raise UnknownSession(session_id)
        return session

    def _position_locked(self, session: Session) -> Optional[int]:
        if session.state is SessionState.WAITING:
            return list(self._queue).index(session) + 1
        return 0 if session is self._active else None

    def _finish_locked(
        self, session: Session, state: SessionState, reason: str, events: List[Event]
    ) -> None:
        if session.state in _TERMINAL:
            return
        if session is self._active:
            self._active = None
        else:
            try:
                self._queue.remove(session)
            except ValueError:
                pass
        session.state = state
        session.reason = reason
        event = "session_cancelled" if state is SessionState.CANCELLED else "session_closed"
        events.append((event, self._to_dict(session), session.client_id))
        self._finished.append(session.id)
        while len(self._finished) > self._history:
            self._sessions.pop(self._finished.popleft(), None)

    def _promote_locked(self, events: List[Event]) -> None:
        # con il robot ancora in movimento il turno successivo aspetta (poke a fine operazione)
        if self._active is None and self._queue and not self._busy_fn():
            session = self._queue.popleft()
            session.state = SessionState.ACTIVE
            session.last_activity = time.monotonic()
            self._active = session
            events.append(("session_active", self._to_dict(session), session.client_id))
        for index, session in enumerate(self._queue, start=1):
            if session.notified_position != index:
                session.notified_position = index
                events.append(("queue_position", self._to_dict(session), session.client_id))

    def _to_dict(self, session: Session) -> dict:
        return {
            "session_id": session.id,
            "client_id": session.client_id,
            "state": session.state.value,
            "position": self._position_locked(session),
            "reason": session.reason,
            "error": session.error,
            "created_at": session.created_at,
        }

    def _flush(self, events: List[Event]) -> None:
        if self._notify is None:
            return
        for event, payload, room in events:
            try:
                self._notify(event, payload, room)
            except Exception as exc:
                print(f"[SessionManager] notifica {event} fallita: {exc!r}")
