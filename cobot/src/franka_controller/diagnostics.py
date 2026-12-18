"""
Diagnostica dei movimenti falliti.

libfranka segnala molti abort con un messaggio generico ("Move command aborted!").
Dopo la chiusura del controllo lo stato del robot contiene però robot_mode,
current_errors e last_motion_errors: qui vengono letti e tradotti in un testo
che dice cosa è successo e, quando non c'è nessun errore registrato, che
l'interruzione può dipendere da una regola di sicurezza del Desk.

Codici di esito (error_code) usati dalla UI per mostrare un popup:
  emergency_stop, limits_rejected, safety_rule, collision, reflex, connection_lost
"""

from typing import Any, Dict, List, Optional

SAFETY_RULE_HINT = (
    "Nessun errore libfranka registrato: l'interruzione può dipendere da una regola di "
    "sicurezza del Desk (es. zona consentita/Watchman) o da un arresto esterno. "
    "Controllare i messaggi sul Desk."
)

_CONNECTION_MARKERS = ("connection reset", "i/o error", "broken pipe", "connection refused", "net exception")


def describe_errors(errors: Any) -> List[str]:
    """Nomi degli errori attivi di un oggetto Errors di libfranka (lista vuota se nessuno)."""
    if errors is None:
        return []
    if isinstance(errors, dict):
        return sorted(name for name, active in errors.items() if active)
    if isinstance(errors, (list, tuple, set)):
        return [str(name) for name in errors]
    names = [
        name for name in dir(errors)
        if not name.startswith("_") and getattr(errors, name, None) is True
    ]
    if names:
        return sorted(names)
    text = str(errors).strip()
    inner = text.strip("[]").strip()
    if not inner or inner.startswith("<"):
        return []
    return [part.strip() for part in inner.split(",") if part.strip()]


def _mode_name(mode: Any) -> Optional[str]:
    if mode is None:
        return None
    name = getattr(mode, "name", None) or str(mode)
    return name.split(".")[-1].lstrip("k")


def robot_diagnostics(state: Any) -> Dict[str, Any]:
    """Estrae robot_mode, current_errors e last_motion_errors da un RobotState."""
    return {
        "robot_mode": _mode_name(getattr(state, "robot_mode", None)),
        "current_errors": describe_errors(getattr(state, "current_errors", None)),
        "last_motion_errors": describe_errors(getattr(state, "last_motion_errors", None)),
    }


def is_connection_error(message: str) -> bool:
    text = (message or "").lower()
    return any(marker in text for marker in _CONNECTION_MARKERS)


def classify_failure(message: str, diagnostics: Optional[Dict[str, Any]] = None,
                     limits_rejected: bool = False, emergency_stop: bool = False) -> Optional[str]:
    """Codice dell'esito di un'operazione fallita, None se non classificabile."""
    diagnostics = diagnostics or {}
    text = (message or "").lower()
    if emergency_stop:
        return "emergency_stop"
    if limits_rejected:
        return "limits_rejected"
    if is_connection_error(text):
        return "connection_lost"
    if "collisione" in text or "collision" in text:
        return "collision"
    if "reflex" in (diagnostics.get("robot_mode") or "").lower() or "reflex" in text:
        return "reflex"
    if "aborted" in text or "abort" in text:
        errors = (diagnostics.get("current_errors") or []) + (diagnostics.get("last_motion_errors") or [])
        return "safety_rule" if not errors else "reflex"
    return None


def explain(message: str, diagnostics: Optional[Dict[str, Any]], code: Optional[str]) -> str:
    """Messaggio completo per l'operatore."""
    parts = [message or "Operazione terminata con esito negativo."]
    diagnostics = diagnostics or {}
    details = []
    if diagnostics.get("robot_mode"):
        details.append(f"robot_mode={diagnostics['robot_mode']}")
    if diagnostics.get("current_errors"):
        details.append("current_errors=" + ", ".join(diagnostics["current_errors"]))
    if diagnostics.get("last_motion_errors"):
        details.append("last_motion_errors=" + ", ".join(diagnostics["last_motion_errors"]))
    if diagnostics.get("desk"):
        details.append("Desk: " + str(diagnostics["desk"]))
    if details:
        parts.append("Diagnostica: " + "; ".join(details) + ".")
    if code == "safety_rule":
        parts.append(SAFETY_RULE_HINT)
    return " ".join(parts)

