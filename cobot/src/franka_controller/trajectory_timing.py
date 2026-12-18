"""
Durate dei movimenti calcolate da distanza e limiti del FR3.

- Comandi diretti: la durata dipende dalla distanza e dalla velocità massima dei
  giunti (o cartesiana) scalata dallo speed factor, invece di essere sempre
  5 / speed_factor.
- Traiettorie a più punti (MoveIt): una durata complessiva viene divisa tra i
  tratti in proporzione alla distanza nei giunti e, se un tratto non rispetta i
  limiti di velocità/accelerazione, viene allungato. Il risultato dice quanto è
  stata allungata la durata e qual è il minimo possibile.
- StopAndGoTrajectory: i tratti minimum-jerk fermo→fermo concatenati in un'unica
  legge temporale, così da eseguirli in UN solo controllo libfranka (nessuna pausa
  di apertura/chiusura del controllo tra un punto e l'altro).

Solo numpy: nessuna dipendenza da pylibfranka.
"""

import math
import os
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from .kinematics import FR3_DQ_MAX
from .trajectory_validation import (
    FR3_DDQ_MAX,
    MIN_JERK_PEAK_ACCELERATION,
    MIN_JERK_PEAK_VELOCITY,
    ValidationLimits,
)

MIN_DIRECT_DURATION = 1.0  # s: nessun movimento diretto più breve
MIN_SEGMENT_DURATION = 0.02
_MARGIN = 0.95
_MIN_DISTANCE = 1e-6


def _env_float(name: str, default: float) -> float:
    try:
        value = float(os.environ.get(name, ""))
    except ValueError:
        return default
    return value if value > 0 and math.isfinite(value) else default


def cartesian_speed_limits() -> Tuple[float, float]:
    """Velocità di riferimento (m/s, rad/s) per i movimenti cartesiani diretti."""
    return _env_float("COBOT_CART_MAX_SPEED", 1.0), _env_float("COBOT_CART_MAX_ROT_SPEED", 1.5)


def min_jerk_min_duration(delta: np.ndarray, limits: Optional[ValidationLimits] = None) -> float:
    """Durata minima di un movimento minimum-jerk fermo→fermo che rispetta i limiti dei giunti."""
    limits = limits or ValidationLimits.from_env()
    delta = np.abs(np.asarray(delta, dtype=float))
    if float(np.max(delta, initial=0.0)) < _MIN_DISTANCE:
        return 0.0
    v_frac = limits.velocity_fraction * _MARGIN
    a_frac = limits.acceleration_fraction * _MARGIN
    t_vel = MIN_JERK_PEAK_VELOCITY * float(np.max(delta / (v_frac * FR3_DQ_MAX)))
    t_acc = math.sqrt(MIN_JERK_PEAK_ACCELERATION * float(np.max(delta / (a_frac * FR3_DDQ_MAX))))
    return max(t_vel, t_acc)


def direct_joint_duration(q_start: Sequence[float], target: Sequence[float], speed_factor: float,
                          limits: Optional[ValidationLimits] = None) -> float:
    """Durata di un movimento articolare diretto: picco di velocità = speed_factor × massimo del giunto."""
    delta = np.abs(np.asarray(target, dtype=float) - np.asarray(q_start, dtype=float))
    by_speed = MIN_JERK_PEAK_VELOCITY * float(np.max(delta / (speed_factor * FR3_DQ_MAX), initial=0.0))
    return max(MIN_DIRECT_DURATION, by_speed, min_jerk_min_duration(delta, limits))


def direct_cartesian_duration(distance_m: float, angle_rad: float, speed_factor: float) -> float:
    """Durata di un movimento cartesiano diretto da distanza, rotazione e velocità di riferimento."""
    v_max, w_max = cartesian_speed_limits()
    by_linear = MIN_JERK_PEAK_VELOCITY * distance_m / (speed_factor * v_max)
    by_angular = MIN_JERK_PEAK_VELOCITY * angle_rad / (speed_factor * w_max)
    return max(MIN_DIRECT_DURATION, by_linear, by_angular)


def split_duration(q_start: Sequence[float], waypoints: Sequence[Sequence[float]], total_duration: float,
                   limits: Optional[ValidationLimits] = None) -> Tuple[List[float], Dict[str, Any]]:
    """
    Divide total_duration tra i tratti in proporzione alla distanza nei giunti.

    I tratti che non rispettano i limiti vengono allungati: `info` riporta la durata
    richiesta, quella effettiva e il minimo realizzabile (somma dei minimi dei tratti).
    """
    limits = limits or ValidationLimits.from_env()
    points = np.vstack([np.asarray(q_start, dtype=float), np.asarray(waypoints, dtype=float)])
    deltas = np.diff(points, axis=0)
    distances = np.linalg.norm(deltas, axis=1)
    total_distance = float(np.sum(distances))
    if not total_duration > 0 or not math.isfinite(total_duration):
        raise ValueError("total_duration deve essere un numero finito positivo.")
    if total_distance < _MIN_DISTANCE:
        return [MIN_SEGMENT_DURATION] * len(deltas), {
            "requested_duration": total_duration, "duration": MIN_SEGMENT_DURATION * len(deltas),
            "min_duration": 0.0, "lengthened": False}
    minimums = np.array([min_jerk_min_duration(d, limits) for d in deltas])
    durations = np.maximum(total_duration * distances / total_distance, np.maximum(minimums, MIN_SEGMENT_DURATION))
    effective = float(np.sum(durations))
    info = {
        "requested_duration": float(total_duration),
        "duration": effective,
        "min_duration": float(np.sum(np.maximum(minimums, MIN_SEGMENT_DURATION))),
        "lengthened": effective > total_duration * 1.001,
    }
    return durations.tolist(), info


class StopAndGoTrajectory:
    """Tratti minimum-jerk fermo→fermo concatenati: stessa interfaccia di FlyTrajectory per _run_continuous."""

    def __init__(self, q_start: Sequence[float], waypoints: Sequence[Sequence[float]], durations: Sequence[float]):
        self.points = np.vstack([np.asarray(q_start, dtype=float), np.asarray(waypoints, dtype=float)])
        self.durations = np.asarray(durations, dtype=float)
        if self.durations.shape != (len(self.points) - 1,):
            raise ValueError("Serve una durata per ogni tratto.")
        self.starts = np.concatenate([[0.0], np.cumsum(self.durations)])

    @property
    def duration(self) -> float:
        return float(self.starts[-1])

    @property
    def end_point(self) -> np.ndarray:
        return self.points[-1]

    @property
    def parts(self) -> List[int]:
        return list(range(len(self.durations)))

    def q_at(self, t: float) -> np.ndarray:
        t = min(max(float(t), 0.0), self.duration)
        i = int(np.clip(np.searchsorted(self.starts, t, side="right") - 1, 0, len(self.durations) - 1))
        tau = (t - self.starts[i]) / self.durations[i]
        s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
        return self.points[i] + s * (self.points[i + 1] - self.points[i])

    def sample(self, dt: float = 0.02):
        """Campiona (times, Q) a passo dt includendo istanti iniziale, finale e di ogni waypoint."""
        times = np.unique(np.concatenate([np.arange(0.0, self.duration, dt), self.starts, [self.duration]]))
        # istanti quasi coincidenti (waypoint vicino a un multiplo di dt) falserebbero le differenze finite
        keep = np.concatenate([[True], np.diff(times) > 1e-3])
        times = times[keep]
        times[-1] = self.duration
        return times, np.array([self.q_at(float(t)) for t in times])

    def summary(self) -> Dict[str, Any]:
        return {"duration": round(self.duration, 3), "num_parts": len(self.durations),
                "limited_by": ["stop-and-go"] * len(self.durations)}
