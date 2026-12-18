"""
Frenata morbida per lo STOP software (e per contatto/collisione).

Comandare subito la posizione misurata con motion_finished=True mentre il robot
ha ancora velocità produce gli errori libfranka
joint_motion_generator_velocity_discontinuity / acceleration_discontinuity.
Qui invece il comando continua dal punto in cui si trova (posizione, velocità e
accelerazione desiderate dell'ultimo ciclo) con un polinomio di quinto grado che
porta velocità e accelerazione a zero in un tempo breve; solo alla fine si
invia motion_finished=True.

Il modulo non importa pylibfranka: i comandi sono creati da callback passate
dal chiamante.
"""

import math
from typing import Callable, Optional, Tuple

import numpy as np

from .trajectory_validation import FR3_DDQ_MAX

# Frazione del limite di accelerazione usata per decelerare (il picco di un
# quintico rest-to-rest è 1.875 volte la decelerazione media).
STOP_DECEL_FRACTION = 0.5
EVENT_DECEL_FRACTION = 0.8  # contatto / collisione: si frena più in fretta
_PEAK_FACTOR = 1.875
MIN_BRAKE_TIME = 0.2
MIN_BRAKE_TIME_EVENT = 0.1
MAX_BRAKE_TIME = 1.5
_REST_VELOCITY = 1e-3  # sotto questa velocità non serve frenare

# Limiti usati per frenare nello spazio cartesiano.
CART_DECEL_LIN = 2.0  # m/s²
CART_DECEL_ROT = 4.0  # rad/s²


def _quintic_coefficients(x0, v0, a0, xf, duration):
    """Coefficienti c3, c4, c5 di x(t) = x0 + v0 t + a0 t²/2 + c3 t³ + c4 t⁴ + c5 t⁵
    con x(T)=xf, x'(T)=0, x''(T)=0 (vettorizzato sull'ultimo asse)."""
    T = duration
    matrix = np.array([
        [T**3, T**4, T**5],
        [3 * T**2, 4 * T**3, 5 * T**4],
        [6 * T, 12 * T**2, 20 * T**3],
    ])
    rhs = np.stack([
        xf - x0 - v0 * T - a0 * T**2 / 2,
        -(v0 + a0 * T),
        -a0,
    ])
    return np.linalg.solve(matrix, rhs)


class QuinticToRest:
    """Traiettoria x(t), t in [0, T], da (x0, v0, a0) a riposo in xf = x0 + v0 T/2."""

    def __init__(self, x0, v0, a0, duration):
        self.x0 = np.atleast_1d(np.asarray(x0, dtype=float))
        self.v0 = np.atleast_1d(np.asarray(v0, dtype=float))
        self.a0 = np.atleast_1d(np.asarray(a0, dtype=float))
        self.duration = float(duration)
        xf = self.x0 + self.v0 * self.duration / 2.0
        self.c3, self.c4, self.c5 = _quintic_coefficients(self.x0, self.v0, self.a0, xf, self.duration)

    def position(self, t):
        t = min(max(float(t), 0.0), self.duration)
        return (self.x0 + self.v0 * t + self.a0 * t**2 / 2
                + self.c3 * t**3 + self.c4 * t**4 + self.c5 * t**5)

    def velocity(self, t):
        t = min(max(float(t), 0.0), self.duration)
        return self.v0 + self.a0 * t + 3 * self.c3 * t**2 + 4 * self.c4 * t**3 + 5 * self.c5 * t**4

    def acceleration(self, t):
        t = min(max(float(t), 0.0), self.duration)
        return self.a0 + 6 * self.c3 * t + 12 * self.c4 * t**2 + 20 * self.c5 * t**3


def brake_duration(velocity, decel_limit, min_time=MIN_BRAKE_TIME):
    """Tempo di frenata perché il picco di decelerazione resti sotto decel_limit."""
    ratio = np.abs(np.asarray(velocity, dtype=float)) / np.asarray(decel_limit, dtype=float)
    return float(min(max(_PEAK_FACTOR * float(np.max(ratio)), min_time), MAX_BRAKE_TIME))


def _array(state, name, fallback=None, size=7):
    value = getattr(state, name, None)
    try:
        array = np.asarray(value, dtype=float).reshape(-1)
        if array.size >= size and np.all(np.isfinite(array[:size])):
            return array[:size]
    except (TypeError, ValueError):
        pass
    return np.zeros(size) if fallback is None else fallback


def joint_brake_profile(state, event=False) -> Optional[QuinticToRest]:
    """Profilo di frenata articolare dallo stato desiderato, None se il robot è già fermo."""
    measured = _array(state, "dq")
    v0 = _array(state, "dq_d", fallback=measured)
    a0 = _array(state, "ddq_d")
    q0 = _array(state, "q_d", fallback=_array(state, "q"))
    if float(np.max(np.abs(v0))) < _REST_VELOCITY and float(np.max(np.abs(a0))) < 0.05:
        return None
    fraction = EVENT_DECEL_FRACTION if event else STOP_DECEL_FRACTION
    duration = brake_duration(v0, fraction * FR3_DDQ_MAX,
                              MIN_BRAKE_TIME_EVENT if event else MIN_BRAKE_TIME)
    return QuinticToRest(q0, v0, a0, duration)


def brake_joint_position_control(active_control, state, period, make_command: Callable, event=False) -> float:
    """
    Ferma un controllo in posizione dei giunti senza discontinuità.

    `state` e `period` sono l'ultima lettura (readOnce) non ancora seguita da una
    scrittura. Ritorna la durata della frenata. Alla fine il controllo è chiuso
    con motion_finished=True.
    """
    profile = joint_brake_profile(state, event)
    if profile is None:
        command = make_command(_array(state, "q_d", fallback=_array(state, "q")).tolist())
        command.motion_finished = True
        active_control.writeOnce(command)
        return 0.0
    elapsed = 0.0
    while True:
        elapsed += period.to_sec()
        finished = elapsed >= profile.duration
        command = make_command(profile.position(elapsed).tolist())
        command.motion_finished = finished
        active_control.writeOnce(command)
        if finished:
            return profile.duration
        state, period = active_control.readOnce()


def _rotation_from_axis_angle(axis, angle):
    x, y, z = axis
    K = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + math.sin(angle) * K + (1.0 - math.cos(angle)) * (K @ K)


class CartesianBrake:
    """Frenata di una posa cartesiana: traslazione e rotazione verso il riposo."""

    def __init__(self, pose, twist, event=False):
        pose = np.asarray(pose, dtype=float).reshape(4, 4)
        twist = np.asarray(twist, dtype=float).reshape(-1)[:6]
        self.pose0 = pose
        linear, angular = twist[:3], twist[3:]
        speed = float(np.linalg.norm(angular))
        self.axis = angular / speed if speed > 1e-9 else np.array([0.0, 0.0, 1.0])
        fraction = EVENT_DECEL_FRACTION if event else STOP_DECEL_FRACTION
        self.duration = max(
            brake_duration([float(np.linalg.norm(linear))], [fraction * CART_DECEL_LIN],
                           MIN_BRAKE_TIME_EVENT if event else MIN_BRAKE_TIME),
            brake_duration([speed], [fraction * CART_DECEL_ROT],
                           MIN_BRAKE_TIME_EVENT if event else MIN_BRAKE_TIME),
        )
        self.translation = QuinticToRest(pose[:3, 3], linear, np.zeros(3), self.duration)
        self.angle = QuinticToRest([0.0], [speed], [0.0], self.duration)
        self.moving = float(np.linalg.norm(linear)) > _REST_VELOCITY or speed > _REST_VELOCITY

    def pose(self, t):
        result = np.eye(4)
        result[:3, :3] = _rotation_from_axis_angle(self.axis, float(self.angle.position(t)[0])) @ self.pose0[:3, :3]
        result[:3, 3] = self.translation.position(t)
        return result


def brake_cartesian_pose_control(active_control, state, period, last_pose, make_command: Callable, event=False) -> float:
    """Come brake_joint_position_control per il controllo in posa cartesiana."""
    twist = _array(state, "O_dP_EE_d", size=6)
    brake = CartesianBrake(last_pose, twist, event)
    if not brake.moving:
        command = make_command(np.asarray(last_pose, dtype=float))
        command.motion_finished = True
        active_control.writeOnce(command)
        return 0.0
    elapsed = 0.0
    while True:
        elapsed += period.to_sec()
        finished = elapsed >= brake.duration
        command = make_command(brake.pose(elapsed))
        command.motion_finished = finished
        active_control.writeOnce(command)
        if finished:
            return brake.duration
        state, period = active_control.readOnce()


def brake_joint_velocity_control(active_control, dq_last, period, make_command: Callable) -> float:
    """Porta a zero i comandi di velocità dei giunti con una rampa smooth."""
    v0 = np.asarray(dq_last, dtype=float)
    if float(np.max(np.abs(v0))) < _REST_VELOCITY:
        command = make_command([0.0] * 7)
        command.motion_finished = True
        active_control.writeOnce(command)
        return 0.0
    duration = brake_duration(v0, STOP_DECEL_FRACTION * FR3_DDQ_MAX)
    elapsed = 0.0
    while True:
        elapsed += period.to_sec()
        tau = min(elapsed / duration, 1.0)
        scale = 1.0 - (10 * tau**3 - 15 * tau**4 + 6 * tau**5)
        finished = elapsed >= duration
        command = make_command((v0 * scale).tolist())
        command.motion_finished = finished
        active_control.writeOnce(command)
        if finished:
            return duration
        _, period = active_control.readOnce()
