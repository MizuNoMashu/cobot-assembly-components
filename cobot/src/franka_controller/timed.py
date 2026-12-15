"""Interpolate a timed FR3 JointTrajectory without changing its knots or timing."""
import math

import numpy as np

from .trajectory_validation import FR3_DDQ_MAX, FR3_DQ_MAX, FR3_Q_MAX, FR3_Q_MIN


def _number(value):
    if type(value) not in (float, int) or not math.isfinite(value):
        raise ValueError('Valore non numerico o non finito nella traiettoria')
    return float(value)


class TimedTrajectory:
    def __init__(self, data):
        if not isinstance(data, dict):
            raise ValueError('Traiettoria MoveIt mancante')
        names = data.get('joint_names')
        expected = [f'fr3_joint{i}' for i in range(1, 8)]
        if not isinstance(names, list) or len(names) != 7 or not all(n in names for n in expected):
            raise ValueError('Attesi i 7 giunti FR3 senza duplicati')
        order = [names.index(n) for n in expected]
        points = data.get('points')
        if not isinstance(points, list) or not 2 <= len(points) <= 10000 or not all(isinstance(p, dict) for p in points):
            raise ValueError('Attesi da 2 a 10000 punti MoveIt')
        self.times = np.array([_number(p.get('time_from_start')) for p in points])
        self.duration = float(self.times[-1])
        self.dt = np.diff(self.times)[:, None]
        if self.times[0] != 0 or np.any(self.dt < .001-1e-9) or self.duration > 600:
            raise ValueError('Tempi da 0 a massimo 600 s con intervalli di almeno 1 ms')

        def vectors(key):
            rows = [p.get(key) for p in points]
            if not all(isinstance(row, list) and len(row) == 7 for row in rows):
                raise ValueError(f'Attesi 7 valori per {key} in ciascun punto')
            return np.array([[_number(row[i]) for i in order] for row in rows])

        q, v = vectors('positions'), vectors('velocities')
        if np.max(np.abs(v[[0, -1]])) > 1e-6:
            raise ValueError('La traiettoria deve partire e terminare a riposo')
        # Hermite in Bernstein form: the derivative control polygons also bound
        # velocity and acceleration between samples, including short segments.
        if all(p.get('accelerations', []) == [] for p in points):
            d = v[:-1]*self.dt/3
            e = v[1:]*self.dt/3
            controls = [q[:-1], q[:-1]+d, q[1:]-e, q[1:]]
        else:
            a = vectors('accelerations')
            d = v[:-1]*self.dt/5
            e = v[1:]*self.dt/5
            controls = [q[:-1], q[:-1]+d, q[:-1]+2*d+a[:-1]*self.dt**2/20,
                        q[1:]-2*e+a[1:]*self.dt**2/20, q[1:]-e, q[1:]]
        self.controls = np.stack(controls, axis=1)
        self.end_point = q[-1]
        self.degree = len(controls)-1
        self.weights = np.array([math.comb(self.degree, i) for i in range(self.degree+1)])
        self.powers = np.arange(self.degree+1)

    def check_start(self, q):
        if not np.allclose(q, self.controls[0, 0], atol=1e-4, rtol=0):
            raise ValueError('Stato iniziale cambiato: ripianificare con MoveIt')

    def check_limits(self, limits):
        dt = self.dt[:, None]
        velocity = self.degree*np.diff(self.controls, axis=1)/dt
        acceleration = (self.degree-1)*np.diff(velocity, axis=1)/dt
        if (not np.isfinite(acceleration).all() or np.any(self.controls < FR3_Q_MIN+limits.joint_margin)
                or np.any(self.controls > FR3_Q_MAX-limits.joint_margin)
                or np.any(np.abs(velocity) > FR3_DQ_MAX*limits.velocity_fraction)
                or np.any(np.abs(acceleration) > FR3_DDQ_MAX*limits.acceleration_fraction)):
            raise ValueError('Limiti articolari o dinamici non garantiti: ripianificare più lentamente')

    def q_at(self, t):
        i = np.clip(np.searchsorted(self.times, t, side='right')-1, 0, len(self.dt)-1)
        u = np.clip((np.asarray(t)-self.times[i])/self.dt[i, 0], 0, 1)[..., None]
        basis = self.weights * u**self.powers * (1-u)**(self.degree-self.powers)
        return np.einsum('...i,...ij->...j', basis, self.controls[i])

    def sample(self, dt):
        # Subdivide each interval: a global grid can nearly duplicate a knot
        # and amplify floating point noise in finite-difference velocity checks.
        counts = np.maximum(2, np.ceil(self.dt[:, 0]/dt).astype(int))
        times = np.concatenate([np.linspace(t, end, count, endpoint=False)
                                for t, end, count in zip(self.times, self.times[1:], counts)]
                               + [self.times[-1:]])
        return times, self.q_at(times)
