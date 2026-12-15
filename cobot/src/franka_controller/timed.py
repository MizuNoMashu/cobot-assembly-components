"""Interpolate a timed FR3 JointTrajectory without changing its knots or timing."""
import math

import numpy as np

from .trajectory_validation import FR3_DDQ_MAX, FR3_DQ_MAX, FR3_Q_MAX, FR3_Q_MIN


def _number(value):
    if type(value) not in (float, int) or not math.isfinite(value):
        raise ValueError('Valore non numerico o non finito nella traiettoria')
    return float(value)


def _check_bounds(polygons, lower, upper, quantity, unit):
    # Bernstein coefficients enclose the curve but need not be attained by it.
    # Subdivide only ambiguous intervals at their midpoint (de Casteljau).
    if not np.isfinite(polygons).all() or not np.all(lower < upper):
        raise ValueError(f'Valori o limiti non validi per {quantity}')
    segments = np.arange(len(polygons))
    for depth in range(9):
        outside = (polygons < lower) | (polygons > upper)
        uncertain = outside.any(axis=(1, 2))
        if not uncertain.any():
            return
        # Endpoints are actual values. At max depth reject any unresolved bound.
        mask = outside.copy()
        if depth < 8:
            mask[:, 1:-1] = False
        if mask.any():
            row, index, joint = np.unravel_index(mask.argmax(), mask.shape)
            value = polygons[row, index, joint]
            hint = 'cambiare posa o orientamento' if quantity == 'posizione' else 'ridurre lo speed factor'
            raise ValueError(
                f'Limite di {quantity} non garantito: fr3_joint{joint+1}, segmento {segments[row]+1}, '
                f'{value:.5f} {unit} fuori da [{lower[joint]:.5f}, {upper[joint]:.5f}]. {hint}.'
            )
        levels = [polygons[uncertain]]
        while levels[-1].shape[1] > 1:
            p = levels[-1]
            levels.append(.5*p[:, 1:] + .5*p[:, :-1])
        left = np.stack([p[:, 0] for p in levels], axis=1)
        right = np.stack([p[:, -1] for p in reversed(levels)], axis=1)
        polygons = np.concatenate((left, right))
        segments = np.tile(segments[uncertain], 2)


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
        vmax = FR3_DQ_MAX * limits.velocity_fraction
        amax = FR3_DDQ_MAX * limits.acceleration_fraction
        _check_bounds(self.controls, FR3_Q_MIN + limits.joint_margin, FR3_Q_MAX - limits.joint_margin,
                      'posizione', 'rad')
        _check_bounds(velocity, -vmax, vmax, 'velocità', 'rad/s')
        _check_bounds(acceleration, -amax, amax, 'accelerazione', 'rad/s²')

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
