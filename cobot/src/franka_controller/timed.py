"""Interpolate a timed FR3 JointTrajectory without changing its knots or timing."""
import math

import numpy as np

from .trajectory_validation import (
    FR3_DDQ_MAX,
    FR3_DQ_MAX,
    FR3_Q_MAX,
    FR3_Q_MIN,
    TrajectoryValidationError,
    save_rejected_trajectory,
)

# Differenza ammessa tra l'inizio del piano e la posizione desiderata (q_d) del robot.
# A fine movimento il robot resta ~1.4e-4 rad dietro al comando: 1e-4 rifiutava sempre.
START_TOLERANCE = 0.005
# Durata massima del raccordo tra la posizione reale e l'inizio della traiettoria.
START_BLEND_TIME = 0.5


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
        self.raw = data
        self._offset = None
        self._blend = 0.0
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

    def check_start(self, q, tolerance=START_TOLERANCE):
        deviation = np.abs(np.asarray(q, dtype=float) - self.controls[0, 0])
        if np.any(deviation > tolerance):
            joint = int(np.argmax(deviation))
            raise ValueError(
                f'Stato iniziale cambiato: il giunto {joint + 1} si discosta di {deviation[joint]:.4f} rad '
                f'dall\'inizio del piano (massimo {tolerance:g} rad): ripianificare con MoveIt')

    def apply_start_offset(self, q):
        """Raccorda la partenza alla posizione attuale: l'offset iniziale svanisce in modo smooth."""
        self._offset = np.asarray(q, dtype=float) - self.controls[0, 0]
        self._blend = min(START_BLEND_TIME, self.duration / 2)

    def _derivative_samples(self, order, count=24):
        """Derivata di ordine `order` del polinomio di Bernstein di ogni tratto, valutata in `count` punti."""
        coefficients = self.controls
        degree = self.degree
        for k in range(order):
            coefficients = np.diff(coefficients, axis=1) * (degree - k) / self.dt[:, None]
        n = degree - order
        u = np.linspace(0.0, 1.0, count)[:, None]
        powers = np.arange(n + 1)
        weights = np.array([math.comb(n, i) for i in range(n + 1)])
        basis = weights * u**powers * (1 - u)**(n - powers)
        return np.einsum('ki,sij->skj', basis, coefficients), u[:, 0]

    def check_limits(self, limits):
        """
        Verifica limiti di posizione, velocità e accelerazione dei giunti.

        Prima il controllo sul poligono di controllo (garantito ma pessimista: un tratto
        finale molto corto lo fa fallire anche per un piano lento); se fallisce, si valutano
        i polinomi nei punti intermedi e si rifiuta solo se il limite è superato davvero,
        dicendo quale giunto, quando e di quanto.
        """
        dt = self.dt[:, None]
        velocity = self.degree*np.diff(self.controls, axis=1)/dt
        acceleration = (self.degree-1)*np.diff(velocity, axis=1)/dt
        q_lo, q_hi = FR3_Q_MIN+limits.joint_margin, FR3_Q_MAX-limits.joint_margin
        v_max, a_max = FR3_DQ_MAX*limits.velocity_fraction, FR3_DDQ_MAX*limits.acceleration_fraction
        if (np.isfinite(acceleration).all() and not np.any(self.controls < q_lo)
                and not np.any(self.controls > q_hi) and not np.any(np.abs(velocity) > v_max)
                and not np.any(np.abs(acceleration) > a_max)):
            return
        positions, u = self._derivative_samples(0)
        velocities, _ = self._derivative_samples(1)
        accelerations, _ = self._derivative_samples(2)
        instants = self.times[:-1, None] + u[None, :]*self.dt
        problems = []

        def worst(values, low, high, label, unit):
            excess = np.maximum(low - values, values - high)
            if not np.all(np.isfinite(values)):
                problems.append(f'{label}: valori non finiti')
                return
            if np.max(excess) <= 1e-9:
                return
            segment, sample, joint = np.unravel_index(int(np.argmax(excess)), excess.shape)
            value = values[segment, sample, joint]
            limit = high[joint] if value > high[joint] else low[joint]
            problems.append(
                f'{label}: giunto {joint + 1} a t={instants[segment, sample]:.2f} s '
                f'vale {value:.3f} {unit}, limite {limit:.3f} {unit}')

        worst(positions, q_lo, q_hi, 'posizione', 'rad')
        worst(velocities, -v_max, v_max, 'velocità', 'rad/s')
        worst(accelerations, -a_max, a_max, 'accelerazione', 'rad/s²')
        if not problems:
            return
        report = {'problems': problems, 'duration': self.duration, 'points': len(self.times),
                  'limits': {'velocity_fraction': limits.velocity_fraction,
                             'acceleration_fraction': limits.acceleration_fraction}}
        path = save_rejected_trajectory('timed_rejected', {**report, 'trajectory': self.raw})
        report['saved_to'] = path
        raise TrajectoryValidationError(
            'Limiti articolari o dinamici non rispettati: ' + '; '.join(problems)
            + '. Ripianificare con speed factor più basso.'
            + (f' (traiettoria salvata in {path})' if path else ''), report)

    def q_at(self, t):
        t = np.asarray(t, dtype=float)
        i = np.clip(np.searchsorted(self.times, t, side='right')-1, 0, len(self.dt)-1)
        u = np.clip((t-self.times[i])/self.dt[i, 0], 0, 1)[..., None]
        basis = self.weights * u**self.powers * (1-u)**(self.degree-self.powers)
        q = np.einsum('...i,...ij->...j', basis, self.controls[i])
        if self._offset is not None and self._blend > 0:
            x = np.clip(t/self._blend, 0, 1)
            q = q + (1-(10*x**3-15*x**4+6*x**5))[..., None]*self._offset
        return q

    def sample(self, dt):
        # Subdivide each interval: a global grid can nearly duplicate a knot
        # and amplify floating point noise in finite-difference velocity checks.
        counts = np.maximum(2, np.ceil(self.dt[:, 0]/dt).astype(int))
        times = np.concatenate([np.linspace(t, end, count, endpoint=False)
                                for t, end, count in zip(self.times, self.times[1:], counts)]
                               + [self.times[-1:]])
        return times, self.q_at(times)
