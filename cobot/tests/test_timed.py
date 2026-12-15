import numpy as np
import pytest
from franka_controller.timed import TimedTrajectory
from franka_controller.trajectory_validation import ValidationLimits


def plan():
    return dict(joint_names=[f'fr3_joint{i}' for i in range(7, 0, -1)], points=[
        dict(time_from_start=t, positions=[0.,1.5,0.,-2.,0.,0.,q], velocities=[0.]*6+[v], accelerations=[0.]*7)
        for t, q, v in [(0,0,0), (.4,.02,.1), (1,.05,0)]])


def test_continuous():
    path = TimedTrajectory(plan())
    path.check_start([0,0,0,-2,0,1.5,0])
    path.check_limits(ValidationLimits())
    assert path.duration == 1
    assert np.allclose(path.q_at(.4), [.02,0,0,-2,0,1.5,0])
    for h in [-1e-5, 1e-5]:
        assert (path.q_at(.4+h)[0]-.02)/h == pytest.approx(.1, abs=1e-6)
    assert np.allclose(path.end_point, [.05,0,0,-2,0,1.5,0])
    with pytest.raises(ValueError):
        path.check_start(np.ones(7))


@pytest.mark.parametrize('field,value', [('time_from_start',0), ('velocities',[1]*6),
    ('positions',[float('nan')]*7), ('accelerations',[100]*7)])
def test_reject(field,value):
    payload = plan()
    payload['points'][1][field] = value
    with pytest.raises(ValueError):
        TimedTrajectory(payload).check_limits(ValidationLimits())


def test_bernstein_hull_is_not_the_peak_acceleration():
    payload = plan()
    payload['points'] = payload['points'][::2]
    # Minimum jerk over 0.25s: a_peak=4.62, but control polygon reaches 16.
    payload['points'][1]['time_from_start'] = .25
    TimedTrajectory(payload).check_limits(ValidationLimits())
    payload['points'][1]['time_from_start'] = .15
    with pytest.raises(ValueError, match='accelerazione.*fr3_joint1'):
        TimedTrajectory(payload).check_limits(ValidationLimits())


def test_position_violation_identifies_joint():
    payload = plan()
    payload['points'][-1]['positions'][1] = .5
    with pytest.raises(ValueError, match='posizione.*fr3_joint6'):
        TimedTrajectory(payload).check_limits(ValidationLimits())
