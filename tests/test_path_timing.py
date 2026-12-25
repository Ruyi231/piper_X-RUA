"""Isolated timing tests: only the planner's input types, no simulator."""
import numpy as np
import pytest
from scipy.interpolate import CubicSpline, PchipInterpolator
from scipy.spatial.transform import Rotation

from sim.path_timing import _rotation_steps, retime


DT = .002


def _time(s, *, x=0., angle=0., spline=None, **kwargs):
    zeros = np.zeros_like(s)
    reference = np.column_stack((x+zeros, zeros, zeros))
    rotation = Rotation.from_euler('z', (angle+zeros)[:, None])
    if spline is None:
        spline = CubicSpline(s, np.zeros((len(s), 6)))
    params = dict(max_speed_mps=.25, duration_s=None, dt=DT, cruise=False)
    u = retime(s, reference, rotation, spline, **(params | kwargs))
    assert u.ndim == 1 and u[0] > 0 and u[-1] == 1.
    assert np.all(np.diff(u) > 0)
    return np.r_[0., u]


def _check(position, speed, acceleration):
    v = np.diff(position, axis=0)/DT
    assert abs(v).max() <= speed + 1e-9
    assert abs(np.diff(v, axis=0)).max()/DT <= acceleration + 1e-7
    assert abs(v[[0, -1]]).max() < .01*speed


@pytest.mark.parametrize('cruise', [False, True])
def test_local_rotation_bottleneck_brakes_then_recovers(cruise):
    # A short reorientation between long, straight legs. The old peak-slope
    # clock would spend at least 7.8 s even in cruise mode.
    s = np.linspace(0, 1, 401)

    def angle(u):
        w = np.clip((u-.4)/.2, 0., 1.)
        return 1.0*w**3*(10-15*w+6*w**2)

    u = _time(s, x=.6*s, angle=angle(s), cruise=cruise)
    _check(.6*u, .25, 3.)
    _check(angle(u), 1.5, 12.)
    v = .6*np.diff(u)/DT
    assert len(v)*DT < 4.
    assert v[np.searchsorted(u, [.2, .8])].min() > .23
    assert v[np.searchsorted(u, .5)] < .1
    assert v.min() > 0


def test_joint_limits_and_interior_peak_on_nonuniform_grid():
    s = np.r_[np.linspace(0, .3, 25), .6, np.linspace(.72, 1, 17)]
    # The peak of the quadratic derivative falls between sample points.
    def q(u):
        return 4*u - 5*(u-.45)**3

    spline = CubicSpline(s[::2], np.column_stack([q(s[::2]), -q(s[::2])]))
    u = _time(s, spline=spline)
    _check(spline(u), 3., 24.)
    assert abs(np.diff(spline(u), axis=0)).max()/DT > 2.


def test_turnaround_slows_locally_and_respects_acceleration():
    s = np.linspace(0, 1, 301)

    def x(u):
        return .15*np.sin(np.pi*u)

    u = _time(s, x=x(s), max_speed_mps=.18)
    _check(x(u), .18, 3.)
    assert (len(u)-1)*DT < 2.6


def test_rotation_only_through_pi():
    s = np.linspace(0, 1, 121)
    u = _time(s, angle=2.8+1.8*s)
    _check(1.8*u, 1.5, 12.)
    assert (len(u)-1)*DT < 1.7


@pytest.mark.parametrize('cruise, floor', [(True, .32), (False, .16)])
def test_stationary_and_minimum_duration_keep_legacy_clock(cruise, floor):
    s = np.linspace(0, 1, 9)
    assert len(_time(s, cruise=cruise))-1 == round(floor/DT)
    u = _time(s, x=.2*s, duration_s=2.001, cruise=cruise)
    assert len(u)-1 == 1001
    t = np.linspace(0, 1, len(u))
    if cruise:
        assert u[300:701] == pytest.approx(1.25*(t[300:701]-.1))
    else:
        assert u == pytest.approx(t**3*(10-15*t+6*t**2))


def test_two_samples_fall_back_to_conservative_ease():
    s = np.array([0., 1.])
    u = _time(s, x=.4*s)
    assert (len(u)-1)*DT == pytest.approx(3.)
    _check(.4*u, .25, 3.)


def test_limit_applies_to_selected_clock_in_whole_ticks():
    s = np.linspace(0, 1, 101)
    assert len(_time(s, duration_s=120.))-1 == 60000
    for args in [dict(duration_s=120.001), dict(duration_s=120., dt=.007),
                 dict(x=.4*s, max_speed_mps=.001)]:
        with pytest.raises(ValueError, match='120'):
            _time(s, **args)
    # The global ease clock would exceed 120 s, the local one need not.
    u = _time(s, x=.4*s, max_speed_mps=.005)
    assert 80 <= (len(u)-1)*DT < 90


@pytest.mark.parametrize('params', [dict(dt=0), dict(max_speed_mps=-1), dict(duration_s=np.nan)])
def test_reject_invalid_timing(params):
    with pytest.raises(ValueError):
        _time(np.linspace(0, 1, 9), **params)


def test_quaternion_sign_and_changing_axis():
    q = Rotation.from_euler('xyz', [[.3, .5, .6], [.4, .5, .6], [.4, .5, .6], [.2, .1, .5]])
    signed = q.as_quat()
    signed[1::2] *= -1
    expected = (q[1:]*q[:-1].inv()).as_rotvec()
    assert _rotation_steps(Rotation.from_quat(signed)) == pytest.approx(expected, abs=1e-12)


def test_piecewise_cubic_with_discontinuous_second_derivative():
    s = np.linspace(0, 1, 21)
    q = PchipInterpolator(s[::2], np.array([0., .1, .3, .32, .33, .3, -.2, -.3, -.3, -.2, 0.])[:, None])
    u = _time(s, spline=q)
    _check(q(u), 3., 24.)


def test_reject_duplicate_samples():
    with pytest.raises(ValueError, match='increasing'):
        _time(np.array([0., .5, .5, 1.]), spline=CubicSpline([0., 1.], [[0.], [1.]]))


@pytest.mark.parametrize('shape', ['cubic', 'pchip'])
def test_control_jerk_at_rest_and_inside_path(shape):
    from sim.path_timing import smooth_clock
    s = np.linspace(0, 1, 201)
    ref = np.column_stack([.09*s, s*0, s*0])
    r = Rotation.from_euler('z', s[:, None]*.3)
    x = np.linspace(0, 1, 6)
    joint = np.array([0., .25, .255, .19, .35, .4])
    cls = PchipInterpolator if shape == 'pchip' else CubicSpline
    spline = cls(x, np.column_stack([joint, -.5*joint]))
    u = retime(s, ref, r, spline, max_speed_mps=.25, duration_s=None, dt=DT, cruise=True)
    def jaws(u):
        return np.minimum(u[:, None]*.45, .04)
    ticks = np.r_[0., smooth_clock(u, DT, spline, s, ref, r, .25, jaws)]
    assert len(ticks) >= len(u) and ticks[-1] == 1 and np.all(np.diff(ticks) >= 0)
    assert np.max(abs(np.diff(jaws(ticks), axis=0)))/DT <= .53
    assert np.max(np.diff(ticks))*.09/DT <= .25
    q = np.pad(spline(ticks), ((2, 2), (0, 0)), mode='edge')
    for limit in (3., 24., 1200.):
        q = np.diff(q, axis=0)/DT
        assert abs(q).max() <= limit+1e-7


def test_clock_stops_on_cancel_or_excessive_stretch():
    from threading import Event
    from sim.path_timing import smooth_clock
    s = np.linspace(0, 1, 51)
    args = (s[1:], DT, CubicSpline(s, (500*s)[:, None]), s, np.zeros((len(s), 3)),
            Rotation.identity(len(s)), .25)
    stop = Event()
    stop.set()
    with pytest.raises(InterruptedError):
        smooth_clock(*args, cancel=stop)
    with pytest.raises(ValueError, match='120'):
        smooth_clock(*args)
