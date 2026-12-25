"""Regression cases for the continuous joint path, independent of scene layout."""
from threading import Event
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.interpolate import CubicSpline

from shared.schemas import Waypoint
from sim import trajectory_planner as planner
from tests.rua_trials import OfflineRobot


@pytest.mark.parametrize('sign', [-1, 1])
def test_between_tick_extremum_and_true_limit(sign):
    bounds = SimpleNamespace(low=np.deg2rad([-100, -180]), high=np.deg2rad([100, 180]),
                             names=['left_joint4', 'left_joint5'])
    phase = np.array([0., .5, 1.])
    q = np.deg2rad([[95, 10], [100, 30], [98, 25]]) * sign
    original = CubicSpline(phase, q)
    assert np.max(abs(original([.25, .75])[:, 0])) < bounds.high[0]
    assert np.max(abs(original(planner._extrema(original))[:, 0])) > bounds.high[0]
    repaired, problem = planner._bounded_spline(phase, q, bounds)
    assert problem is None
    np.testing.assert_allclose(repaired(phase), q, atol=1e-12)
    np.testing.assert_array_equal(repaired.c[:, :, 1], original.c[:, :, 1])
    assert np.max(abs(repaired(np.linspace(0, 1, 20001))[:, 0])) <= bounds.high[0]+1e-12
    q[1, 0] += sign*np.deg2rad(.25)
    repaired, (idx, error) = planner._bounded_spline(phase, q, bounds)
    assert repaired is None and idx == 0 and error.limit_joints == ('left_joint4',)
    assert '0.250000' in error.message and '100.250000' in error.message


def test_mismatched_midpoint_triggers_local_ik_only(monkeypatch):
    robot = OfflineRobot()
    try:
        robot.reset('single_pick_place')
        before = robot.data
        calls = []
        original = planner._bounded_spline

        def disturbed(phase, path, solver):
            calls.append(phase.copy())
            spline, problem = original(phase, path, solver)
            if len(calls) == 1:
                # Introduce a small FK error in the first interval only.
                spline.c[-1, 0, 0] += .025
            return spline, problem

        monkeypatch.setattr(planner, '_bounded_spline', disturbed)
        def plan():
            return planner.plan(robot.data, 'left', [Waypoint(xyz_mm=(12, 100, 140))],
                                robot.model.key(robot.scene).qpos, robot._allowed, Event())
        result = plan()
        assert result.report.ok and result.report.max_pos_err_mm < 3
        assert len(calls) == 2
        np.testing.assert_array_equal(calls[1], np.insert(calls[0], 1, calls[0][1]/2))
        np.testing.assert_array_equal(before.qpos, robot.data.qpos)
        np.testing.assert_array_equal(before.ctrl, robot.data.ctrl)
    finally:
        robot.close()
