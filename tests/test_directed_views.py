"""Explicit one-trip inspection: no fallback, side choice, or implied grasp."""
import numpy as np
import pytest
from pydantic import ValidationError

from shared.schemas import AnalyzeRegionRequest
from sim import active_perception as active
from sim.kinematics import measured_fk, robot_model
from tests.rua_trials import OfflineRobot
from tests.test_analyze_region import analyze
from tests.test_contact_roles import _lift, _place


@pytest.mark.parametrize('angles', [(170, -160), (-60, 60), (0, -90), (135., 65.)])
def test_exact_pair_is_ordered_and_has_a_single_return(angles):
    data = measured_fk(robot_model()[0].qpos0)
    survey = active.Survey((0, 0), np.array([43., -57., 31.]), None, 'requested')
    req = AnalyzeRegionRequest(frame_id='f', arm='right', target_uv=(50, 50), scan='auto',
                               view_yaws_deg=angles)
    route, = active._poses(data, req.arm, survey, view_yaws_deg=req.view_yaws_deg)
    assert [s.target_rpy_deg[2] for s in route[:2]] == list(angles)
    reverse, = active._poses(data, req.arm, survey, view_yaws_deg=angles[::-1])
    for first, last in zip(route[:2], reversed(reverse[:2])):
        assert first.target_xyz_mm == last.target_xyz_mm
        assert first.target_rpy_deg == last.target_rpy_deg
    assert route[-1] == reverse[-1] == next(active._poses(data, req.arm, survey))[-1]


@pytest.mark.parametrize('bad', [
    dict(arm=None), dict(arm='auto'), dict(scan='off'), dict(view_yaw_deg=0.),
    *(dict(view_yaws_deg=pair) for pair in [(0,), (0, 31, 90), (0, 29.9), (0, -120.1), (180, -180),
                                           (170, -170), (0, False), (30, '90'), (90., 181.), (0, np.nan)])])
def test_invalid_or_unauthorized_pair_is_rejected_by_service(bad):
    options = dict(arm='left', scan='always', view_yaws_deg=[0, 60]) | bad
    with pytest.raises(ValidationError):
        AnalyzeRegionRequest(frame_id='f', target_uv=[10, 11], **options)


def test_obstructed_pair_never_switches_order_arm_or_angle(monkeypatch):
    from sim.safety import reject
    robot = OfflineRobot()
    tried = []

    def blocked(ctx, data, arm, actions, *_args, **_kwargs):
        tried.append((arm, [a.target_rpy_deg[2] for a in actions[:2]]))
        return [], None, reject('obstacle', 'OBSTACLE_COLLISION')

    try:
        frame, image = _place(robot, -19, 137, -16)
        arm, _, uv = _lift(image)
        monkeypatch.setattr(active, '_prepare', blocked)
        monkeypatch.setattr(robot, '_submit', lambda *_a, **_k: pytest.fail('unexpected motion'))
        report = analyze(robot, frame['frame_id'], uv, arm=arm, scan='always', view_yaws_deg=(64., -28.))
        assert report.code == 'OBSTACLE_COLLISION' and not report.steps
        assert report.inspection['views'] == [] and tried == [(arm, [64., -28.])]
        assert robot.frame_current(frame['frame_id'])
    finally:
        robot.close()


@pytest.mark.parametrize('y,angles', [(123, (0., 90.)), (-123, (90., 0.))])
def test_actual_eyes_follow_input_order_before_return(y, angles):
    robot = OfflineRobot()
    try:
        frame, image = _place(robot, -24, y, 24)
        arm, _, uv = _lift(image)
        before = robot.data.site(arm+'_tcp').xpos.copy()
        result = analyze(robot, frame['frame_id'], uv, arm=arm, scan='always', view_yaws_deg=angles)
        assert result.ok, result
        assert [s['stage'] for s in result.steps] == ['inspect', 'inspect', 'scan_return']
        assert all(s['arm'] == arm for s in result.steps)
        report = result.inspection
        assert report['view_yaws_deg'] == list(angles) and 'view_yaw_deg' not in report
        assert report['baseline_mm'] >= 30 and report['frame_id'] != frame['frame_id']
        assert not robot.frame_current(frame['frame_id']) and robot.frame_current(report['frame_id'])
        eyes = np.array([v['origin_mm'] for v in report['views'][2:]])
        rays = np.array(report['focus_mm'])-eyes
        np.testing.assert_allclose(np.degrees(np.arctan2(rays[:, 1], rays[:, 0])), angles, atol=3)
        np.testing.assert_allclose(robot.data.site(arm+'_tcp').xpos, before, atol=.002)
    finally:
        robot.close()
