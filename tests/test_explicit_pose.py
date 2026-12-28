"""Agent selects the final orientation. Neither photo analysis nor shortcuts own this path."""
import json
from threading import Event

import numpy as np
import pytest
from pydantic import ValidationError

from shared.schemas import ProgramRequest
from sim import motion_program, skill_executor, grasp_planner
from tests.live import service
from tests.rua_trials import OfflineRobot
from tests.test_skills import cli


def test_agent_pose_required_and_no_auto_retry(monkeypatch):
    target = dict(type='move_pose', target_xyz_mm=[0, 100, 100])
    for a in [target, dict(target, target_rpy_deg=None), dict(target, target_rpy_deg=[0, 0, False])]:
        with pytest.raises(ValidationError):
            ProgramRequest(frame_id='frame', arm='left', actions=[a])
    robot = OfflineRobot()
    try:
        _, frame = robot.capture_observation()
        fid = frame['frame_id']
        views = robot.skill_views(fid, program=True, moving_arm='left')
        def forbidden(*a, **kw):
            pytest.fail('Explicit agent programs must not call an automatic grasp policy')
        monkeypatch.setattr(skill_executor, '_tidy_plan', forbidden)
        monkeypatch.setattr(grasp_planner, 'candidates', forbidden)
        def run(action, preview):
            req = ProgramRequest(frame_id=fid, arm='left', actions=[action])
            return motion_program.run(robot, req, Event(), views, preview=preview, refresh=lambda: views)
        q0 = robot.data.qpos.copy()
        invalid = run(dict(target, target_rpy_deg=[0, 0, 0], target_xyz_mm=[0,100,0]), False)
        assert not invalid.ok and invalid.failed_stage == 'move_pose' and not invalid.steps
        np.testing.assert_array_equal(robot.data.qpos, q0)
        for rpy in ([0, 14, -22], [0, -10, 30]):
            action = dict(target, target_rpy_deg=rpy)
            out = run(action, True)
            assert out.ok and not out.steps and len(out.preview) == 1, out
            np.testing.assert_allclose(out.preview[0]['path'][-1]['rpy_deg'], rpy, atol=.25)
        np.testing.assert_array_equal(robot.data.qpos, q0)
        out = run(action, False)
        assert out.ok and [s['stage'] for s in out.steps] == ['move_pose'], out
        np.testing.assert_allclose(robot.state().left.rpy_deg, rpy, atol=.25)
        np.testing.assert_allclose(robot.state().right.xyz_mm, frame['right']['xyz_mm'], atol=.25)
    finally:
        robot.close()


def test_check_program_is_read_only_and_pose_roundtrips(tmp_path):
    with service(tmp_path/'episodes') as (http, _):
        frame = cli(http, 'look')['frame_id']
        actions = [dict(type='move_pose', target_xyz_mm=[0, 100, 115], target_rpy_deg=[4, -9, 15])]
        body = dict(frame_id=frame, arm='left', actions=actions)
        result = http.post('/api/check_program', json=body).raise_for_status().json()
        assert result['ok'] and not result['steps']
        args = ['--frame-id', frame, '--arm', 'left', '--actions', json.dumps(actions)]
        checked = cli(http, 'check-program', *args)
        assert checked['ok'] and not checked['steps']
        assert cli(http, 'execute-program', *args)['ok']
        np.testing.assert_allclose(cli(http, 'state')['left']['rpy_deg'], [4, -9, 15], atol=.25)
