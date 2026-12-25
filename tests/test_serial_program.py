"""A test caller, not the SDK, supplies the two-arm handoff and timing."""
import json
from threading import Event

import numpy as np
import pytest
from pydantic import ValidationError

from shared.schemas import ProgramRequest
from sim import motion_program
from tests.live import service
from tests.rua_trials import OfflineRobot
from tests.test_skills import cli


def line(arm, y, z, angles=None):
    return dict(arm=arm, type='move_linear', target_xyz_mm=[0, y, z], target_rpy_deg=angles)


def grip(arm, action, **kw):
    return dict(arm=arm, type='gripper', action=action, **kw)


def test_no_implicit_second_pick_or_ambiguous_arm():
    for actions in ([dict(type='return_home')], [grip('left', 'close', expected_width_mm=40),
                     grip('right', 'close', expected_width_mm=40)],
                    [grip('left', 'close', expected_width_mm=40, receive_from='right')]):
        with pytest.raises(ValidationError):
            ProgramRequest(frame_id='f', actions=actions)


def test_rejected_later_step_and_preview_do_not_move():
    robot = OfflineRobot()
    try:
        _, frame = robot.capture_observation(('head_overview', 'table_side'))
        fid = frame['frame_id']
        views = robot.skill_views(fid, program=True)
        initial = robot.data
        for bad in (True, False):
            actions = [line('right', -225, 160), line('left', 900 if bad else 100, 140)]
            req = ProgramRequest(frame_id=fid, actions=actions)
            result = motion_program.run(robot, req, Event(), views, preview=not bad, refresh=lambda: views)
            if bad:
                assert result.code == 'WORKSPACE_LIMIT' and result.failed_index == 1
                assert (result.failure_phase, result.failed_arm, result.failed_stage) == ('preflight', 'left', 'move_linear')
            else:
                assert result.ok and [row['arm'] for row in result.preview] == ['right', 'left']
            assert not result.steps and initial.time == robot.data.time
            np.testing.assert_array_equal(initial.qpos, robot.data.qpos)
            np.testing.assert_array_equal(initial.ctrl, robot.data.ctrl)
    finally:
        robot.close()


def test_cli_serial_airborne_receive_then_release(tmp_path):
    left, right = 'left', 'right'
    up, tilted = [0, 0, 90], [0, -60, 90]
    actions = [line(left, 220, 120, up), line(left, 220, 40), grip(left, 'close', expected_width_mm=40),
               line(left, 220, 140), line(left, 20, 140), line(right, -200, 120, up),
               line(right, -120, 120), line(right, -120, 120, tilted), line(right, -24, 120),
               grip(right, 'close', expected_width_mm=40, receive_from=left), grip(left, 'open'),
               line(left, 120, 140), line(right, -24, 160), line(right, -224, 160),
               line(right, -224, 95), grip(right, 'open'), line(right, -224, 160)]
    with service(tmp_path/'episodes') as (http, _):
        cli(http, 'reset', '--scene', 'bimanual_handover')
        frame = cli(http, 'look')['frame_id']
        result = cli(http, 'execute-program', '--frame-id', frame, '--actions', json.dumps(actions))
        assert result['ok'] and result['selected_arm'] is None
        assert [s['arm'] for s in result['steps']] == [a['arm'] for a in actions]
        assert result['steps'][9]['same_load'] is True and result['steps'][10]['stage'] == 'open'
        assert http.get('/api/state').json()['objects'][0]['released_in_box']
