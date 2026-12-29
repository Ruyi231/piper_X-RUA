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
                    [grip('left', 'close', expected_width_mm=40, receive_from='left')],
                    [grip('left', 'open'), grip('right', 'close', receive_from='left')]):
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


def airborne_cube():
    left, right = 'left', 'right'
    up, tilted = [0, 0, 90], [0, -60, 90]
    actions = [line(left, 220, 120, up), line(left, 220, 40), grip(left, 'close'),
               line(left, 220, 140), line(left, 20, 140), line(right, -200, 120, up),
               line(right, -120, 120), line(right, -120, 120, tilted), line(right, -24, 120),
               grip(right, 'close', receive_from=left), grip(left, 'open'),
               line(left, 120, 140), line(right, -24, 160), line(right, -224, 160),
               line(right, -224, 95), grip(right, 'open'), line(right, -224, 160)]
    return actions


def test_cli_serial_airborne_receive_then_release(tmp_path):
    left, right = 'left', 'right'
    actions = airborne_cube()
    with service(tmp_path/'episodes') as (http, _):
        cli(http, 'reset', '--scene', 'bimanual_handover')
        initial = cli(http, 'state')
        frame = cli(http, 'look')['frame_id']
        # Match Windows PowerShell 5.1's untyped positional arguments.
        for action in actions:
            for key in ('target_xyz_mm', 'target_rpy_deg'):
                if action.get(key):
                    action[key] = [str(x) if x < 0 else x for x in action[key]]
        args = ['--frame-id', frame, '--actions', json.dumps(actions)]
        preview = cli(http, 'preview', *args)
        assert preview['ok'] and not preview['steps'] and len(preview['preview']) == len(actions)+2
        assert [step['stage'] for step in preview['preview'][-2:]] == ['return_home']*2
        result = cli(http, 'execute-program', *args)
        assert result['ok'] and result['selected_arm'] is None
        assert [s['arm'] for s in result['steps']] == [a['arm'] for a in actions]+[right, left]
        assert [s['stage'] for s in result['steps'][-2:]] == ['return_home']*2
        final = cli(http, 'state')
        for arm in (left, right):
            verified = result['arm_finish'][arm]
            assert verified['status'] == 'home_verified'
            assert verified['home_pos_err_mm'] <= 3 and verified['home_rot_err_deg'] <= 2
            np.testing.assert_allclose(verified['xyz_mm'], final[arm]['xyz_mm'], atol=1.)
            np.testing.assert_allclose(final[arm]['xyz_mm'], initial[arm]['xyz_mm'], atol=1.)
        assert result['steps'][9]['same_load'] is True and result['steps'][10]['stage'] == 'open'
        assert http.get('/api/state').json()['objects'][0]['released_in_box']


def test_tilted_handle_then_rotate_horizontally_toward_bin():
    """The caller chooses a tilted pose and an escape route, not a named SDK task."""
    import mujoco as mj
    from shared.schemas import EvaluateGraspsRequest
    from sim import grasp_planner, perception
    from sim.ik_solver import pose

    robot = OfflineRobot()
    try:
        robot.reset('gso_semantic_sorting')
        mj.mj_step(robot.model, robot._live, nstep=250)
        _, meta = robot.capture_observation(('head_overview', 'table_side'))
        fid = meta['frame_id']

        def refresh():
            return robot.skill_views(fid, program=True, moving_arm='left')

        views = refresh()
        head, side = (perception.point_cloud(*v) for v in views[:2])
        segment = perception.segment(head, (279, 196), side=side)
        options = grasp_planner.candidates(segment.points, 'handle', 'tilted', segment=segment)
        candidates = [dict(xyz_mm=g.xyz, rpy_deg=g.rpy, opening_mm=g.width+22, expected_width_mm=g.width)
                      for g in options]
        batch = EvaluateGraspsRequest(arm='left', frame_id=fid, candidates=candidates)
        checked = motion_program.run(robot, batch, Event(), views, preview=True, refresh=refresh)
        g = min((options[e['index']] for e in checked.evaluations if e['ok']), key=lambda g: abs(g.rpy[1]-15))
        actions = [dict(type='move_linear', arm='right', target_xyz_mm=[115,-250,190], max_speed_mps=.17),
                   grip('left', 'set', opening_mm=g.width+22),
                   dict(type='move_arc', target_xyz_mm=g.xyz-g.approach*80, target_rpy_deg=g.rpy, clearance_mm=25),
                   dict(type='move_linear', target_xyz_mm=g.xyz, max_speed_mps=.17),
                   grip('left', 'close', expected_width_mm=g.width),
                   dict(type='move_linear', target_xyz_mm=g.xyz+[0,0,140], max_speed_mps=.17),
                   # Sideways transfer: the handle must not remain frozen behind the jaws.
                   dict(type='move_linear', target_xyz_mm=[-49,53,198], target_rpy_deg=[-60,7,6], max_speed_mps=.17),
                   dict(type='move_linear', target_xyz_mm=[0,-100,305], target_rpy_deg=[-90,35,0], max_speed_mps=.17)]
        program = ProgramRequest(arm='left', frame_id=fid, actions=actions)
        initial = robot.data
        preview = motion_program.run(robot, program, Event(), views, preview=True, refresh=refresh)
        assert preview.ok and not preview.steps, preview
        np.testing.assert_array_equal(initial.qpos, robot.data.qpos)
        result = motion_program.run(robot, program, Event(), views, preview=False, refresh=refresh)
        assert result.ok and result.steps[4]['contact']['bilateral'], result
        # Independent postconditions: the handle is retained, tool points horizontally toward -Y.
        final = robot.data
        assert robot._contact_body(final, 'left') == robot.model.body('blue_mug').id
        np.testing.assert_allclose(-pose(final, 'left')[1].as_matrix()[:,2], [0,-1,0], atol=.003)
    finally:
        robot.close()
