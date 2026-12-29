"""Reproduce a donor shank/receiver palm conflict without touching a live service."""
from copy import deepcopy
from threading import Event

import mujoco as mj
import numpy as np
import pytest
from pydantic import ValidationError

from shared.schemas import CompareProgramsRequest, ProgramRequest
from sim import motion_program
from tests.rua_trials import OfflineRobot
from tests.test_compare_programs import handover, move


def blocked_exit():
    actions = handover(35)
    actions[12:13] = [move('left', [-60, 0, 220]), move('left', [45, 170, 280])]
    return actions


def revised_exit(actions):
    """A second caller-authored candidate, never built by the planner."""
    revised = deepcopy(actions)
    old = revised[13]
    end = dict(xyz_mm=old['target_xyz_mm'])
    if old.get('target_rpy_deg') is not None:
        end['rpy_deg'] = old['target_rpy_deg']
    revised[13] = dict(type='move_spline', arm=old['arm'], max_speed_mps=old['max_speed_mps'],
                       waypoints=[dict(xyz_mm=[-60, 0, 325]), dict(xyz_mm=[-18.42, 189.432, 302.5]), end])
    return revised


def test_only_explicit_second_route_passes_and_is_fully_rechecked(monkeypatch):
    robot = OfflineRobot()
    try:
        robot.reset('gso_semantic_sorting')
        mj.mj_step(robot.model, robot._live, nstep=250)
        _, meta = robot.capture_observation(('head_overview', 'table_side'))
        fid = meta['frame_id']
        initial = robot.data
        views = robot.skill_views(fid, program=True, moving_arms=('left',))
        def refresh():
            return robot.skill_views(fid, program=True)

        original = blocked_exit()
        revised = revised_exit(original)
        invalid = revised[:-1] + [move('right', [800, 0, 200])]
        req = CompareProgramsRequest(preflight='physics', frame_id=fid,
                                     programs=[dict(actions=a) for a in (original, revised, invalid)])
        before = req.model_dump_json()
        with monkeypatch.context() as guard:
            guard.setattr(robot, '_submit', lambda *a, **kw: pytest.fail('live command during comparison'))
            result = motion_program.run(robot, req, Event(), views, preview=True, refresh=refresh)
            assert result.ok and not result.steps and req.model_dump_json() == before
            row, alternative, bad = result.evaluations
            assert all('repair' not in r and 'replan' not in r for r in result.evaluations)
            assert not row['ok'] and row['code'] == 'SELF_COLLISION' and row['failed_index'] == 13
            collision = row['collision']
            assert set(collision['parts']) == {'left_shank2', 'right_gripper_base'}
            assert collision['clearance_mm'] < 0 and collision['tcp_distance_mm'] > 40
            assert np.linalg.norm(collision['normal_0_to_1']) == pytest.approx(1, abs=1e-5)
            assert alternative['ok'] and alternative['reused_prefix_steps'] == 13, alternative
            assert alternative['contacts'][1]['same_load'] and 'failed_index' not in alternative
            assert revised[13]['waypoints'][-1]['xyz_mm'] == original[13]['target_xyz_mm']
            assert revised[13]['max_speed_mps'] == original[13]['max_speed_mps']
            assert robot.data.time == initial.time
            np.testing.assert_array_equal(robot.data.qpos, initial.qpos)
            # A downstream failure must never turn a local fix into a passing plan.
            assert not bad['ok'] and bad['failed_index'] == 17 and bad['reused_prefix_steps'] == 17
        # No execution shortcut: the caller submits an ordinary explicit program.
        program = ProgramRequest(frame_id=fid, actions=revised)
        execution_views = robot.skill_views(fid, program=True, moving_arm='left')
        result = motion_program.run(robot, program, Event(), execution_views, preview=False, refresh=refresh)
        assert result.ok and len(result.steps) == 18 and result.steps[10]['same_load'], result
        assert result.steps[13]['stage'] == 'move_spline'
        mj.mj_step(robot.model, robot._live, nstep=500)
        assert [obj.id for obj in robot.state().objects if obj.released_in_box] == ['blue_mug']
    finally:
        robot.close()


@pytest.mark.parametrize('option', [False, True, 'true'])
def test_caller_cannot_enable_route_rewriting(option):
    actions = blocked_exit()
    actions[13]['duration_s'] = 1.
    plan = CompareProgramsRequest(frame_id='f', programs=[dict(actions=actions)]).programs[0]
    assert plan.actions[13].type == 'move_linear' and plan.actions[13].duration_s == 1.
    with pytest.raises(ValidationError, match='repair_retreat'):
        ProgramRequest(frame_id='f', actions=actions, repair_retreat=option)
    with pytest.raises(ValidationError, match='repair_retreat'):
        CompareProgramsRequest(frame_id='f', programs=[plan], repair_retreat=option)
