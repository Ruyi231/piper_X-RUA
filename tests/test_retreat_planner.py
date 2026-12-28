"""Reproduce a donor shank/receiver palm conflict without touching a live service."""
from threading import Event

import mujoco as mj
import numpy as np
import pytest
from pydantic import ValidationError

from shared.schemas import CompareProgramsRequest, ProgramRequest, ProgramResult
from sim import motion_program, retreat_planner
from sim.serial_program import RolloutEvidence
from tests.rua_trials import OfflineRobot
from tests.test_compare_programs import handover, move


def blocked_exit():
    actions = handover(35)
    actions[12:13] = [move('left', [-60, 0, 220]), move('left', [45, 170, 280])]
    return actions


def test_donor_exit_repaired_from_release_checkpoint_then_fully_rechecked(monkeypatch):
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

        def compare(actions, enabled):
            req = CompareProgramsRequest(preflight='physics', frame_id=fid, programs=[dict(actions=actions)], repair_retreat=enabled)
            result = motion_program.run(robot, req, Event(), views, preview=True, refresh=refresh)
            assert result.ok and not result.steps
            return result.evaluations[0]

        actions = blocked_exit()
        with monkeypatch.context() as guard:
            guard.setattr(robot, '_submit', lambda *a, **kw: pytest.fail('live command during search'))
            strict = compare(actions, False)
            assert strict['code'] == 'SELF_COLLISION' and 'repair' not in strict
            row = compare(actions, True)
            assert not row['ok'] and row['code'] == strict['code'] and row['failed_index'] == 13
            collision = row['collision']
            assert set(collision['parts']) == {'left_shank2', 'right_gripper_base'}
            assert collision['clearance_mm'] < 0 and collision['tcp_distance_mm'] > 40
            assert np.linalg.norm(collision['normal_0_to_1']) == pytest.approx(1, abs=1e-5)
            patch = row['repair']
            assert patch['ok'] and patch['action_index'] == patch['reused_prefix_steps'] == 13, patch
            assert patch['contacts'][1]['same_load'] and 'failed_index' not in patch
            assert 1 <= patch['attempts'] <= 20 and patch['replacement']['type'] == 'move_spline'
            assert patch['replacement']['waypoints'][-1]['xyz_mm'] == actions[13]['target_xyz_mm']
            assert patch['replacement']['max_speed_mps'] == actions[13]['max_speed_mps']
            assert robot.data.time == initial.time
            np.testing.assert_array_equal(robot.data.qpos, initial.qpos)
            # A downstream failure must never turn a local fix into a passing plan.
            invalid = actions[:-1] + [move('right', [800, 0, 200])]
            bad = compare(invalid, True)['repair']
            assert not bad['ok'] and 'replacement' not in bad and bad['failed_index'] == 17
        # No execution shortcut: the caller submits an ordinary explicit program.
        actions[13] = patch['replacement']
        program = ProgramRequest(frame_id=fid, actions=actions)
        execution_views = robot.skill_views(fid, program=True, moving_arm='left')
        result = motion_program.run(robot, program, Event(), execution_views, preview=False, refresh=refresh)
        assert result.ok and len(result.steps) == 18 and result.steps[10]['same_load'], result
        assert result.steps[13]['stage'] == 'move_spline'
        mj.mj_step(robot.model, robot._live, nstep=500)
        assert [obj.id for obj in robot.state().objects if obj.released_in_box] == ['blue_mug']
    finally:
        robot.close()


def test_repair_never_changes_explicit_timing_or_non_donor_actions():
    actions = blocked_exit()
    req = CompareProgramsRequest(frame_id='f', programs=[dict(actions=actions)])
    assert req.repair_retreat is False
    with pytest.raises(ValidationError):
        ProgramRequest(frame_id='f', actions=actions, repair_retreat=True)
    with pytest.raises(ValidationError):
        CompareProgramsRequest(frame_id='f', programs=req.programs, repair_retreat='true')
    plan = req.programs[0]
    failure = ProgramResult(ok=False, code='SELF_COLLISION', failed_stage='move_linear',
                            failed_index=13, failed_arm='left')
    evidence = RolloutEvidence(contacts=[dict(same_load=True, stable=True)], start_pose=(None, None, None))
    assert retreat_planner._eligible(plan, failure, evidence)
    plan.actions[13].duration_s = 1.
    assert not retreat_planner._eligible(plan, failure, evidence)
    plan.actions[13].duration_s = None
    failure.failed_index, failure.failed_arm = 14, 'right'
    assert not retreat_planner._eligible(plan, failure, evidence)
    failure.failed_index, failure.failed_arm = 13, 'left'
    evidence.contacts[0]['same_load'] = False
    assert not retreat_planner._eligible(plan, failure, evidence)
