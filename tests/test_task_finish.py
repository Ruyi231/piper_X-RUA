"""Finish is part of the prechecked task, never an unconditional finally-block."""
from threading import Event

import numpy as np
import pytest

from shared.feedback import JawReading
from shared.rua_input import _task_end
from shared.schemas import ProgramRequest, ProgramResult, TidyRequest
from sim import motion_program
from sim.task_finish import expand
from tests.rua_trials import OfflineRobot
from tests.test_serial_program import grip


def test_only_a_complete_task_implies_home():
    task = dict(arm='left', actions=[grip('left', 'close')])
    _task_end(task)
    assert 'finish' not in task
    task['actions'].extend([grip('right', 'close', receive_from='left'), grip('left', 'open')])
    _task_end(task)
    assert 'finish' not in task
    task['actions'].append(grip('right', 'open'))
    _task_end(task)
    assert task['finish'] == 'home'
    assert [a.arm for a in expand(ProgramRequest(frame_id='x', **task)).actions[-2:]] == ['right', 'left']
    task['finish'] = 'hold'
    with pytest.raises(ValueError, match='hold_reason'):
        _task_end(task)
    _task_end(task, 'continuation')
    assert len(expand(ProgramRequest(frame_id='x', **task)).actions) == 4
    assert TidyRequest(frame_id='x', target_uv=[11, 10], destination_uv=[20, 40], return_home=False).end_policy == 'retreat'


def test_an_intermediate_exit_does_not_cancel_another_arms_home():
    task = dict(actions=[dict(arm='left', type='return_home'),
                         grip('right', 'close'), grip('right', 'open')])
    _task_end(task)
    assert task['finish'] == 'home'
    steps = expand(ProgramRequest(frame_id='f', **task)).actions
    assert [a.arm for a in steps if a.type == 'return_home'] == ['left', 'right']


def test_policy_comparison_and_one_authorized_arm_only():
    from shared.schemas import CompareProgramsRequest
    robot = OfflineRobot()
    try:
        _, frame = robot.capture_observation()
        fid = frame['frame_id']
        views = robot.skill_views(fid, program=True)
        initial = robot.data
        core = [dict(type='move_linear', target_xyz_mm=[-20, 115, 150])]
        plans = [dict(arm='left', actions=core, finish=mode) for mode in ('hold', 'home', 'standby', 'retreat')]
        batch = CompareProgramsRequest(frame_id=fid, programs=plans)
        def run(req, preview):
            return motion_program.run(robot, req, Event(), views, preview=preview, refresh=lambda: views)
        rows = run(batch, True).evaluations
        assert all(row['ok'] and 'duplicate_of' not in row for row in rows), rows
        assert all(row['duration_s'] > rows[0]['duration_s'] for row in rows[1:])
        np.testing.assert_array_equal(robot.data.qpos, initial.qpos)
        for plan in plans:
            out = run(ProgramRequest(frame_id=fid, **plan), True)
            assert out.ok and {step['arm'] for step in out.preview} == {'left'}
            assert out.arm_finish is None
            end = out.preview[-1]['path'][-1]['xyz_mm']
            if plan['finish'] == 'retreat':
                assert end[2] == pytest.approx(240, abs=1)
            if plan['finish'] == 'standby':
                assert end[1] > 200 and end[2] > 160
        result = run(ProgramRequest(frame_id=fid, **plans[1]), False)
        assert result.ok and result.steps[-1]['stage'] == 'return_home'
        assert set(result.arm_finish) == {'left'}
        assert result.arm_finish['left']['status'] == 'home_verified'
        for arm in ('left', 'right'):
            np.testing.assert_allclose(getattr(robot.state(), arm).xyz_mm, frame[arm]['xyz_mm'], atol=1)
    finally:
        robot.close()


@pytest.mark.parametrize('fault, code', [('position', 'TRACKING_ERROR'), ('rotation', 'TRACKING_ERROR'),
                                        ('invalid', 'SENSOR_ERROR')])
def test_fault_after_servo_ok_cannot_confirm_home(monkeypatch, fault, code):
    robot = OfflineRobot()
    try:
        _, frame = robot.capture_observation()
        fid = frame['frame_id']
        views = robot.skill_views(fid, program=True)
        plan = ProgramRequest(frame_id=fid, arm='right', finish='home',
                              actions=[dict(type='move_linear', target_xyz_mm=[-105, -235, 150])])
        original = robot.sample_joints
        calls = []

        def sample():
            reading = original()
            calls.append(reading)
            if len(calls) > 1:  # Only corrupt final feedback; never the live robot or IK inputs.
                from sim.ik_solver import arm_slice
                joints = reading.positions[arm_slice(robot.model, 'right')]
                if fault == 'invalid':
                    joints[0] = np.nan
                else:
                    joints[0 if fault == 'position' else -1] += .12
            return reading

        monkeypatch.setattr(robot, 'sample_joints', sample)
        result = motion_program.run(robot, plan, Event(), views, preview=False, refresh=lambda: views)
        assert not result.ok and result.code == code and result.failed_stage == 'verify_finish', result
        assert result.failed_arm == 'right' and result.failure_phase == 'execution'
        assert len(calls) == 2 and [s['stage'] for s in result.steps] == ['move_linear', 'return_home']
        assert result.steps[-1]['code'] == 'OK' and result.arm_finish['right']['status'] != 'home_verified'
        if fault == 'rotation':
            assert result.rot_err_deg > 2 and result.pos_err_mm < 3
    finally:
        robot.close()


def test_unconfirmed_release_does_not_move():
    class Driver:
        def read_jaw(self, arm):
            return JawReading(39., False, (0., 1.))
    result = motion_program._execute(Driver(), None, [motion_program.Stage('left', 'return_home', None, None)],
                                     Event(), ProgramResult())
    assert result.code == 'RELEASE_FAILED' and not result.steps


def test_alternate_parking_before_downgrading_grasp(monkeypatch):
    """Both yields are reachable alone, only the second clears the transfer."""
    from sim import skill_executor
    from tests.test_skills import centroid

    robot = OfflineRobot()
    try:
        robot.reset('gso_semantic_sorting')
        for _ in range(300):
            robot._tick()
        images, frame = robot.capture_observation(('head_overview',))
        r, g, b = images['head_overview'][0].astype(int).transpose(2, 0, 1)
        target = centroid((r > 215) & (g > 200) & (b < 105))
        dest = centroid((r > 175) & (r < 222) & (r-g > 41) & (g-b > 39) & (b > 70))
        req = TidyRequest(frame_id=frame['frame_id'], target_uv=target, destination_uv=dest)
        views = robot.skill_views(req.frame_id)
        q0 = robot.data.qpos.copy()
        monkeypatch.setattr(skill_executor, 'standby_candidates', lambda *a, **kw: iter([
            [50, -315, 200], [115, -250, 190]]))
        stages, result = skill_executor._plan_once(robot, req, Event(), views)
        assert result.ok and [stages[0].name, stages[-1].name] == ['park', 'restore']
        assert abs(result.grasp['rpy_deg'][1]) < 1.
        np.testing.assert_array_equal(robot.data.qpos, q0)
    finally:
        robot.close()
