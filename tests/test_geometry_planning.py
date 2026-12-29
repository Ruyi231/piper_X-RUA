"""Default RUA planning accepts sensor data, not simulator futures."""
from threading import Event

import mujoco as mj
import numpy as np
import pytest
from pydantic import ValidationError

from shared.schemas import CompareProgramsRequest, ProgramRequest
from sim import motion_program, perception
from sim.kinematics import Kinematics, ObservedWorld
from tests.rua_trials import OfflineRobot
from tests.test_serial_program import grip, line
from tests.test_retreat_planner import blocked_exit, revised_exit


def test_geometry_has_no_access_to_rollouts_or_sim_snapshot(monkeypatch):
    robot = OfflineRobot()
    try:
        _, meta = robot.capture_observation(('head_overview', 'table_side'))
        fid = meta['frame_id']
        views = robot.skill_views(fid, program=True, moving_arms=('left',))
        actions = [grip('left', 'set', opening_mm=70), line('left', 100, 20),
                   grip('left', 'close'), line('left', 100, 130)]
        request = CompareProgramsRequest(frame_id=fid, programs=[dict(actions=actions)])
        before = robot._live.qpos.copy()
        def forbidden(*args, **kwargs):
            pytest.fail('planning attempted access to simulator state, contacts or motion')
        for name in ('_snapshot', '_contact_body', 'state', '_submit', 'sweep_jaws'):
            monkeypatch.setattr(robot, name, forbidden)
        monkeypatch.setattr(mj, 'mj_step', forbidden)
        context = Kinematics(robot, views)
        assert context.model.nq == context.model.nu == 16
        assert not any(context.model.jnt_type == mj.mjtJoint.mjJNT_FREE)
        def compare():
            result = motion_program.run(robot, request, Event(), views, preview=True, refresh=lambda: views)
            assert result.ok and result.preflight == 'geometry' and not result.steps
            row, = result.evaluations
            assert row['ok'] and not row['contacts'] and row['runtime_checks'] == ['grasp'], row
            assert row['joint_travel_rad'] > 0 and row['min_joint_margin_deg'] >= 0
            return row
        original = compare()
        assert original['reused_prefix_steps'] == 0
        # A fully cached shorter candidate must still have accurate metrics.
        shorter = dict(actions=actions[:3])
        batch = CompareProgramsRequest(frame_id=fid, programs=[dict(actions=actions), shorter])
        def compare_many(req):
            return motion_program.run(robot, req, Event(), views, preview=True, refresh=lambda: views).evaluations
        _, reused = compare_many(batch)
        plain, = compare_many(CompareProgramsRequest(frame_id=fid, programs=[shorter]))
        assert reused['reused_prefix_steps'] == 3 and plain['reused_prefix_steps'] == 0
        for field in ('ok', 'grasp', 'duration_s', 'joint_travel_rad', 'min_joint_margin_deg', 'runtime_checks'):
            assert reused[field] == plain[field]
        np.testing.assert_array_equal(before, robot._live.qpos)
        # Oracle mutation with frozen RGB-D: the plan must NOT see this change.
        robot._live.joint('object').qpos[:3] = [.26, .33, .23]
        robot._live.joint('bin_joint').qpos[:3] = [0., .1, .05]
        assert original == compare()
        with pytest.raises(ValidationError):
            ProgramRequest(frame_id=fid, actions=actions, preflight='physics')
        with pytest.raises(perception.VisionError):
            ObservedWorld.from_views([(views[0][0], {})])
    finally:
        robot.close()


def test_observed_bin_blocks_mid_path_without_object_model():
    robot = OfflineRobot()
    try:
        _, meta = robot.capture_observation(('head_overview', 'table_side'))
        fid = meta['frame_id']
        views = robot.skill_views(fid, program=True)
        def offset(y):
            return dict(line('left', y, 27), target_xyz_mm=[54, y, 27])
        actions = [dict(line('left', 110, 120), target_xyz_mm=[54, 110, 120]), offset(110), offset(-100)]
        req = ProgramRequest(frame_id=fid, actions=actions)
        result = motion_program.run(robot, req, Event(), views, preview=False, refresh=lambda: views)
        assert result.code == 'OBSTACLE_COLLISION' and result.failed_index == 2 and not result.steps, result
        assert result.collision['kind'] == 'observed'
    finally:
        robot.close()


@pytest.mark.parametrize('explicit', [False, True])
def test_compare_explicit_routes_without_forecasting_contacts(monkeypatch, explicit):
    robot = OfflineRobot()
    try:
        robot.reset('gso_semantic_sorting')
        mj.mj_step(robot.model, robot._live, nstep=250)
        _, meta = robot.capture_observation(('head_overview', 'table_side'))
        fid = meta['frame_id']
        views = robot.skill_views(fid, program=True, moving_arms=('left',))
        actions = blocked_exit()
        if explicit:
            for action in actions[12:14]:
                action.update(type='move_pose', target_rpy_deg=[0, 0, 0])
        req = CompareProgramsRequest(frame_id=fid, programs=[dict(actions=actions), dict(actions=revised_exit(actions))])
        before = req.model_dump_json()
        monkeypatch.setattr(robot, '_submit', lambda *a, **kw: pytest.fail('comparison dispatched a command'))
        result = motion_program.run(robot, req, Event(), views, preview=True, refresh=lambda: views)
        row, revised = result.evaluations
        assert req.model_dump_json() == before and all('repair' not in r for r in result.evaluations)
        assert row['code'] == 'SELF_COLLISION' and row['failed_index'] == 13, row
        assert row['runtime_checks'] == ['grasp', 'transfer'] and row['contacts'] == []
        assert revised['ok'] and not revised['contacts'] and not result.steps
        assert revised['runtime_checks'] == row['runtime_checks'] and revised['reused_prefix_steps'] == 13
        assert row['failed_stage'] == actions[13]['type'] and not row['ok']
        if explicit:
            assert list(req.programs[1].actions[13].waypoints[-1].rpy_deg) == actions[13]['target_rpy_deg']
        assert robot._comparison_cache is None
    finally:
        robot.close()


def test_allowed_pad_contact_does_not_follow_the_arm():
    from copy import copy
    from sim.kinematics import robot_model
    model, _ = robot_model()
    d = mj.MjData(model)
    robot = OfflineRobot()
    try:
        d.qpos[:] = robot.sample_joints().positions
    finally:
        robot.close()
    mj.mj_fwdPosition(model, d)
    origin = d.site('left_tcp').xpos.copy()
    axes = d.site('left_tcp').xmat.reshape(3, 3).copy()
    # Two obstacles at identical jaw-relative positions 50 mm apart.
    point = origin + axes[:, 1]*.051
    shift = axes[:, 0]*.05
    world = ObservedWorld(np.array([point, point+shift])*1000)
    guard = world.guard(model, 'left', (origin, axes, np.array([.015, .053, .025])))
    assert guard(d) is None
    moved = copy(d)
    for name in ('left_pad1', 'left_pad2'):
        moved.geom(name).xpos[:] += shift
    assert guard(moved).code == 'OBSTACLE_COLLISION'


def test_registration_refresh_renders_only_live_images_and_detects_change(monkeypatch):
    from sim.frame_guard import validate_program
    robot = OfflineRobot()
    try:
        _, meta = robot.capture_observation(('head_overview', 'table_side'))
        fid = meta['frame_id']
        reference = robot.skill_views(fid, program=True)
        calls = []
        capture = perception.capture

        def record(gl, data, name, **kwargs):
            calls.append((name, kwargs.get('depth', False)))
            return capture(gl, data, name, **kwargs)

        monkeypatch.setattr(perception, 'capture', record)
        fresh = robot.verification_views(fid, reference)
        validate_program(fresh)
        assert calls == [('head_overview', True), ('table_side', True), ('head_overview', False)]
        assert all(fresh[i] is reference[i] for i in (2, 3, 5))
        assert all(fresh[i] is not reference[i] for i in (0, 1, 4))
        assert 'robot_depth_m' not in fresh[0][1]
        robot._live.joint('object').qpos[0] -= .1
        with pytest.raises(perception.VisionError) as stale:
            validate_program(robot.verification_views(fid, reference))
        assert stale.value.code == 'STALE_FRAME'
        robot.consume_frame(fid)
        assert robot.verification_views(fid, reference) is None
    finally:
        robot.close()
