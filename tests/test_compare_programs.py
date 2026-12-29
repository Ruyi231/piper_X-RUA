"""Fixed measured test poses are fixtures, not an object policy in the SDK."""
import json
from threading import Event

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from shared.schemas import CompareProgramsRequest, ProgramRequest
from sim import motion_program
from tests.live import service
from tests.rua_trials import OfflineRobot
from tests.test_serial_program import grip, line
from tests.test_skills import cli


def move(arm, xyz, rpy=None, speed=.17):
    return dict(type='move_linear', arm=arm, target_xyz_mm=xyz, target_rpy_deg=rpy, max_speed_mps=speed)


def approach(xyz, pitch, gap, width):
    xyz = np.array(xyz)
    pre = xyz + Rotation.from_euler('y', pitch, degrees=True).apply([0, 0, 80])
    return [move('right', [115, -250, 190]), grip('left', 'set', opening_mm=gap),
            dict(type='move_arc', arm='left', target_xyz_mm=pre, target_rpy_deg=[0, pitch, 0], clearance_mm=25),
            move('left', xyz), grip('left', 'close', expected_width_mm=width), move('left', xyz+[0, 0, 140])]


def handover(pitch):
    center = np.array([-60, 0, 160])
    angle = [0, pitch, 7.68]
    axis = Rotation.from_euler('xyz', angle, degrees=True).apply([0, 0, 1])
    receive = center + [47.8, 5, 3.3]
    release = receive + [60, -200, -75]
    return approach([-105, 65, 30], 0, 86, 61) + [
        move('left', center), grip('right', 'set', opening_mm=34), move('right', receive+axis*115, angle),
        move('right', receive, speed=.1), grip('right', 'close', expected_width_mm=12, receive_from='left'),
        grip('left', 'open'), move('left', center+[-75, 0, 100]), move('right', receive+[50, -140, 15]),
        move('right', release), grip('right', 'open'), move('right', release+axis*85)]


def test_compare_mug_grips_and_airborne_transfer(monkeypatch):
    robot = OfflineRobot()
    try:
        robot.reset('gso_semantic_sorting')
        mj.mj_step(robot.model, robot._live, nstep=250)
        _, meta = robot.capture_observation(('head_overview', 'table_side'))
        fid = meta['frame_id']
        views = robot.skill_views(fid, program=True, moving_arms=('left',))
        original = robot.data
        # A visually admissible pinch blocked by an explicit minimum, a
        # later collision and a complete transfer. Width alone is advisory.
        actions = [approach([-59, 66, 28], 50, 44, 24), handover(45), handover(35)]
        actions[0][4]['min_opening_mm'] = 24
        req = CompareProgramsRequest(preflight='physics', frame_id=fid, programs=[dict(actions=a) for a in actions])
        def refresh():
            return robot.skill_views(fid, program=True)
        with monkeypatch.context() as guard:
            guard.setattr(robot, '_submit', lambda *a, **kw: pytest.fail('live motion during compare'))
            batch = motion_program.run(robot, req, Event(), views, preview=True, refresh=refresh)
        assert batch.ok and not batch.steps and batch.selected_arm is None
        failed, blocked, passed = batch.evaluations
        assert [r['index'] for r in batch.evaluations] == [0, 1, 2]
        assert failed['code'] == 'GRASP_FAILED' and failed['failed_stage'] == 'close' and failed['failed_index'] == 4
        assert failed['grasp']['visible_samples'] and not failed['contacts'][0]['stable']
        assert failed['contacts'][0]['outcome'] == 'minimum_reached'
        assert blocked['code'] == 'SELF_COLLISION' and blocked['failed_arm'] == 'right' and blocked['collision']
        assert passed['ok'] and passed['duration_s'] > 0
        assert passed['reused_prefix_steps'] == 8 and passed['similar_pickup_to'] == 1
        assert blocked['reused_prefix_steps'] == 1 and 'similar_pickup_to' not in blocked
        # An edit after release must reuse both contacts, not mutate the cached data.
        revised = handover(35)
        revised[-1] = move('right', [900, 0, 200])
        follow = CompareProgramsRequest(preflight='physics', frame_id=fid, programs=[dict(actions=revised)]*2)
        alternate = motion_program.run(robot, follow, Event(), views, preview=True, refresh=refresh)
        a, b = alternate.evaluations
        assert a['code'] == 'WORKSPACE_LIMIT' and a['reused_prefix_steps'] == 16
        assert a['contacts'] == passed['contacts'] and b['duplicate_of'] == 0
        assert robot._comparison_cache.matches(fid, robot.data)
        modified = robot.data
        modified.time += 10
        modified.qacc_warmstart[0] += 1e-5
        assert robot._comparison_cache.matches(fid, modified)
        modified.ctrl[0] += .0001
        assert not robot._comparison_cache.matches(fid, modified)
        assert [c['arm'] for c in passed['contacts']] == ['left', 'right']
        assert all(c['bilateral'] and c['stable'] for c in passed['contacts'])
        assert passed['contacts'][1]['same_load'] is True
        assert original.time == robot.data.time
        for field in ('qpos', 'qvel', 'ctrl'):
            np.testing.assert_array_equal(getattr(original, field), getattr(robot.data, field))
        # Caller explicitly chooses and dispatches one original plan, with the same frame.
        selected = ProgramRequest(frame_id=fid, **req.programs[passed['index']].model_dump())
        live = robot.skill_views(fid, program=True, moving_arm='left')
        result = motion_program.run(robot, selected, Event(), live, preview=False, refresh=refresh)
        assert result.ok and len(result.steps) == 17 and result.steps[10]['same_load'], result
        assert robot._comparison_cache is None
        mj.mj_step(robot.model, robot._live, nstep=500)
        assert [obj.id for obj in robot.state().objects if obj.released_in_box] == ['blue_mug']
    finally:
        robot.close()


def test_compare_api_two_masks_and_frame_lifetime(tmp_path):
    with service(tmp_path/'episodes') as (http, _):
        frame = cli(http, 'look')['frame_id']
        before = cli(http, 'state')
        candidates = [dict(arm=arm, actions=[grip(arm, 'set', opening_mm=70), line(arm, 100, 20),
                      grip(arm, 'close', expected_width_mm=40), line(arm, 100, 95)]) for arm in ('right', 'left')]
        comparison = cli(http, 'compare-programs', '--frame-id', frame, '--programs', json.dumps(candidates))
        assert comparison['preflight'] == 'geometry' and comparison['executed'] is False and not comparison['steps']
        assert comparison['evaluations'][1]['ok'] and comparison['evaluations'][1]['contacts'] == []
        # Physics diagnostics remain available only at the simulator's HTTP boundary.
        batch = http.post('/api/compare_programs', json=dict(frame_id=frame, programs=candidates,
                                                           preflight='physics'), timeout=60).raise_for_status().json()
        assert batch['ok'] and batch['preflight'] == 'physics' and not batch['steps']
        assert batch['evaluations'][1]['ok'] and batch['evaluations'][1]['contacts'][0]['stable']
        assert batch['evaluations'][1]['grasp']['excluded_arm_samples'] > 0
        after = cli(http, 'state')
        for arm in ('left', 'right'):
            np.testing.assert_allclose(before[arm]['xyz_mm'], after[arm]['xyz_mm'], atol=.1)
            assert after[arm]['jaw_mm'] == pytest.approx(before[arm]['jaw_mm'], abs=.01)
        body = dict(frame_id=frame, programs=candidates)
        assert http.post('/api/compare_programs', json=dict(body, programs=candidates*3)).status_code == 422
        assert cli(http, 'preview', '--frame-id', frame, '--arm', 'left', '--actions',
                   json.dumps(candidates[1]['actions']))['ok']
        cli(http, 'look')
        stale = http.post('/api/compare_programs', json=body).json()
        assert stale['code'] == 'STALE_FRAME' and not stale['evaluations']
        cli(http, 'estop')
        assert http.post('/api/compare_programs', json=body).json()['code'] == 'ESTOP_ACTIVE'
    episode = json.loads(next((tmp_path/'episodes').glob('*.json')).read_text(encoding='utf8'))
    assert any(s['action'] == 'compare_programs' and s['ok'] and not s['steps'] for s in episode['steps'])


def test_interrupted_or_changed_frame_discards_provisional_passes(monkeypatch):
    robot = OfflineRobot()
    try:
        _, meta = robot.capture_observation(('head_overview', 'table_side'))
        fid = meta['frame_id']
        views = robot.skill_views(fid, program=True)
        plans = [dict(actions=[line('left', 100, 145)]), dict(actions=[line('right', -200, 135)])]
        req = CompareProgramsRequest(frame_id=fid, programs=plans)
        stale = motion_program.run(robot, req, Event(), views, preview=True, refresh=lambda: None)
        assert stale.code == 'STALE_FRAME' and not stale.evaluations and not stale.steps
        assert robot._comparison_cache is None
        cancel = Event()
        original = motion_program._compile
        def interrupt(*args, **kwargs):
            assert not cancel.is_set()
            original(*args, **kwargs)
            cancel.set()
        monkeypatch.setattr(motion_program, '_compile', interrupt)
        stopped = motion_program.run(robot, req, cancel, views, preview=True, refresh=lambda: views)
        assert stopped.code == 'ESTOP_ACTIVE' and not stopped.evaluations and not stopped.steps
        assert robot.skill_progress is None
    finally:
        robot.close()
