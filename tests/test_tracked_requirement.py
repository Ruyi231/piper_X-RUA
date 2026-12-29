"""An Agent may require carry evidence at the current close, not a future plan."""
from pathlib import Path
from threading import Event

import numpy as np
import pytest
from PIL import Image
from pydantic import ValidationError

from shared.schemas import CompareProgramsRequest, ProgramRequest
from sim import motion_program
from tests.live import service
from tests.rua_trials import OfflineRobot
from tests.test_contact_roles import _lift, _place
from tests.test_segmented_program import segment
from tests.test_skills import centroid


def test_tracking_is_only_a_geometric_requirement_for_an_initial_close():
    close = dict(type='gripper', arm='left', action='close', require_tracked_payload=True)
    assert ProgramRequest(frame_id='f', actions=[close]).actions[0].require_tracked_payload
    for update in (dict(action='open'), dict(action='set', opening_mm=25), dict(receive_from='right'),
                   dict(require_tracked_payload=1), dict(require_tracked_payload='true')):
        with pytest.raises(ValidationError):
            ProgramRequest(frame_id='f', actions=[close | update])
    with pytest.raises(ValidationError):
        CompareProgramsRequest(frame_id='f', preflight='physics', programs=[dict(actions=[close])])


def test_requested_evidence_stops_before_approach_and_cannot_be_bypassed_by_prefix_reuse(monkeypatch):
    robot = OfflineRobot()
    try:
        frame, image = _place(robot, -33, -75, 20)
        arm, actions, _ = _lift(image)
        strict = [dict(a, require_tracked_payload=True) if a.get('action') == 'close' else a for a in actions]
        ordinary, required = dict(actions=actions), dict(actions=strict)
        fid = frame['frame_id']
        request = CompareProgramsRequest(frame_id=fid, programs=[ordinary, required, required])
        before = robot.data
        monkeypatch.setattr(robot, '_submit', lambda *a, **kw: pytest.fail('must never dispatch the prefix'))
        views = robot.skill_views(fid, program=True, moving_arms=(arm,))
        batch = motion_program.run(robot, request, Event(), views, preview=True,
                                   refresh=lambda: robot.verification_views(fid, views))
        assert batch.ok and not batch.steps
        normal, blocked, same = batch.evaluations
        assert normal['ok'] and normal['grasp']['payload']['mode'] == 'static'
        assert blocked['reused_prefix_steps'] == 3 and 'duplicate_of' not in blocked
        assert same['duplicate_of'] == 1 and not same['ok']
        for row in (blocked, same, segment(robot, frame, strict).model_dump()):
            assert not row['ok'] and row['code'] == 'PAYLOAD_UNVERIFIED'
            assert row['failure_phase'] == 'preflight' and row['failed_index'] == 3
            assert row['failed_stage'] == 'close' and row['failed_arm'] == arm
            assert row['obstruction'] == dict(part='payload', arm=arm, holding=False, reason='missing_pad_support')
            assert row['grasp']['payload']['pad_cells'][0] == 0 and not row.get('steps')
        np.testing.assert_array_equal(robot.data.ctrl, before.ctrl)
        assert robot.skill_views(fid, program=True) is not None
    finally:
        robot.close()


def test_sdk_directed_scan_then_tracked_segment_and_fresh_release(tmp_path, monkeypatch):
    """Real loopback SDK, no scene catalogue, score, or object coordinates."""
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'skills'/'piperx-rua'))
    import receipts
    import rua
    monkeypatch.setattr(receipts, 'DIRECTORY', tmp_path/'receipts')
    with service(tmp_path/'episodes') as (http, _):
        monkeypatch.setenv('PIPERX_PORT', str(http.base_url.port))
        uid = http.post('/api/recordings/start').raise_for_status().json()['id']
        photo = rua.call('look')
        with Image.open(photo['head_path']) as image:
            r, g, b = np.asarray(image, int).transpose(2, 0, 1)
        target = centroid((r > 230) & (g < 130) & (b < 50))
        focus = rua.inspect(photo['frame_id'], target, scan='always', arm='left', view_yaw_deg=60)
        assert focus['ok'] and focus['executed'] and focus['inspection']['view_yaw_deg'] == 60., focus
        assert focus['frame_id'] != photo['frame_id'] and focus['inspection']['baseline_mm'] >= 30
        geom = focus['geometry']
        assert not geom['low_evidence']
        xyz = np.mean([geom['min_mm'], geom['max_mm']], axis=0)
        xyz[2] = geom['support_mm']+geom['height_mm']/2

        def move(target):
            return rua.move_pose(target.tolist(), [0, 0, 0])

        acquire = rua.segment([dict(type='gripper', action='set', opening_mm=geom['span_mm'][1]+25.),
                               move(xyz+[0, 0, 65]), move(xyz), dict(type='gripper', action='close'),
                               move(xyz+[0, 0, 82])], arm='left')
        batch = rua.Batch(focus['frame_id'], [acquire])
        receipt = batch.compare()
        assert receipt['passed_indices'] == [0], receipt
        assert receipt['evaluations'][0]['payload']['mode'] == 'tracked'
        taken = batch.submit(0, authorized=True)
        assert taken['ok'] and taken['grip_state']['left'] == 'holding', taken
        new = rua.call('look')
        assert new['grip_state'] == taken['grip_state']
        place = np.array(taken['arm_finish']['left']['xyz_mm'])
        assert abs(place[2]-xyz[2]-82.) <= 3.
        place[2] = xyz[2]+3.
        give = rua.plan([move(place), dict(type='gripper', action='open'), move(place+[0, 0, 66])],
                        arm='left', finish='home')
        batch = rua.Batch(new['frame_id'], [give])
        receipt = batch.compare()
        assert receipt['passed_indices'] == [0], receipt
        released = batch.submit(0, authorized=True)
        assert released['ok'] and released['grip_state']['left'] == 'empty', released
        assert released['arm_finish']['left']['status'] == 'home_verified'
        assert http.post('/api/recordings/stop').json()['id'] == uid
        record = http.get('/api/recordings/'+uid).raise_for_status().json()
        assert record['status'] == 'ready' and not record['dropped']
        rechecked = [event for event in record['events'] if 'load_check' in event]
        assert [e['action'] for e in rechecked] == ['compare_programs', 'execute_program']
        for event in rechecked:
            check = event['load_check']
            assert check['wrist'] and check['matched'] and check['arm'] == 'left'
            clouds = [c for c in record['clouds'] if c['event'] == event['number']]
            depth, load = clouds[:2]
            assert '持物腕 · left_wrist' in depth['source']
            assert depth['t_ms'] == load['t_ms'] == check['t_ms']
            assert load['color'] == 'registration' and load['index'] == check['cloud']
            assert 0 < check['shown_matched'] <= check['matched_points']
            assert check['shown_matched'] <= load['count'] <= 12000
            assert np.linalg.norm(np.subtract(check['tcp_mm'], taken['arm_finish']['left']['xyz_mm'])) < 1.
        assert '松爪复核' in clouds[-1]['source'] and clouds[-1]['t_ms'] > load['t_ms']
