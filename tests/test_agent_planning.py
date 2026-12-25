"""Agent-defined geometry, reusable observations and serial programs."""
import json

import numpy as np
from sim import perception
from tests.live import service
from tests.test_skills import cli


def test_speck_needs_independent_free_space():
    cam = dict(K=[[100, 0, 2], [0, 100, 2], [0, 0, 1]], T_world_cam=np.eye(4))
    a = np.ones((5,5))
    a[2,2] = .9
    b = np.ones_like(a)
    views = [(a,cam), (b,cam)]
    assert perception._depth_speck(views, 12, np.array([0,0,900]))
    b[2,2] = .9
    assert not perception._depth_speck(views, 12, np.array([0,0,900]))
    b[2,2] = 1
    a[2,3] = .9
    assert not perception._depth_speck(views, 12, np.array([0,0,900]))


def test_batch_feedback_and_reusable_frame(tmp_path):
    with service(tmp_path/'episodes') as (http, _):
        frame = cli(http, 'look')['frame_id']
        pose = dict(xyz_mm=[0,100,20], rpy_deg=[0,0,0], opening_mm=70, expected_width_mm=40)
        candidates = [dict(pose, opening_mm=40), dict(pose, xyz_mm=[0,118,20]), pose]
        args = ['--arm', 'left', '--frame-id', frame]
        result = cli(http, 'evaluate-grasps', *args, '--candidates', json.dumps(candidates))
        assert cli(http, 'diagnostics', result['diagnostics_id'], '--section', 'evaluations')['result'] == result['evaluations']
        first, second, third = result['evaluations']
        assert not result['steps'] and first['obstruction']['minimum_opening_mm'] == 42
        assert second['obstruction']['part'] == 'pad' and second['obstruction']['samples'] > 1
        assert len(second['obstruction']['tcp_bounds_mm']) == 2
        assert third['ok'] and third['index'] == 2
        again = cli(http, 'evaluate-grasp', *args, '--xyz', 0,100,20,'--rpy',0,0,0,'--opening',70,'--width',40)
        assert again['ok'] and not again['steps']
        body = dict(arm='left', frame_id=frame, candidates=[pose]*33)
        assert http.post('/api/evaluate_grasps', json=body).status_code == 422
        cli(http, 'look')
        assert http.post('/api/evaluate_grasps', json=dict(body,candidates=[pose])).json()['code'] == 'STALE_FRAME'


def test_explicit_inspection_rotates_reference_and_reuses_evidence(tmp_path):
    with service(tmp_path/'episodes') as (http, _):
        frame = cli(http, 'look')['frame_id']
        pose = dict(xyz_mm=[0,100,20], rpy_deg=[0,0,0], opening_mm=70, expected_width_mm=40)
        args = ['--arm', 'left', '--candidates', json.dumps([pose])]
        before = cli(http, 'evaluate-grasps', '--frame-id', frame, *args)
        result = cli(http, 'inspect-grasps', '--frame-id', frame, '--target', 253,255, *args)
        assert [s['stage'] for s in result['steps']] == ['inspect','inspect','scan_return']
        new = result['inspection']['frame_id']
        assert new != frame and result['evaluations'][0]['ok']
        body = dict(frame_id=frame, arm='left', candidates=[pose])
        assert http.post('/api/evaluate_grasps', json=body).json()['code'] == 'STALE_FRAME'
        repeat = http.post('/api/inspect_grasps', json=dict(body, frame_id=new, target_uv=[253,255])).json()
        assert repeat['code'] == 'STALE_FRAME' and not repeat['steps']
        again = cli(http, 'evaluate-grasps', '--frame-id', new, *args)
        assert again['evaluations'][0]['grasp']['visible_samples'] > before['evaluations'][0]['grasp']['visible_samples']
