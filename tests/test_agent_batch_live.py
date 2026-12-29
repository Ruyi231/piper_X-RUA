"""A camera-only client writes two complete programs and chooses its own tilted grasp."""
import json
from pathlib import Path

import numpy as np
from PIL import Image
import pytest

from tests.live import service
from tests.test_skills import centroid


def test_agent_batch_pick_and_place_once(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'skills'/'piperx-rua'))
    import rua
    import receipts
    monkeypatch.setattr(receipts, 'DIRECTORY', tmp_path/'receipts')
    with service(tmp_path/'episodes') as (http, _):
        monkeypatch.setenv('PIPERX_PORT', str(http.base_url.port))
        sends = []
        transport = rua.cli.send

        def send(method, route, body=None, **kw):
            sends.append((route, json.loads(body) if body else None))
            return transport(method, route, body, **kw)

        monkeypatch.setattr(rua.cli, 'send', send)
        uid = http.post('/api/recordings/start').raise_for_status().json()['id']
        photo = rua.call('look')
        assert photo['ok'] and photo['motion_enabled']
        fid = photo['frame_id']
        with Image.open(photo['head_path']) as image:
            r, g, b = np.asarray(image, int).transpose(2, 0, 1)
        target = centroid((r > 230) & (g < 130) & (b < 50))
        u, v = centroid((r > 175) & (r < 222) & (r-g > 41) & (g-b > 39) & (b > 70))
        region = rua.inspect(fid, target)
        assert region['frame_id'] == fid and region['executed'] is False
        geometry = region['geometry']
        assert not geometry['low_evidence'] and 'grasp_suggestions' not in geometry
        pick = np.mean([geometry['max_mm'], geometry['min_mm']], axis=0)
        pick[2] = geometry['support_mm']+geometry['height_mm']/2
        floor = rua.call('pixel2world', '--cam', 'head_overview', '--frame-id', fid, '--u', u, '--v', v)
        assert floor['valid']
        rim = rua.call('measure', '--frame-id', fid, '--roi', u-54, v-65, u+54, v+65, '--stride', 1)
        drop = np.array(floor['xyz_mm'])
        drop[2] = max(drop[2]+geometry['height_mm']/2, rim['max_mm'][2]+15)

        def plan(pitch):
            def move(xyz):
                return rua.move_pose(xyz.tolist(), [0, pitch, 0])
            actions = [dict(type='gripper', action='set', opening_mm=geometry['span_mm'][1]+28),
                       move(pick+[0, 0, 65]), move(pick), dict(type='gripper', action='close'),
                       move(pick+[0, 0, 102]), move(drop+[0, 0, 90]), move(drop),
                       dict(type='gripper', action='open'), move(drop+[0, 0, 90])]
            return rua.plan(actions, arm='left', finish='home')

        batch = rua.Batch(fid, [plan(0), plan(9)])
        report = batch.compare()
        assert report['executed'] is False and report['passed_indices'] == [0, 1], report
        assert report['evaluations'][1]['runtime_checks'] == ['grasp']
        result = batch.submit(1, authorized=True)
        assert result['ok'] and result['last_stage'] == 'return_home', result
        assert result['arm_finish']['left']['status'] == 'home_verified'
        with pytest.raises(ValueError):
            batch.submit(0, authorized=True)
        assert [s[0] for s in sends] == ['look', 'analyze_region', 'pixel_to_3d', 'measure_geometry',
                                         'compare_programs', 'execute_program']
        assert sends[-1][1] == dict(frame_id=fid, **sends[-2][1]['programs'][1])
        # The operator checks a fresh image; task state is an independent test oracle only.
        after = rua.call('look')
        with Image.open(after['head_path']) as image:
            r, g, b = np.asarray(image, int).transpose(2, 0, 1)
        new_pixel = centroid((r > 230) & (g < 130) & (b < 50))
        assert np.linalg.norm(np.array(new_pixel)-[u, v]) < 32
        assert http.post('/api/recordings/stop').raise_for_status().json()['id'] == uid
        rec = http.get('/api/recordings/'+uid).raise_for_status().json()
        assert not rec['dropped'] and rec['status'] == 'ready'
        compare, execute = [e for e in rec['events'] if 'pickup_checks' in e]
        masks = compare['pickup_checks']
        assert [mask['candidates'] for mask in masks] == [[0], [1]]
        assert len({mask['cloud'] for mask in masks}) == 2
        tags = {c['index']: c['pickup_view'] for c in rec['clouds'] if c['color'] == 'pickup'}
        assert [tags[m['cloud']]['candidate'] for m in masks] == [0, 1]
        assert sum(c['count'] for c in rec['clouds'] if c['color'] == 'pickup') <= 9000
        assert execute['pickup_checks'][0]['candidates'] == [execute['submitted_candidate']] == [1]
        for row, mask in zip(compare['evaluations'], masks, strict=True):
            payload = row['grasp']['payload']
            assert mask['matched_points'] == payload['samples']
            assert mask['matched'] == (payload['mode'] == 'tracked')
        assert http.get('/api/state').json()['task_success']


def test_right_arm_push_retracts_then_returns_home_in_one_program(tmp_path, monkeypatch):
    """Regression for the recorded 52 mm local withdrawal, on an isolated station only."""
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'skills'/'piperx-rua'))
    import rua
    import receipts
    monkeypatch.setattr(receipts, 'DIRECTORY', tmp_path/'receipts')
    with service(tmp_path/'episodes') as (http, _):
        monkeypatch.setenv('PIPERX_PORT', str(http.base_url.port))
        assert rua.call('reset', '--scene', 'push_target')['ok']
        initial = rua.call('state')
        fid = rua.call('look')['frame_id']
        actions = [dict(type='gripper', action='set', opening_mm=1),
                   rua.move_pose([-64, -143, 95], [0, 0, 0]),
                   rua.move_pose([-64, -143, 16], [0, 0, 0]),
                   rua.move_guarded([-61.6, -70.48, 24.6], [-65, 32, 16], retract_mm=52,
                                    force_limit_n=8, max_speed_mps=.035, contact_radius_mm=44)]
        plan = rua.plan(actions, arm='right')
        before = rua.check_program(fid, plan)
        assert before['ok'] and not before['executed'], before
        preview = receipts.read(before['diagnostics_id'], 'preview')['result']
        assert [s['stage'] for s in preview][-2:] == ['move_guarded', 'return_home']
        batch = rua.Batch(fid, [plan])
        report = batch.compare()
        assert report['passed_indices'] == [0], report
        result = batch.submit(0, authorized=True)
        assert result['ok'] and result['contacts'][0]['released'], result
        assert set(result['arm_finish']) == {'right'}
        end = result['arm_finish']['right']
        assert end['status'] == 'home_verified' and result['last_stage'] == 'return_home'
        assert end['home_pos_err_mm'] <= 3 and end['home_rot_err_deg'] <= 2
        np.testing.assert_allclose(end['xyz_mm'], initial['right']['xyz_mm'], atol=3.)
        final = rua.call('state')
        np.testing.assert_allclose(final['right']['xyz_mm'], end['xyz_mm'], atol=1.)
        np.testing.assert_allclose(final['left']['xyz_mm'], initial['left']['xyz_mm'], atol=.1)
        steps = receipts.read(result['diagnostics_id'], 'steps')['result']
        assert [s['stage'] for s in steps] == ['set', 'move_pose', 'move_pose', 'move_guarded', 'return_home']
        print('right TCP after push:', end)
        assert http.get('/api/state').json()['task_success']
