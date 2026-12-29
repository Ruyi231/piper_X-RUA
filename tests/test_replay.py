"""Isolated live RUA recording. This test client, not the service, picks the waypoints."""
from io import BytesIO
import json
import time

import numpy as np
from PIL import Image

from tests.live import service
from tests.test_skills import centroid


def run_example(http):
    def post(operation, **body):
        result = http.post('/api/'+operation, json=body, timeout=60).raise_for_status().json()
        assert result['ok'], result
        return result

    uid = post('recordings/start')['id']
    frame = http.get('/api/look', timeout=30).raise_for_status().json()
    fid = frame['frame_id']
    with Image.open(frame['head_path']) as image:
        r, g, b = np.asarray(image, int).transpose(2, 0, 1)
    x, y = centroid((r > 230) & (g < 130) & (b < 50))
    u, v = centroid((r > 175) & (r < 222) & (r-g > 41) & (g-b > 39) & (b > 70))
    lens = dict(frame_id=fid, cam_id='head_overview')
    roi = post('get_pointcloud', **lens, roi=[[x-12, y-12], [x+12, y+12]], stride=1)
    floor = post('pixel_to_3d', **lens, u=u, v=v)
    rim = post('measure_geometry', **lens, roi=[[u-54, v-65], [u+54, v+65]], stride=1)
    region = post('analyze_region', frame_id=fid, target_uv=[x, y], scan='off')
    geometry = region['geometry']
    pick = np.mean([geometry['max_mm'], geometry['min_mm']], axis=0)
    pick[2] = geometry['support_mm']+geometry['height_mm']/2
    drop = np.array(floor['xyz_mm'])
    drop[2] = max(drop[2]+geometry['height_mm']/2, rim['max_mm'][2]+15)

    def pose(xyz):
        return dict(type='move_pose', target_xyz_mm=xyz.tolist(), target_rpy_deg=[0, 0, 0])

    def option(lift, target):
        actions = [dict(type='gripper', action='set', opening_mm=geometry['span_mm'][1]+28),
                   pose(pick+[0, 0, 65]), pose(pick), dict(type='gripper', action='close'),
                   pose(pick+[0, 0, lift]), pose(drop+[0, 0, lift-12]), pose(target),
                   dict(type='gripper', action='open'), pose(drop+[0, 0, 90])]
        return dict(arm='left', finish='home', actions=actions)

    low = drop.copy()
    low[2] = floor['xyz_mm'][2]+geometry['height_mm']/2
    plans = [option(102, low), option(102, drop), option(137, drop)]
    checked = post('compare_programs', frame_id=fid, programs=plans)
    rejected, selected, other = checked['evaluations']
    assert not rejected['ok'] and rejected['code'] == 'OBSTACLE_COLLISION', rejected
    assert selected['ok'] and other['ok'] and selected['reused_prefix_steps'] >= 5
    result = post('execute_program', frame_id=fid, **plans[1])
    assert result['arm_finish']['left']['status'] == 'home_verified'
    final = http.get('/api/look').json()
    assert final['frame_id'] != fid
    assert post('recordings/stop')['id'] == uid
    assert http.get('/api/state').json()['task_success']  # test oracle only
    return uid, frame, roi, plans


def test_rgbd_and_candidate_paths_are_distinct_from_actual_telemetry(tmp_path):
    with service(tmp_path/'episodes') as (http, _):
        uid, frame, roi, plans = run_example(http)
        base = '/api/recordings/'+uid
        record = http.get(base).raise_for_status().json()
        assert record['status'] == 'ready' and not record['dropped'], record['error']
        assert frame['frame_id'] not in json.dumps(record) and str(tmp_path) not in json.dumps(record)
        assert all(len(series) > 10 for series in record['cameras'].values())
        events = record['events']
        assert [r['action'] for r in events] == ['look', 'get_pointcloud', 'pixel_to_3d', 'measure_geometry',
                                                'analyze_region', 'compare_programs', 'execute_program', 'look']
        assert [r['executed'] for r in events] == [False]*6 + [True, False]
        assert all(0 <= r['t_ms'] <= r['end_ms'] <= record['duration_ms'] for r in events)
        assert events[0]['snapshots'] == ['head_overview', 'table_side']
        png = http.get(base+'/observations/0/head_overview').raise_for_status().content
        with Image.open(BytesIO(png)) as saved, Image.open(frame['head_path']) as original:
            np.testing.assert_array_equal(saved, original)
        assert events[2]['xyz_mm'] and events[3]['valid_count'] > 30
        assert events[4]['geometry']['height_mm'] > 20 and 'points_mm' not in events[4]['geometry']
        comparison, execution = events[5:7]
        assert comparison['passed_indices'] == [1, 2] and comparison['collision']['xyz_mm']
        assert comparison['observation'] == execution['observation'] == 0
        assert comparison['request']['programs'][1] == execution['request']
        assert comparison['submissions'] == [dict(candidate=1, event=6)]
        for checked in [comparison['evaluations'][1], execution]:
            surface = checked['grasp']['payload']
            assert surface['mode'] == 'tracked' and min(surface['pad_cells']) >= 3 and 'reason' not in surface
        for event, ids in ((comparison, [0, 1, 2]), (execution, [1])):
            check, = event['pickup_checks']
            assert check['candidates'] == ids and check['stage'] == 3 and check['arm'] == 'left'
            response = event if event is execution else event['evaluations'][0]
            assert check['matched'] and check['matched_points'] == response['grasp']['payload']['samples']
            masks = [c for c in record['clouds'] if c['event'] == event['number']]
            raw, mask = masks[:2]
            assert raw['t_ms'] == mask['t_ms'] == check['t_ms']
            assert mask['index'] == check['cloud'] and mask['color'] == 'pickup'
            assert mask['pickup_view']['candidate'] == ids[0]
            assert 0 < check['shown_matched'] <= mask['count'] <= 3000
        assert execution['submitted_candidate'] == 1 and execution['compared_event'] == 5
        assert {p['candidate'] for p in execution['paths']} == {1}
        paths = {(p['candidate'], p['kind']): p for p in comparison['paths']}
        assert len(paths) == 6 and paths[0, 'preview']['ok'] is False
        assert paths[1, 'preview']['ok'] and paths[2, 'preview']['ok']
        assert paths[1, 'preview']['xyz_mm'] != paths[2, 'preview']['xyz_mm']
        assert len(paths[1, 'preview']['xyz_mm']) > 100 > len(paths[1, 'request']['xyz_mm'])
        np.testing.assert_allclose(paths[1, 'request']['xyz_mm'][4], plans[1]['actions'][5]['target_xyz_mm'])
        assert execution['steps'][-1]['stage'] == 'return_home'
        assert execution['steps'][3]['contact']['bilateral']
        assert len(execution['paths']) == 2 and execution['arm_finish']['left']['status'] == 'home_verified'
        measured = [s for s in record['samples'] if execution['t_ms'] < s['t_ms'] < execution['end_ms']]
        assert len(measured) > 20 and min(s['left']['jaw_mm'] for s in measured) < 50
        assert any(s['left']['bilateral'] and min(s['left']['pad_normal_n']) > 0 for s in measured)
        assert max(s['left']['xyz_mm'][1] for s in measured) - min(s['left']['xyz_mm'][1] for s in measured) > 160
        assert len(record['clouds']) >= 6 and any('松爪' in c['source'] for c in record['clouds'])
        first = record['clouds'][0]
        assert first['event'] == 1 and first['count'] == roi['count']
        assert first['color'] == 'rgb' and {'height', 'mixed'} <= {c['color'] for c in record['clouds']}
        points = http.get(base+'/clouds/0').raise_for_status().json()['points']
        assert len(points[0]) == 6
        np.testing.assert_allclose(np.asarray(points)[:, :3], roi['xyz_mm'], atol=.006)
        with Image.open(BytesIO(png)) as saved:
            np.testing.assert_array_equal(points[0][3:], saved.getpixel(tuple(roi['uv'][0])))
        ply = http.get(base+'/points/0').raise_for_status().text
        assert 'element vertex '+str(len(points)) in ply and 'comment units mm' in ply
        assert len(ply.split('end_header\n')[1].splitlines()) == len(points)
        for path in ('/observations/0/left_wrist', '/clouds/-1', '/points/9999'):
            assert http.get(base+path).status_code == 404
    assert len(list((tmp_path/'episodes').glob('*.json'))) == 1


def test_capture_reports_wrist_reconnaissance_and_curved_fk_without_granting_motion(tmp_path):
    with service(tmp_path/'episodes') as (http, _):
        assert http.post('/api/reset', json=dict(scene='gso_semantic_sorting'), timeout=30).json()['ok']
        time.sleep(1.)  # let the free bodies settle before freezing a reference image
        shot = http.get('/api/look', timeout=30).json()
        uid = http.post('/api/recordings/start').json()['id']
        # Recording starts AFTER exposure. It cannot replace that frame or
        # claim that a round trip was only non-moving geometry analysis.
        report = http.post('/api/analyze_region', timeout=60, json=dict(
            frame_id=shot['frame_id'], target_uv=[279, 196], scan='always', arm='left')).json()
        assert report['ok'] and len(report['steps']) == 3, report
        state = http.get('/api/state').json()
        target = list(state['left']['xyz_mm'])
        target[0] -= 48  # include lateral travel; vertical moves intentionally skip the arch
        target[2] += 28
        check = dict(arm='left', waypoints=[dict(xyz_mm=target)])
        assert http.post('/api/check_reachability', json=check).json()['ok']
        response = http.post('/api/move_arc', json=dict(
            arm='left', target_xyz_mm=target, clearance_mm=30), timeout=20).json()
        assert response['ok'], response
        assert http.post('/api/recordings/stop').json()['id'] == uid
        history = http.get('/api/recordings/'+uid).raise_for_status().json()
        assert not history['dropped'] and history['status'] == 'ready'
        scan, check, arc = history['events']
        assert scan['executed'] and scan['inspection']['baseline_mm'] >= 30
        assert sum('近拍' in c['source'] for c in history['clouds']) == 2
        scans = [frame for frame in history['clouds'] if 'inspection_view' in frame]
        assert len(scans) == len(scan['inspection']['views']) == 4
        for i, frame in enumerate(scans):
            assert frame['event'] == scan['number'] and scan['t_ms'] <= frame['t_ms'] <= scan['end_ms']
            meta = frame['inspection_view']
            recorded = scan['inspection']['views'][i]
            assert meta['ordinal'] == i and meta['camera'] == recorded['camera']
            assert (meta['width'], meta['height']) == (640, 480)
            assert np.asarray(meta['K']).shape == (3, 3)
            matrix = np.asarray(meta['T_world_cam'])
            np.testing.assert_allclose(matrix[:3, 3]*1000, recorded['origin_mm'], atol=.0051)
            np.testing.assert_allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-5)
            assert 'frame_id' not in meta
        assert not check['executed'] and arc['executed']
        request, preview = arc['paths']
        assert request['kind'] == 'request' and preview['kind'] == 'preview'
        assert len(request['xyz_mm']) == 2 < len(preview['xyz_mm'])
        assert max(p[2] for p in preview['xyz_mm']) > target[2]+20
        assert abs(history['samples'][-1]['left']['xyz_mm'][2]-target[2]) < 4


def test_missing_scan_depth_never_renumbers_later_views(tmp_path):
    from types import SimpleNamespace
    from backend import replay_data
    take = SimpleNamespace(events={123: dict(number=1)}, clouds=[], folder=tmp_path, bytes=0)
    # The first wrist cloud has no valid rays. The second retains the
    # capture counter, not its position in the filtered list of files.
    params = dict(T_world_cam=np.eye(4).tolist(), K=[[25, 0, 5], [0, 25, 5], [0, 0, 1]],
                  frame_id='must-not-leak', rgb_path='never-export')
    for index, z in [(2, np.nan), (3, .1)]:
        replay_data.depth(take, 123, 10*index, 'renamed', [(np.full((10, 10), z), params)],
                          inspection=(index, 'left_wrist'))
    row, = take.clouds
    assert (row['index'], row['t_ms']) == (0, 30)
    assert row['inspection_view'] == dict(ordinal=3, camera='left_wrist', width=10, height=10,
                                          K=params['K'], T_world_cam=params['T_world_cam'])
    assert json.loads((tmp_path/'cloud-0.json').read_bytes())['inspection_view'] == row['inspection_view']


def test_passive_holder_uses_same_exposure_mask_and_never_borrows_scene_colour(tmp_path):
    from types import SimpleNamespace
    from backend import replay_data
    # Unique row at 200 mm; the second row coincides with a robot return.
    arm_depth = np.zeros((10, 10))
    arm_depth[5] = .2
    wrist = np.full_like(arm_depth, .2)
    eye = np.eye(4)
    k = np.array([[100., 0, 5], [0., 100., 5], [0., 0., 1.]])
    params = dict(K=k, T_world_cam=eye, robot_depth_m=arm_depth,
                  frame_id='secret', rgb_path='local', arm_depth_m=arm_depth*0)
    fixed = dict(K=k, T_world_cam=eye)
    take = SimpleNamespace(events={1: dict(number=0)}, clouds=[], folder=tmp_path, bytes=0)
    for arm in ('left', 'right'):
        head = dict(fixed, holder_view=(arm, (wrist, params)))
        stack = [(np.full_like(wrist, .3), head), (np.full_like(wrist, .4), fixed),
                 (np.full((*wrist.shape, 3), 200, np.uint8), fixed)]
        replay_data.depth(take, 1, 50, 'sample', stack)
        row = take.clouds[-1]
        assert row['source'] == 'sample + 持物腕 · '+arm+'_wrist'
        assert row['count'] == 10 and row['color'] == 'mixed'
        assert 'inspection_view' not in row and 'secret' not in str(row) and 'local' not in str(row)
        data = json.loads((tmp_path/f"cloud-{row['index']}.json").read_bytes())
        actual = np.asarray(data['points'])
        np.testing.assert_allclose(actual[-2:, :3], [[-10., -10., 200.], [0., -10., 200.]])
        assert (actual[-2:, 3:] != 200).all() and (actual[:4, 3:] == 200).all()
    arm_depth[:] = .2
    replay_data.depth(take, 1, 51, 'sample', stack)
    assert take.clouds[-1]['source'] == 'sample' and take.clouds[-1]['count'] == 8
    np.testing.assert_allclose(wrist, .2)


def test_submission_links_require_an_exact_unique_same_frame_match():
    from types import SimpleNamespace
    from backend import replay_data
    take = SimpleNamespace(ms=lambda t: t, events={}, exposure=('old', 1, {}), comparison=None)
    def begin(action, frame_id, **kwargs):
        key = len(take.events)
        replay_data.begin(take, key, action, dict(frame_id=frame_id, **kwargs), {})
        return take.events[key]

    inspect = begin('analyze_region', 'old')
    replay_data.complete(take, 0, 1, 'analyze_region', dict(ok=True, code='OK', inspection={'frame_id': 'new'}))
    assert 'frame_id' not in inspect['inspection']
    a, b = ({'actions': [dict(type='gripper', action=action)]} for action in ['open', 'close'])
    comparison = begin('compare_programs', 'new', programs=[a, b])
    assert comparison['observation'] == 1
    assert 'submitted_candidate' not in begin('execute_program', 'old', **a)
    assert 'submitted_candidate' not in begin('execute_program', 'new', **b, arm='right')
    assert begin('execute_program', 'new', **a)['submitted_candidate'] == 0
    repeated = begin('compare_programs', 'new', programs=[a, a])
    assert 'submitted_candidate' not in begin('execute_program', 'new', **a)
    assert 'submissions' not in repeated
