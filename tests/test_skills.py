"""Task-level gates: real GL, Mink, loopback CLI and live contact dynamics."""
from concurrent.futures import ThreadPoolExecutor
from importlib import import_module
import json
import os
import subprocess
import sys
from time import perf_counter, sleep

import numpy as np
import pytest
from PIL import Image
from scipy.ndimage import label

from sim.perception import point_cloud, backproject
from tests.live import service


def cli(http, *args):
    p = subprocess.run([sys.executable, '-X', 'utf8', 'skills/piperx-rua/cli.py', *map(str, args)],
                       env=dict(os.environ, PIPERX_PORT=str(http.base_url.port)),
                       capture_output=True, encoding='utf8', timeout=40)
    assert p.returncode == 0, (p.stdout, p.stderr)
    assert 'object_mm' not in p.stdout and 'task_success' not in p.stdout
    return json.loads(p.stdout)


def legacy_grasp(http, route, *, brief=False, **payload):
    """Exercise legacy HTTP and archived receipts separately from the agent CLI."""
    result = http.post('/api/' + route, json=payload, timeout=40).raise_for_status().json()
    assert result['ok'], result
    assert 'object_mm' not in result and 'task_success' not in result
    if brief:
        assert route == 'tidy_item'
        return import_module('skills.piperx-rua.receipts').receipt('tidy-item', result)
    return result


def test_signed_fx_cloud():
    params = dict(K=[[-380, 0, 3.5], [0, 380, 2.5], [0, 0, 1]], T_world_cam=np.eye(4))
    depth = np.full((6, 8), .7)
    cloud = point_cloud(depth, params)
    assert cloud[1, 2, 0] > 0
    np.testing.assert_allclose(cloud[1, 2], backproject(depth, params, 2, 1)['xyz_mm'])


def centroid(mask):
    components, n = label(mask)
    assert n
    y, x = np.where(components == np.bincount(components.ravel())[1:].argmax()+1)
    return round(x.mean()), round(y.mean())


@pytest.mark.parametrize('mug', [False, True])
def test_visual_skill(tmp_path, mug):
    with service(tmp_path/'episodes') as (http, _):
        if mug:
            cli(http, 'reset', '--scene', 'gso_semantic_sorting')
        sleep(.4)
        frame = cli(http, 'observe', '--grid')
        with Image.open(frame['cameras']['head_overview']['rgb_path']) as im:
            r, g, b = np.asarray(im, int).transpose(2, 0, 1)
        target = centroid(((g-r > 25) & (b-r > 20) & (abs(g-b) < 27)) if mug else
                          ((r > 230) & (g < 130) & (b < 50)))
        dest = centroid((r > 175) & (r < 222) & (r-g > 41) & (g-b > 39) & (b > 70))
        print('RGB pixels', target, dest)
        arm = 'right' if mug else 'left'
        part = 'handle' if mug else 'body'
        args = ['--arm', arm, '--frame-id', frame['frame_id'], '--target', *target,
                '--part', part, '--strategy', 'auto' if mug else 'tilted']
        preview = cli(http, 'plan-grasp', *args)
        assert preview['steps'] == [] and preview['grasp']['part'] == part
        assert abs(preview['grasp']['rpy_deg'][1]) > 5
        np.testing.assert_allclose(cli(http, 'state')[arm]['xyz_mm'], frame[arm]['xyz_mm'], atol=.1)
        if mug:
            # One named request performs fresh RGB/D acquisition internally.
            result = legacy_grasp(http, 'pick_and_place', arm=arm, target='blue_mug',
                                  destination='storage_box', grasp_part='handle')
        else:
            result = legacy_grasp(http, 'pick_and_place', arm=arm, frame_id=frame['frame_id'],
                                  target_uv=target, destination_uv=dest, grasp_part=part, strategy='tilted')
        print('grasp / ms', result['grasp'], result['step_ms'], result['planning_ms'])
        assert result['grasp']['part'] == part and abs(result['grasp']['rpy_deg'][1]) > 5
        assert [s['stage'] for s in result['steps']] == ['set', 'move_arc', 'move_linear', 'close',
               'assert_grasp', 'move_arc', 'assert_grasp', 'open', 'return_home']
        jaw = result['steps'][3]['jaw_mm']
        assert (5 < jaw < 20) if mug else (32 < jaw < 46)
        gap = max(step['gap_ms'] for step in result['steps'])
        print('measured jaw mm / max dispatch gap ms', jaw, gap)
        assert gap < 50
        assert result['step_ms'] - result['planning_ms'] - sum(s['elapsed_ms'] for s in result['steps']) < 1000
        assert result['step_ms'] < 20000
        # Independent post-run oracle; no simulated poses used by the policy.
        state = http.get('/api/state').json()
        assert state['skill'] is None and not state['busy']
        np.testing.assert_allclose(state[arm]['xyz_mm'], frame[arm]['xyz_mm'], atol=1.)
        assert [o['id'] for o in state['objects'] if o['released_in_box']] == ['blue_mug' if mug else 'cube']
    episode = json.loads(next((tmp_path/'episodes').glob('*.json')).read_text(encoding='utf8'))
    assert episode['steps'][-1]['steps'] == result['steps']


def test_no_fallback_stale_and_invalid_sequence(tmp_path):
    with service(tmp_path/'episodes') as (http, _):
        wrong = http.post('/api/pick_and_place', json=dict(arm='left', target='blue_mug',
                                                           destination='storage_box')).json()
        assert wrong['code'] == 'NO_GRASP' and not wrong['steps']
        frame = cli(http, 'observe')
        req = dict(arm='left', frame_id=frame['frame_id'], target_uv=[255, 255],
                   destination_uv=[390, 260], grasp_part='handle')
        res = http.post('/api/pick_and_place', json=req).json()
        assert res['code'] == 'NO_GRASP' and not res['steps']
        cli(http, 'observe')
        assert http.post('/api/pick_and_place', json=req).json()['code'] == 'STALE_FRAME'
        seq = dict(arm='left', actions=[dict(type='gripper', action='close'),
                                       dict(type='move_linear', target_xyz_mm=[10, 120, 3])])
        bad = http.post('/api/execute_sequence', json=seq).json()
        assert bad['failed_index'] == 1 and not bad['steps']
        assert cli(http, 'state')['left']['jaw_mm'] > 99
        seq['actions'][1] = dict(type='gripper', action='set')
        assert http.post('/api/execute_sequence', json=seq).status_code == 422
        seq['actions'][1:] = [dict(type='assert_grasp'), dict(type='gripper', action='open')]
        empty = http.post('/api/execute_sequence', json=seq).json()
        assert empty['code'] == 'GRASP_FAILED' and empty['failed_index'] == 1
        assert cli(http, 'state')['left']['jaw_mm'] < 1
        ok = cli(http, 'sequence', '--arm', 'left', '--actions', '[{"type":"gripper","action":"open"}]')
        assert ok['steps'][0]['stage'] == 'open'


def test_sequence_estop(tmp_path):
    with service(tmp_path) as (http, _), ThreadPoolExecutor(max_workers=1) as pool:
        seq = dict(arm='left', actions=[dict(type='move_arc', target_xyz_mm=[0, -100, 100]),
                                        dict(type='gripper', action='close')])
        moving = pool.submit(http.post, '/api/execute_sequence', json=seq)
        deadline = perf_counter()+5
        while perf_counter() < deadline:
            state = http.get('/api/state').json()
            if state['trajectory'] and state['trajectory']['progress'] > .1:
                break
            sleep(.01)
        assert state['busy'] and state['skill']['stage'] == 'move_arc'
        assert http.post('/api/execute_sequence', json=seq).json()['code'] == 'BUSY'
        start = perf_counter()
        http.post('/api/estop', json={'active': True}).raise_for_status()
        result = moving.result(timeout=.1).json()
        stopped = http.get('/api/state').json()
        latency = perf_counter()-start
        print('skill stop ms', latency*1000)
        assert latency < .1 and stopped['estop'] and not stopped['busy'] and stopped['skill'] is None
        assert result['code'] == 'ESTOP_ACTIVE' and len(result['steps']) == 1
        assert stopped['left']['jaw_mm'] > 99
        assert http.post('/api/execute_sequence', json=seq).json()['code'] == 'ESTOP_ACTIVE'
