"""One RGB observation, one HTTP action per object, no hidden state in the policy."""
from concurrent.futures import ThreadPoolExecutor
import json
from time import perf_counter, sleep

import numpy as np
from PIL import Image

from tests.live import service
from tests.test_skills import centroid, cli, legacy_grasp


def pixels(frame, item):
    # Stand-in for an agent clicking visible surfaces. Only the test, not the
    # skill, knows these colours. Offset the second drop away from the mug.
    with Image.open(frame['cameras']['head_overview']['rgb_path']) as im:
        r, g, b = np.asarray(im, int).transpose(2, 0, 1)
    floor = (r > 175) & (r < 222) & (r-g > 41) & (g-b > 39) & (b > 70)
    dest = centroid(floor)
    if item == 'blue_mug':
        target = centroid((g-r > 25) & (b-r > 20) & (abs(g-b) < 27))
    elif item == 'cocoa':
        target = centroid((r > 215) & (g > 200) & (b < 105))
        dest = (dest[0]-6, dest[1]-14)
        assert floor[dest[1], dest[0]]
    else:
        target = centroid((r > 230) & (g < 130) & (b < 50))
    return target, dest


def test_tidy_two_items_one_request_each(tmp_path):
    with service(tmp_path/'episodes') as (http, _):
        cli(http, 'reset', '--scene', 'gso_semantic_sorting')
        sleep(.4)
        for item, part, arm in [('blue_mug', 'handle', 'right'), ('cocoa', 'body', 'left')]:
            frame = cli(http, 'observe', '--grid')
            target, dest = pixels(frame, item)
            result = legacy_grasp(http, 'tidy_item', frame_id=frame['frame_id'], target_uv=target,
                                  destination_uv=dest, grasp_part=part)
            steps = result['steps']
            print('tidy', item, target, dest, result['step_ms'], result['planning_ms'], steps)
            assert result['selected_arm'] == arm and result['grasp']['part'] == part
            assert result['verification']['confirmed'] and result['step_ms'] < 20000
            with Image.open(result['verification']['head_path']) as image:
                assert image.size == (640, 480)
            stages = [s['stage'] for s in steps]
            assert stages.count('approach') == 1 and 'set' not in stages and 'move_linear' not in stages
            assert stages.count('assert_grasp') == 2 and max(s['gap_ms'] for s in steps) < 50
            assert abs(steps[stages.index('close')]['jaw_mm']-result['grasp']['width_mm']) < 6
            if item == 'cocoa':
                assert stages[0] == 'park' and stages[-1] == 'restore'
        # Independent post-test oracle; pose data never supplied to the planner.
        final = http.get('/api/state').json()
        for side in ('left', 'right'):
            np.testing.assert_allclose(final[side]['xyz_mm'], frame[side]['xyz_mm'], atol=1.)
        assert {o['id'] for o in final['objects'] if o['released_in_box']} == {'cocoa', 'blue_mug'}
    log = json.loads(next((tmp_path/'episodes').glob('*.json')).read_text(encoding='utf8'))
    assert [entry['action'] for entry in log['steps']] == ['reset', 'observe', 'tidy_item', 'observe', 'tidy_item']
    assert log['steps'][-1]['verification'] == result['verification']


def test_tidy_rejection_and_estop(tmp_path):
    with service(tmp_path/'episodes') as (http, _), ThreadPoolExecutor(max_workers=1) as pool:
        frame = cli(http, 'observe')
        target, dest = pixels(frame, 'cube')
        req = dict(frame_id=frame['frame_id'], target_uv=target, destination_uv=dest)
        url = '/api/tidy_item'
        assert http.post(url, json=dict(req, arm='both')).status_code == 422
        fail = http.post(url, json=dict(req, frame_id='stale')).json()
        assert fail['code'] == 'STALE_FRAME' and not fail['steps']
        fail = http.post(url, json=dict(req, grasp_part='handle')).json()
        assert fail['code'] == 'NO_GRASP' and not fail['steps']
        moving = pool.submit(http.post, url, json=req)
        deadline = perf_counter()+5
        while perf_counter() < deadline:
            state = http.get('/api/state').json()
            if state['trajectory'] and state['trajectory']['progress'] > .17:
                break
            sleep(.01)
        assert state['skill']['stage'] == 'approach' and state['busy']
        assert 60 < state['left']['jaw_mm'] < 100 and state['left']['xyz_mm'][2] < 120
        assert http.post(url, json=req).json()['code'] == 'BUSY'
        t = perf_counter()
        http.post('/api/estop', json={'active': True}).raise_for_status()
        result = moving.result(timeout=.1).json()
        latency = perf_counter()-t
        print('tidy stop ms', latency*1000)
        assert latency < .1 and result['code'] == 'ESTOP_ACTIVE'
        assert [s['stage'] for s in result['steps']] == ['approach'] and result['verification'] is None
        assert http.post(url, json=req).json()['code'] == 'ESTOP_ACTIVE'
        end = http.get('/api/state').json()
        assert end['estop'] and not end['busy'] and end['skill'] is None


def test_blended_approach_crosses_pregrasp_at_speed():
    """Real FK of the actual combined PD setpoints, not just the easing law."""
    from threading import Event
    import mujoco as mj
    from sim import trajectory_planner as tp
    from sim.ik_solver import arm_slice, pose
    from sim.scene_builder import load_scene
    from sim.safety import allowed_contacts
    from shared.schemas import Waypoint

    m = load_scene()
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, m.key('single_pick_place').id)
    mj.mj_forward(m, d)
    start = pose(d, 'left')[0]
    points = tp.arc_waypoints(start, [40, 120, 90], [0, 0, 15], 25)
    points.append(Waypoint(xyz_mm=[40, 120, 30], rpy_deg=[0, 0, 15]))
    plan = tp.plan(d, 'left', points, m.key('single_pick_place').qpos, allowed_contacts(m),
                   Event(), arc=True, opening_mm=62., cruise=True)
    assert plan.report.ok, plan.report
    js = arm_slice(m, 'left')
    track = []
    for controls in plan.controls:
        d.qpos[js.start:js.stop+2] = controls
        mj.mj_fwdPosition(m, d)
        track.append(d.site('left_tcp').xpos.copy())
    track = np.asarray(track)
    speeds = np.linalg.norm(np.diff(track, axis=0), axis=1)/m.opt.timestep
    k = np.argmin(np.linalg.norm(track-[.04, .12, .09], axis=1))
    assert speeds[k-5:k+5].min() > .01 and speeds.max() < .255
    assert np.max(abs(np.diff(speeds))) < .02
    assert np.count_nonzero((speeds > .005) & (abs(np.diff(plan.controls[:, 6])) > 1e-6)) > 10
    assert np.allclose(plan.controls[k:, -2:], [.031, -.031])
