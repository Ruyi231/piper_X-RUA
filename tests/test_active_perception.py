"""Active inspection gates. Only isolated test fixtures can place or inspect bodies."""
from concurrent.futures import ThreadPoolExecutor
from threading import Event
from time import perf_counter, sleep

import mujoco as mj
import numpy as np
import pytest

from shared.schemas import TidyRequest
from sim import skill_executor
from sim.placement_check import verify
from tests.live import service
from tests.rua_trials import OfflineRobot
from tests.test_skills import cli, legacy_grasp
from tests.test_tidy import pixels


def test_live_legacy_http_handle_inspection(tmp_path):
    with service(tmp_path/'episodes') as (http, _):
        cli(http, 'reset', '--scene', 'gso_semantic_sorting')
        sleep(.45)
        photo = cli(http, 'look')
        target, dest = pixels({'cameras': {'head_overview': {'rgb_path': photo['head_path']}}}, 'blue_mug')
        result = legacy_grasp(http, 'tidy_item', frame_id=photo['frame_id'], target_uv=target,
                              destination_uv=dest, grasp_part='handle', scan='auto')
        print('survey', result['inspection'], result['step_ms'], result['grasp'])
        scan = result['inspection']
        assert scan['reason'] == 'fine_part' and scan['baseline_mm'] > 30
        assert result['grasp']['part'] == 'handle' and scan['candidates'] >= 2
        assert [s['stage'] for s in result['steps'][:3]] == ['inspect', 'inspect', 'scan_return']
        assert [s['stage'] for s in result['steps']].count('close') == 1
        head, side, a, b = scan['views']
        assert head['camera'] == 'head_overview' and side['camera'] == 'table_side'
        for wrist in (a, b):
            assert wrist['camera'] == scan['arm']+'_wrist'
            assert wrist['range_mm'] < 300 and wrist['target_points'] > head['target_points']
        assert result['verification']['confirmed']
        assert http.get('/api/state').json()['task_success']
        stale = http.post('/api/tidy_item', json=dict(frame_id=photo['frame_id'], target_uv=target,
                                                     destination_uv=dest, scan='always')).json()
        assert stale['code'] == 'STALE_FRAME' and not stale['steps']


def test_inspection_estop_and_admission(tmp_path):
    with service(tmp_path/'episodes') as (http, _), ThreadPoolExecutor(1) as pool:
        photo = cli(http, 'observe')
        target, dest = pixels(photo, 'cube')
        req = dict(frame_id=photo['frame_id'], target_uv=target, destination_uv=dest, scan='always', arm='left')
        url = '/api/tidy_item'
        assert http.post(url, json=dict(req, scan='blind')).status_code == 422
        invalid = http.post(url, json=dict(req, destination_uv=target)).json()
        assert invalid['code'] == 'INVALID_DESTINATION' and not invalid['steps']
        job = pool.submit(http.post, url, json=req, timeout=30)
        deadline = perf_counter()+8
        while perf_counter() < deadline:
            state = http.get('/api/state').json()
            if state['trajectory'] and state['skill']['stage'] == 'inspect':
                break
            sleep(.01)
        assert state['busy'] and state['skill']['stage'] == 'inspect'
        assert http.post(url, json=req).json()['code'] == 'BUSY'
        http.post('/api/estop', json={'active': True}).raise_for_status()
        stopped = job.result(timeout=.5).json()
        assert stopped['code'] == 'ESTOP_ACTIVE' and stopped['grasp'] is None
        assert all(step['stage'] == 'inspect' for step in stopped['steps'])
        assert http.get('/api/state').json()['estop']


@pytest.mark.parametrize('mode', ['fast', 'far', 'changed', 'side_changed', 'missing', 'box'])
def test_inspection_policy(tmp_path, mode):
    robot = OfflineRobot()
    try:
        if mode == 'far':
            robot._live.joint('object').qpos[0] = -.21
        if mode == 'box':
            # Fixture only. The control policy receives the photographed pixels below.
            robot.reset('gso_semantic_sorting')
            robot._live.joint('blue_mug_free').qpos[:2] = robot._live.joint('bin_joint').qpos[:2]
            robot._live.joint('blue_mug_free').qpos[2] += .007
            assert robot.move_arc('right', [115, -250, 190], clearance_mm=20).ok
        mj.mj_step(robot.model, robot._live, nstep=240)
        frame = robot.observe(tmp_path, False)
        target, dest = pixels(frame, 'blue_mug' if mode == 'box' else 'cube')
        if mode == 'box':
            dest = (554, 240)  # empty table in this fixture's head image
        req = TidyRequest(frame_id=frame['frame_id'], target_uv=target, destination_uv=dest,
                          arm='right' if mode == 'box' else 'left',
                          grasp_part='handle' if mode == 'box' else 'body',
                          scan='auto' if mode in ('fast', 'far', 'box') else 'always')
        views = robot.skill_views(req.frame_id)
        calls = []

        def capture(camera):
            calls.append(camera)
            depth, params = robot.inspection_depth(camera)
            if mode == 'missing' and camera.endswith('_wrist'):
                depth[:] = np.nan
            return depth, params

        def refresh():
            latest = robot.skill_views(req.frame_id)
            if mode == 'changed' and len(calls) == 4:
                u, v = target
                latest[0][0][v-9:v+9, u-9:u+9] -= .04
            if mode == 'side_changed' and len(calls) == 4:
                latest[1][0][240:260, 320:340] = .14
            return latest

        result = skill_executor.run(robot, req, Event(), views, refresh=refresh, scan=capture)
        print(mode, result.code, result.message, result.inspection)
        assert all(step['arm'] == req.arm for step in result.steps)
        if mode == 'fast':
            assert not calls and result.inspection['reason'] == 'sufficient' and result.ok
            assert robot.state().task_success
        elif mode == 'far':
            assert result.inspection['reason'] == 'sparse' and result.ok
            assert robot.state().task_success
        elif mode == 'box':
            assert result.ok and result.grasp['part'] == 'handle'
            assert calls[-2:] == ['right_wrist']*2
            assert result.grasp['rim_mm'] == pytest.approx(52, abs=1.)
            verdict = verify(views, robot.skill_views(None), target, result.grasp['destination_uv'])
            assert verdict['confirmed'], verdict
        else:
            assert result.code == ('STALE_FRAME' if mode.endswith('changed') else 'SEGMENTATION_FAILED')
            assert [s['stage'] for s in result.steps] == ['inspect', 'inspect', 'scan_return']
            assert robot.skill_views(req.frame_id) is None
    finally:
        robot.close()
