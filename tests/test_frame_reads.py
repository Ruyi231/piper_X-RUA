"""Bounded concurrent reads on one immutable frame, not concurrent control."""
import asyncio
from concurrent.futures import ThreadPoolExecutor
from threading import Event

import numpy as np
import pytest

from backend.app import Controller, MAX_FRAME_READS, create_app
from shared.schemas import EstopRequest, RegionRequest
from sim import perception
from sim.frame_guard import validate_program
from tests.rua_trials import OfflineRobot
from tests.test_api import BlockingDriver, records, serve, wait_for

ROI = dict(frame_id='abc', cam_id='head_overview', roi=[[0, 0], [4, 4]], stride=1)
PIXEL = dict(frame_id='abc', cam_id='head_overview', u=1, v=1)


class FrozenDriver(BlockingDriver):
    valid = True

    def capture_observation(self, *args, **kwargs):
        raise AssertionError('a read must not take another picture')

    def capture_region_depth(self, req):
        return np.ones((5, 5)), dict(K=np.eye(3), T_world_cam=np.eye(4))

    def pixel_to_3d(self, **kwargs):
        return dict(valid=True, xyz_mm=[0, 0, 1000])

    def frame_current(self, token):
        return self.valid and token == 'abc'


def hold_region(monkeypatch, driver):
    original = perception.region

    def held(*args, **kwargs):
        driver.entered.set()
        assert driver.release.wait(5)
        return original(*args, **kwargs)

    monkeypatch.setattr(perception, 'region', held)


def test_http_parallel_measure_cloud_and_pixel_admission(tmp_path, monkeypatch):
    driver = FrozenDriver()
    hold_region(monkeypatch, driver)
    app = create_app(driver, tmp_path)
    with serve(app) as http, ThreadPoolExecutor(3) as pool:
        first = pool.submit(http.post, '/api/measure_geometry', json=ROI)
        try:
            assert driver.entered.wait(3)
            # A second same-frame pixel query need not wait on an unrelated ROI.
            assert http.post('/api/pixel_to_3d', json=PIXEL).json()['valid']
            for action in ('look', 'observe'):
                r = http.get('/api/'+action).json()
                assert r['code'] == 'BUSY' and r['busy_reason'] == 'exclusive_sensor'
                assert r['blocking_action'] == 'measure_geometry' and r['executed'] is False
                assert r['failed_stage'] == action and r['failure_phase'] == 'admission'
            wrong = http.post('/api/measure_geometry', json=dict(ROI, frame_id='different')).json()
            assert wrong['busy_reason'] == 'different_frame'
            assert http.post('/api/reset', json={}).json()['code'] == 'BUSY'
            assert http.post('/api/episode/start', json={'task_name': 'test'}).status_code == 409
            cloud = pool.submit(http.post, '/api/get_pointcloud', json=ROI)
            side = pool.submit(http.post, '/api/measure_geometry', json=dict(ROI, cam_id='table_side'))
            wait_for(lambda: len(app.state.control.sensors) == 3)
        finally:
            driver.release.set()
        results = [x.result().json() for x in (first, cloud, side)]
        assert all(r['ok'] and r['valid_count'] == 25 for r in results)
        assert len(results[1]['uv']) == 25 and results[2]['cam_id'] == 'table_side'
    steps = records(tmp_path)[0]['steps']
    assert all('ok' in s for s in steps)
    assert not any('uv' in s or 'xyz_mm' in s for s in steps if s['action'] == 'get_pointcloud')


@pytest.mark.parametrize('estop', [False, True])
def test_cancel_all_or_discard_consumed_frame_even_when_disconnected(tmp_path, monkeypatch, estop):
    driver = FrozenDriver()
    hold_region(monkeypatch, driver)

    async def exercise():
        controller = Controller(driver, tmp_path)
        req = RegionRequest(**ROI)
        reads = [asyncio.create_task(controller.sensor('get_pointcloud', req)) for _ in range(MAX_FRAME_READS)]
        try:
            assert await asyncio.to_thread(driver.entered.wait, 3)
            extra = await controller.sensor('measure_geometry', req)
            assert extra['busy_reason'] == 'frame_read_limit' and extra['executed'] is False
            reads[0].cancel()
            with pytest.raises(asyncio.CancelledError):
                await reads[0]
            assert len(controller.sensors) == MAX_FRAME_READS
            if estop:
                await controller.command('estop', EstopRequest(active=True))
                # Unlock cannot revive a cancelled exposure.
                await controller.command('estop', EstopRequest(active=False))
            else:
                driver.valid = False
        finally:
            driver.release.set()
            await controller.close()
        assert not controller.sensors
        return await asyncio.gather(*reads[1:])

    results = asyncio.run(exercise())
    code = 'ESTOP_ACTIVE' if estop else 'STALE_FRAME'
    assert all(r['code'] == code and not r['executed'] and 'xyz_mm' not in r for r in results)
    steps = records(tmp_path)[0]['steps']
    assert sum(s['code'] == code for s in steps) == MAX_FRAME_READS


def test_render_once_per_camera_and_frame_not_for_verification(monkeypatch):
    robot = OfflineRobot()
    original = perception.capture
    calls = []

    def capture(gl, snapshot, camera, **kwargs):
        if kwargs.get('depth'):
            calls.append(camera)
        return original(gl, snapshot, camera, **kwargs)

    monkeypatch.setattr(perception, 'capture', capture)
    try:
        _, meta = robot.capture_observation(('head_overview', 'table_side'))
        token = meta['frame_id']
        req = RegionRequest(**dict(ROI, frame_id=token))
        image = robot.capture_region_depth(req)
        assert not image[0].flags.writeable
        robot.region(req, include_points=True)
        robot.pixel_to_3d(**dict(PIXEL, frame_id=token))
        robot.region(req.model_copy(update=dict(cam_id='table_side')), include_points=False)
        assert calls == ['head_overview', 'table_side']
        robot.verification_views()
        assert len(calls) == 4
        _, new = robot.capture_observation(('head_overview', 'table_side'))
        assert robot.capture_region_depth(req) is None
        assert robot.capture_region_depth(req.model_copy(update=dict(frame_id=new['frame_id']))) is not image
        assert len(calls) == 5
    finally:
        robot.close()


def test_frozen_program_depth_shared_with_roi_but_never_current_or_masks(monkeypatch):
    robot = OfflineRobot()
    try:
        head, side = 'head_overview', 'table_side'
        _, meta = robot.capture_observation((head, side))
        token = meta['frame_id']
        snapshot = robot._frame[1]
        original = perception.capture
        frozen, live = [], []

        def capture(gl, data, camera, **kwargs):
            if data is snapshot:
                assert kwargs.get('depth') and kwargs.get('scene_option') is None
                frozen.append(camera)
            else:
                live.append((camera, kwargs.get('depth', False), kwargs.get('scene_option') is not None))
            return original(gl, data, camera, **kwargs)

        monkeypatch.setattr(perception, 'capture', capture)
        req = RegionRequest(**dict(ROI, frame_id=token))
        image, params = robot.capture_region_depth(req)
        params['K'][0][0] = 0  # A caller cannot change the next reader's calibration.
        first = robot.skill_views(token, program=True, moving_arm='left')
        assert frozen == [head, side]
        validate_program(first)
        assert first[2][0] is image and not first[5][0].flags.writeable
        assert first[5][0] is robot.capture_region_depth(req.model_copy(update={'cam_id': side}))[0]
        np.testing.assert_array_equal(first[2][1]['K'], first[0][1]['K'])
        expected = [(head, True, False), (side, True, False),
                    (head, True, True), (side, True, True), (head, False, False),
                    (head, True, True), (side, True, True)]
        assert live == expected

        # Stopped offline fixture: move a body between check and commit. The
        # original depth must stay still; every new live sensor must change.
        robot._live.joint('object').qpos[0] -= .10
        second = robot.skill_views(token, program=True, moving_arm='right')
        assert frozen == [head, side] and live == expected * 2
        assert all(second[i][0] is first[i][0] for i in (2, 5))
        assert all(second[i][0] is not first[i][0] for i in (0, 1, 4))
        with pytest.raises(perception.VisionError) as stale:
            validate_program(second)
        assert stale.value.code == 'STALE_FRAME'
        assert not np.array_equal(first[0][1]['arm_depth_m'], second[0][1]['arm_depth_m'], equal_nan=True)

        # Binding a wrist survey rotates the token even for the same RGB pair.
        new = robot.bind_inspection(token, np.empty((0, 3)))
        assert robot.skill_views(token, program=True) is None and robot.capture_region_depth(req) is None
        next_view = robot.skill_views(new, program=True)
        assert frozen == [head, side] * 2 and next_view[2][0] is not image
        assert robot.consume_frame(new)
        assert robot.skill_views(new, program=True) is None
    finally:
        robot.close()
