"""Simulation-only RUA gates. Real loopback HTTP and a separate CLI process."""
from concurrent.futures import ThreadPoolExecutor
import json
import os
import subprocess
import sys
from time import perf_counter, sleep

import mujoco as mj
import numpy as np
from PIL import Image
import pytest
from scipy.ndimage import label

from shared.schemas import CAMERAS
from sim.mujoco_backend import MuJoCoBimanualBackend
from sim.perception import backproject
from tests.live import service


@pytest.fixture(scope='module')
def robot():
    driver = MuJoCoBimanualBackend()
    yield driver
    driver.close()


def test_rgbd_projection(robot, tmp_path):
    robot.reset('single_pick_place')
    sleep(.2)
    frame = robot.observe(tmp_path)
    assert set(frame['cameras']) == set(CAMERAS)
    assert 'objects' not in frame and frame['left']['jaw_mm'] > 99
    for camera, meta in frame['cameras'].items():
        with Image.open(meta['rgb_path']) as raw, Image.open(meta['grid_path']) as grid:
            assert raw.size == grid.size == (640, 480) and raw.mode == 'RGB'
            assert np.mean(np.abs(np.asarray(raw, float)-np.asarray(grid))) > 1
        assert np.linalg.det(np.array(meta['T_world_cam'])[:3, :3]) == pytest.approx(1, abs=1e-6)
        assert (meta['K'][0][0] < 0) == (camera == 'head_overview')
    data = robot.data
    # Only the test oracle sees geometry. Depth measures the visible top face,
    # not an occluded centre 20 mm behind it.
    surface = data.geom('orange').xpos + [0, 0, robot.model.geom('orange').size[2]]
    for cam in ('head_overview', 'left_wrist'):
        meta = frame['cameras'][cam]
        optical = np.linalg.inv(meta['T_world_cam']) @ np.r_[surface, 1]
        pixel = meta['K'] @ optical[:3]
        u, v = map(round, pixel[:2]/pixel[2])
        result = robot.pixel_to_3d(cam, u, v, frame_id=frame['frame_id'])
        err = np.linalg.norm(np.array(result['xyz_mm'])-surface*1000)
        print(cam, (u, v), '3D surface error mm', err)
        assert result['valid'] and err < 5
        assert result['depth_m'] == pytest.approx(optical[2], abs=.005)
        assert result['height_above_table_mm'] == pytest.approx(40, abs=2)
    head = frame['cameras']['head_overview']
    with Image.open(head['rgb_path']) as image:
        r, g, b = np.asarray(image).transpose(2, 0, 1)
        y, x = np.where((r > 230) & (g < 130) & (b < 50))
    observed = robot.pixel_to_3d('head_overview', round(x.mean()), round(y.mean()))
    # A separate shape prior (block resting on the table) estimates the centre.
    centre = np.array(observed['xyz_mm'])
    centre[2] /= 2
    assert np.linalg.norm(centre-data.body('cube').xpos*1000) < 5
    # A wrist move must not mix a newer extrinsic/depth pair into an old image.
    result = robot.move_trajectory('left', [{'xyz_mm': [0, 100, 150]}])
    assert result.ok
    frozen = robot.pixel_to_3d(cam, u, v, frame_id=frame['frame_id'])
    assert frozen['xyz_mm'] == pytest.approx(surface*1000, abs=5)
    assert robot.render('head_overview').startswith(b'\xff\xd8')
    robot.reset('bimanual_handover')
    assert not robot.pixel_to_3d(cam, u, v, frame_id=frame['frame_id'])['valid']
    depth = np.array([[1., 1., 50.], [1., np.nan, 2.]])
    params = dict(K=np.eye(3), T_world_cam=np.eye(4))
    assert backproject(depth, params, 0, 0, 1)['depth_m'] == 1
    assert not backproject(depth, params, 1, 1, 0)['valid']


def test_preflight_no_live_control_or_partial_motion(robot):
    robot.reset('single_pick_place')
    sleep(.15)
    initial = robot.data
    points = [{'xyz_mm': [10, 80, 140]}, {'xyz_mm': [0, 100, 5]}]
    for method in (robot.check_reachability, robot.move_trajectory):
        report = method('left', points)
        assert not report.reachable and report.failed_waypoint_idx == 1
        assert report.reason and report.code == 'TABLE_COLLISION'
    assert robot.check_reachability('left', [{'xyz_mm': [-120, -250, 120]}]).code == 'SELF_COLLISION'
    assert robot.check_reachability('left', [{'xyz_mm': [0, 100, 400]}]).code in ('IK_UNREACHABLE', 'JOINT_LIMIT')
    good = robot.check_reachability('right', [{'xyz_mm': [-100, -220, 135], 'rpy_deg': [0, 0, 10]}])
    assert good.reachable and good.max_pos_err_mm < 3 and good.max_rot_err_deg < 2
    np.testing.assert_array_equal(robot.data.ctrl, initial.ctrl)
    np.testing.assert_allclose(robot.data.qpos[:16], initial.qpos[:16], atol=1e-6)
    assert robot.data.time > initial.time and robot.state().trajectory is None
    # Both endpoints are clear, but the straight path intersects the bin wall.
    assert robot.move_trajectory('left', [{'xyz_mm': [0, 100, 25]}]).ok
    before = robot.data.ctrl.copy()
    report = robot.move_trajectory('left', [{'xyz_mm': [0, -100, 25]}])
    assert not report.ok and report.code == 'OBSTACLE_COLLISION'
    np.testing.assert_array_equal(robot.data.ctrl, before)


@pytest.mark.parametrize('arc', [False, True])
def test_smooth_live_control(robot, arc, monkeypatch):
    robot.reset('single_pick_place')
    samples = []
    step = mj.mj_step

    def record(model, data):
        step(model, data)
        if robot._motion:
            samples.append(data.site('left_tcp').xpos.copy())

    monkeypatch.setattr(mj, 'mj_step', record)
    end = [40, 20, 130]
    if arc:
        result = robot.move_arc('left', end, clearance_mm=60)
    else:
        result = robot.move_trajectory('left', [{'xyz_mm': [10, 65, 150], 'rpy_deg': [0, 0, 5]},
                                                {'xyz_mm': end}], max_speed_mps=.16)
    assert result.ok, result
    path = np.array(samples)
    velocity = np.diff(path, axis=0)/.002
    speed = np.linalg.norm(velocity, axis=1)
    jump = np.linalg.norm(np.diff(velocity, axis=0), axis=1).max()
    print('arc' if arc else 'spline', 'peak speed, delta-v m/s', speed.max(), jump)
    assert len(samples) >= result.duration_s/.002 and speed.max() < (.255 if arc else .165)
    assert speed[0] < .001 and speed[-1] < .001 and jump < .02
    assert np.count_nonzero((abs(velocity[:, 0]) > .005) & (abs(velocity[:, 1]) > .005)) > 50
    assert path[-1]*1000 == pytest.approx(end, abs=1)
    if arc:
        assert path[:, 2].max() == pytest.approx(.19, abs=.002)
    else:
        assert robot.state().left.rpy_deg[2] == pytest.approx(5, abs=.1)


def test_http_trajectory_estop_and_latch(tmp_path):
    with service(tmp_path) as (http, _), ThreadPoolExecutor(max_workers=1) as pool:
        req = {'arm': 'left', 'waypoints': [{'xyz_mm': [40, -100, 160]}], 'duration_s': 2.}
        for params in [dict(req, waypoints=[]), dict(req, max_speed_mps=0), dict(req, duration_s=-1)]:
            assert http.post('/api/move_trajectory', json=params).status_code == 422
        assert http.post('/api/pixel_to_3d', json=dict(cam_id='left_wrist', u=640, v=50)).status_code == 422
        task = pool.submit(http.post, '/api/move_trajectory', json=req)
        deadline = perf_counter()+5
        while perf_counter() < deadline:
            state = http.get('/api/state').json()
            if state['trajectory'] and state['trajectory']['progress'] >= .35:
                break
            sleep(.015)
        assert state['busy'] and state['trajectory']['arm'] == 'left'
        assert http.post('/api/move_trajectory', json=req).json()['code'] == 'BUSY'
        start = perf_counter()
        stop = http.post('/api/estop', json={'active': True}).json()
        assert stop['state']['estop'] and task.result(timeout=.1).json()['code'] == 'ESTOP_ACTIVE'
        halted = http.get('/api/state').json()
        latency = perf_counter()-start
        print('HTTP stop including motion reply and state ms', latency*1000)
        assert latency < .100 and halted['trajectory'] is None and not halted['busy']
        sleep(.1)
        after = http.get('/api/state').json()
        assert np.linalg.norm(np.subtract(after['left']['xyz_mm'], halted['left']['xyz_mm'])) < 2
        assert http.post('/api/move_trajectory', json=req).json()['code'] == 'ESTOP_ACTIVE'
        assert http.get('/api/observe').json()['code'] == 'ESTOP_ACTIVE'
    log = json.loads(next(tmp_path.glob('*.json')).read_text(encoding='utf8'))
    assert [a['action'] for a in log['steps']] == ['move_trajectory', 'move_trajectory', 'estop', 'move_trajectory', 'observe']


def test_cli_visual_pick_and_place(tmp_path):
    # Everything below the service boundary is an independent CLI process. No
    # /state, pose labels, model, contacts, success flags or episode data for aiming.
    with service(tmp_path/'episodes') as (http, _):
        def cli(*args):
            process = subprocess.run([sys.executable, '-X', 'utf8', 'skills/piperx-rua/cli.py', *map(str, args)],
                                     env=dict(os.environ, PIPERX_PORT=str(http.base_url.port)),
                                     capture_output=True, encoding='utf8', timeout=25)
            assert process.returncode == 0, (process.stdout, process.stderr)
            assert 'object_mm' not in process.stdout and 'task_success' not in process.stdout
            return json.loads(process.stdout)

        def locate(rgb):
            r, g, b = np.asarray(rgb, int).transpose(2, 0, 1)
            orange = (r > 230) & (g < 130) & (b < 50)
            brown = (r > 175) & (r < 222) & (r-g > 41) & (g-b > 39) & (b > 70)
            labels, _ = label(brown)
            box = labels == (np.bincount(labels.ravel())[1:].argmax()+1)
            assert orange.sum() > 100 and box.sum() > 2500
            return orange, box

        def measure(mask):
            y, x = np.where(mask)
            point = cli('pixel2world', '--cam', 'head_overview', '--u', round(x.mean()), '--v', round(y.mean()),
                        '--frame-id', photo['frame_id'])
            assert point['valid']
            return np.array(point['xyz_mm'])

        def move(target, clearance):
            args = ['--arm', 'left']
            assert cli('move-arc', *args, '--x', target[0], '--y', target[1], '--z', target[2],
                       '--clearance', clearance)['ok']

        cli('reset', '--scene', 'single_pick_place')
        photo = cli('observe', '--grid')
        with Image.open(photo['cameras']['head_overview']['rgb_path']) as image:
            orange, box = locate(image)
        pickup, drop = measure(orange), measure(box)
        print('vision-only surface mm', pickup, drop)
        pickup[2] /= 2  # cube rests on the table: grip halfway down the observed top
        drop[2] += 55
        above = pickup+[0, 0, 60]
        steps = [{'xyz_mm': p.tolist()} for p in (above, pickup)]
        assert cli('check', '--arm', 'left', '--waypoints', json.dumps(steps))['reachable']
        assert cli('move-traj', '--arm', 'left', '--waypoints', json.dumps(steps))['ok']
        grip = cli('gripper', '--arm', 'left', '--action', 'close')
        assert 30 < grip['state']['left']['jaw_mm'] < 50
        move(drop, 80)
        cli('gripper', '--arm', 'left', '--action', 'open')
        move(drop+[0, 0, 110], 0)
        final = cli('observe')
        with Image.open(final['cameras']['head_overview']['rgb_path']) as image:
            orange, _ = locate(image)
        yy, xx = np.where(box)
        y, x = np.where(orange)
        assert xx.min() < x.mean() < xx.max() and yy.min() < y.mean() < yy.max()
        photo = final
        # A settled cube on the observed bin floor, rather than an airborne one.
        assert measure(orange)[2] == pytest.approx(drop[2]-55+2*pickup[2], abs=4)
    record = json.loads(next((tmp_path/'episodes').glob('*.json')).read_text(encoding='utf8'))
    assert record['summary']['success']  # independent post-run oracle only
    assert {'observe', 'pixel_to_3d', 'check_reachability', 'move_trajectory', 'move_arc', 'gripper'} <= {
        row['action'] for row in record['steps']}
