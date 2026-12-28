"""Agent-supplied programs: no semantic fallback or access to body poses for aiming."""
from concurrent.futures import ThreadPoolExecutor
import json
import os
import subprocess
import sys
from threading import Event
from time import perf_counter, sleep

import mujoco as mj
import numpy as np
from PIL import Image
import pytest
from pydantic import ValidationError
from scipy import ndimage

from shared.schemas import ProgramRequest, RegionRequest
from sim import motion_program, perception
from tests.live import service
from tests.rua_trials import OfflineRobot
from tests.test_skills import cli, centroid


def close(width):
    return dict(type='gripper', action='close', expected_width_mm=width, until='stable_contact')


def line(xyz, **kw):
    return dict(type='move_linear', target_xyz_mm=xyz, **kw)


def spline(*points):
    return dict(type='move_spline', waypoints=[dict(xyz_mm=p) for p in points])


@pytest.mark.parametrize('actions', [[], [dict(type='gripper', action='close', opening_mm=20)],
    [close(40), close(40)], [dict(close(40), until='timeout')], [spline([1, 2, float('nan')])],
    [dict(type='pick', object='mug')], [line([1, 2, 3], max_speed_mps=2)]])
def test_program_validation(actions):
    with pytest.raises(ValidationError):
        ProgramRequest(arm='left', frame_id='test', actions=actions)


def test_point_budget_and_invalid_depth():
    for invalid in (dict(roi=[[5, 4], [4, 6]]), dict(roi=[[0, 0], [640, 480]]),
                    dict(stride=0), dict(z_range_mm=[42, 38])):
        args = dict(roi=[[0, 0], [639, 479]], stride=1)
        with pytest.raises(ValidationError):
            RegionRequest(frame_id='test', cam_id='head_overview', **{**args, **invalid})
    req = RegionRequest(frame_id='test', cam_id='head_overview', roi=[[0, 0], [4, 4]])
    result = perception.region(np.full((5, 5), np.nan), dict(K=np.eye(3), T_world_cam=np.eye(4)),
                               req, include_points=True)
    assert result['code'] == 'SENSOR_ERROR' and result['count'] == 0


@pytest.mark.parametrize('end,stride', [((63, 63), 1), ((64, 63), 1), ((639, 479), 1), ((639, 479), 4)])
def test_region_budget_preserves_rim_and_calibration(end, stride):
    req = RegionRequest(frame_id='test', cam_id='head_overview', roi=((0, 0), end), stride=stride)
    camera = dict(K=[[-380., 0, 319.5], [0, 380., 144.5], [0, 0, 1]], T_world_cam=np.eye(4))
    depth = np.full((480, 640), .50)
    depth[12, 52] = .57  # a single high return, not on a coarser grid
    width, height = (n//stride+1 for n in end)
    measured = perception.region(depth, camera, req, include_points=False)
    cloud = perception.region(depth, camera, req, include_points=True)
    assert 'uv' not in measured and measured['count'] == cloud['valid_count'] == width*height
    assert cloud['count'] == len(cloud['uv']) == len(cloud['xyz_mm']) == min(width*height, 4096)
    assert cloud['downsampled'] == (width*height > 4096)
    assert len(set(map(tuple, cloud['uv']))) == cloud['count'] and [52, 12] in cloud['uv']
    for key in ['min_mm', 'max_mm', 'span_mm', 'median_mm']:
        assert cloud[key] == measured[key]
    assert measured['span_mm'][2] == pytest.approx(70.)
    u, v = np.array(cloud['uv']).T
    np.testing.assert_allclose(cloud['xyz_mm'], perception.point_cloud(depth, camera)[v, u], atol=.00051)
    thin = perception.region(depth, camera, req.model_copy(update=dict(z_range_mm=(560, 580))), include_points=True)
    assert thin['uv'] == [[52, 12]] and thin['count'] == 1 and not thin['downsampled']


def test_large_roi_cli_and_invalid_request(tmp_path):
    with service(tmp_path/'episodes') as (http, _):
        # The other arm already yielded. Measure on the new frame without replaying it.
        before = cli(http, 'state')
        x, y, z = before['right']['xyz_mm']
        cli(http, 'move-arc', '--arm', 'right', '--x', x+20, '--y', y, '--z', z+30, '--clearance', 20)
        frame = cli(http, 'look')['frame_id']
        args = ['--frame-id', frame, '--roi', '0', '0', '639', '479', '--stride', '1']
        measured = cli(http, 'measure', *args)
        cloud = cli(http, 'cloud', *args)
        assert measured['count'] == cloud['valid_count'] > 4096
        assert cloud['downsampled'] and len(cloud['uv']) == cloud['count'] == 4096
        assert measured['max_mm'] == cloud['max_mm']
        rim = cli(http, 'measure', '--frame-id', frame, '--roi', 300, 155, 512, 325,
                  '--stride', 1, '--z-range', 50, 55)
        assert rim['max_mm'][2] == pytest.approx(52, abs=1)
        np.testing.assert_allclose(cli(http, 'state')['left']['xyz_mm'], before['left']['xyz_mm'], atol=.1)
        # A malformed request must still be rejected with a CLI-readable reason.
        failure = subprocess.run([sys.executable, '-X', 'utf8', 'skills/piperx-rua/cli.py', 'measure',
                                  *args[:-1], '0'], env=dict(os.environ, PIPERX_PORT=str(http.base_url.port)),
                                 capture_output=True, encoding='utf8', timeout=10)
        error = json.loads(failure.stdout)
        assert failure.returncode == 1 and error['status'] == 422 and error['code'] == 'INVALID_REQUEST'
        assert error['failed_index'] is None and not error['steps'] and error['error']['detail']
        # Read-only success and errors do not consume the frame.
        assert cli(http, 'measure', *args[:-1], '4')['ok']
        cli(http, 'look')
        stale = http.post('/api/measure_geometry', json=dict(frame_id=frame, cam_id='head_overview',
                                                           roi=[[0, 0], [639, 479]], stride=1)).json()
        assert stale['code'] == 'STALE_FRAME'


def test_extract_without_container_policy(monkeypatch):
    # Fixture setup only. The program uses two RGB-D images and no object poses.
    robot = OfflineRobot()
    try:
        robot.reset('gso_semantic_sorting')
        robot._live.joint('orange_figure_free').qpos[:3] = [-.104, .065, .101]
        mj.mj_step(robot.model, robot._live, nstep=1200)
        images, meta = robot.capture_observation(('head_overview', 'table_side'))
        fid = meta['frame_id']
        def capture():
            return robot.skill_views(fid, program=True)
        views = capture()
        monkeypatch.setattr(perception, 'segment', lambda *a, **kw: pytest.fail('semantic fallback'))
        # Emulate the agent choosing the protruding orange patch and a clear tabletop pixel.
        r, g, b = images['head_overview'][0].astype(int).transpose(2, 0, 1)
        head, side = (perception.point_cloud(*v) for v in views[:2])
        mask = (r > 135) & (g < .76*r) & (b < .7*g) & (head[..., 2] > 54) & (head[..., 2] < 110)
        labels, _ = ndimage.label(mask)
        center = np.median(head[labels == np.bincount(labels.ravel())[1:].argmax()+1], axis=0)
        cloud = np.vstack([head.reshape(-1, 3), side.reshape(-1, 3)])
        pts = cloud[(np.linalg.norm(cloud[:, :2]-center[:2], axis=1) < 42) & (cloud[:, 2] > 52)
                    & (cloud[:, 2] < 110)]
        band = pts[(pts[:, 2] > 62) & (pts[:, 2] < 85)]
        lo, hi = np.percentile(band[:, :2], [1, 99], axis=0)
        pick = np.r_[(lo+hi)/2, np.percentile(pts[:, 2], 99)-22]
        width = hi[1]-lo[1]
        drop = head[346, 214]+[0, 0, 66]
        actions = [dict(type='gripper', action='set', opening_mm=width+22),
                   dict(type='move_arc', target_xyz_mm=pick+[0, 0, 74], target_rpy_deg=[0, 0, 0], clearance_mm=20),
                   line(pick, max_speed_mps=.1), close(width), line(pick+[0, 0, 100], max_speed_mps=.12),
                   spline((pick+drop)/2+[0, 0, 111], drop+[0, 0, 90]), line(drop),
                   dict(type='gripper', action='open'), line(drop+[0, 0, 90])]
        def run():
            req = ProgramRequest(arm='left', frame_id=fid, actions=actions)
            return motion_program.run(robot, req, Event(), views, preview=False, refresh=capture)
        initial = robot.data
        failed = run()
        assert failed.code == 'SELF_COLLISION' and failed.failed_index == 5 and not failed.steps
        np.testing.assert_array_equal(initial.ctrl, robot.data.ctrl)
        np.testing.assert_array_equal(initial.qpos, robot.data.qpos)
        # Only the caller changes the path; lift vertically, then detour around the other arm.
        actions[5] = spline(pick+[0, 85, 107], (pick+drop)/2+[0, 75, 115], drop+[0, 0, 90])
        result = run()
        assert result.ok and len(result.steps) == 9, result
        assert result.steps[3]['jaw_mm'] == pytest.approx(width, abs=5)
        # Independent oracle only after completion.
        final = robot.data
        assert np.linalg.norm(initial.body('blue_mug').xipos-final.body('blue_mug').xipos) < .003
        assert np.linalg.norm(final.body('orange_figure').xipos[:2]*1000-drop[:2]) < 10
        assert not robot._grasp_contact(final, 'left')
    finally:
        robot.close()


def test_program_cli_and_frame_lock(tmp_path):
    with service(tmp_path/'episodes') as (http, _):
        photo = cli(http, 'look')
        frame = photo['frame_id']
        with Image.open(photo['head_path']) as image:
            r, g, b = np.asarray(image, int).transpose(2, 0, 1)
        u, v = centroid((r > 230) & (g < 130) & (b < 50))
        region = ['--frame-id', frame, '--roi', u-20, v-20, u+20, v+20, '--stride', 1, '--z-range', 38, 42]
        measurement = cli(http, 'measure', *region)
        cloud = cli(http, 'cloud', *region)
        assert measurement['count'] == len(cloud['uv']) > 100 and 'uv' not in measurement
        np.testing.assert_allclose(measurement['median_mm'], np.median(cloud['xyz_mm'], axis=0), atol=.01)
        pick = np.array(measurement['median_mm'])
        pick[2] /= 2
        width = measurement['span_mm'][1]
        grip = cli(http, 'evaluate-grasp', '--frame-id', frame, '--xyz', *pick, '--rpy', 0, 0, 0,
                   '--opening', 70)
        assert grip['grasp']['visible_samples'] > 0 and not grip['steps']
        assert grip['grasp']['width_source'] == 'rgbd'
        narrow = http.post('/api/evaluate_grasp', json=dict(frame_id=frame, xyz_mm=pick.tolist(),
                           rpy_deg=[0, 0, 0], opening_mm=width, expected_width_mm=width)).json()
        assert narrow['code'] == 'GRIPPER_CLEARANCE' and not narrow['steps']
        args = ['--frame-id', frame, '--arm', 'left', '--actions']
        actions = [dict(type='gripper', action='set', opening_mm=70),
                   spline((pick+[0, 0, 100]).tolist(), (pick+[0, 0, 60]).tolist()),
                   line(pick.tolist(), target_rpy_deg=[0, 0, 0]), dict(type='gripper', action='close'),
                   line((pick+[0, 0, 85]).tolist())]
        before = cli(http, 'state')['left']
        preview = cli(http, 'preview', *args, json.dumps(actions))
        assert not preview['steps'] and len(preview['preview']) == len(actions)
        assert len(preview['preview'][1]['path']) > 10
        assert cli(http, 'state')['left']['jaw_mm'] == pytest.approx(before['jaw_mm'], abs=.01)
        result = cli(http, 'execute-program', *args, json.dumps(actions))
        assert result['ok'] and result['steps'][3]['jaw_mm'] == pytest.approx(40, abs=3)
        assert max(step['gap_ms'] for step in result['steps']) < 100
        again = http.post('/api/execute_program', json=dict(frame_id=frame, arm='left', actions=actions)).json()
        assert again['code'] == 'STALE_FRAME' and not again['steps']
    log = json.loads(next((tmp_path/'episodes').glob('*.json')).read_text(encoding='utf8'))
    assert all('xyz_mm' not in step for step in log['steps'] if step['action'] == 'get_pointcloud')
    assert any(step['action'] == 'execute_program' and step['ok'] for step in log['steps'])


def test_program_estop_and_stale_scene(tmp_path):
    with service(tmp_path) as (http, _), ThreadPoolExecutor(max_workers=1) as pool:
        program = dict(frame_id=cli(http, 'look')['frame_id'], arm='left',
                       actions=[line([0, 130, 185], duration_s=2), dict(type='gripper', action='set', opening_mm=75)])
        cli(http, 'gripper', '--arm', 'left', '--action', 'set', '--opening', 60)
        stale = http.post('/api/execute_program', json=program).json()
        assert stale['code'] == 'STALE_FRAME' and not stale['steps']
        program['frame_id'] = cli(http, 'look')['frame_id']
        moving = pool.submit(http.post, '/api/execute_program', json=program)
        deadline = perf_counter()+6
        while perf_counter() < deadline:
            state = http.get('/api/state').json()
            if state['trajectory'] and state['trajectory']['progress'] > .05:
                break
            sleep(.01)
        assert state['trajectory'] and state['skill']['stage'] == 'move_linear'
        assert http.post('/api/execute_program', json=program).json()['code'] == 'BUSY'
        start = perf_counter()
        http.post('/api/estop', json=dict(active=True)).raise_for_status()
        result = moving.result(timeout=.1).json()
        assert perf_counter()-start < .1 and result['code'] == 'ESTOP_ACTIVE' and len(result['steps']) == 1
        assert http.get('/api/state').json()['left']['jaw_mm'] == pytest.approx(60, abs=.1)


def test_program_no_contact_stops_before_transfer():
    robot = OfflineRobot()
    try:
        # Pretend a scan overestimates height. A visible surface is not proof of a grasp.
        from shared.schemas import GripperRequest
        status = robot.gripper(GripperRequest(arm='left', action='close'), Event(),
                               allowed=robot.program_contacts('left', True), require_load=True)
        assert status.code == 'GRASP_FAILED'
    finally:
        robot.close()


def test_visible_foreground_not_erased_by_robot_projection():
    from scipy.spatial.transform import Rotation
    # 16 surface rays, one looking towards the palm. Depth is in metres.
    depth = np.full((4, 4), .51)
    depth[0, 0] = .58
    transform = np.eye(4)
    transform[2, 3] = -.5
    arm = np.full_like(depth, np.nan)
    arm[0, 0] = .58
    camera = dict(K=[[1000, 0, 2], [0, 1000, 2], [0, 0, 1]], T_world_cam=transform, arm_depth_m=arm)
    def check():
        return perception.evaluate_grasp([(depth, camera)], [0, 0, 0], Rotation.identity(), 74, 40)
    assert check()['excluded_arm_samples'] == 1
    arm[0, 0] += .002  # a foreground obstacle on the same ray, 2 mm in front
    with pytest.raises(perception.VisionError, match='掌部') as error:
        check()
    assert error.value.code == 'GRIPPER_CLEARANCE'
    arm[:] = depth
    with pytest.raises(perception.VisionError) as error:
        check()
    assert error.value.code == 'NO_GRASP'  # robot points are not target evidence


def test_program_grasp_below_own_hand(tmp_path):
    # Real HTTP and camera data. Only the image ROI is specified, never a task pose.
    with service(tmp_path/'episodes') as (http, _):
        cli(http, 'reset', '--scene', 'gso_semantic_sorting')
        sleep(.5)
        frame = cli(http, 'look')['frame_id']
        xyz = []
        for camera, roi in [('head_overview', [320, 240, 370, 300]), ('table_side', [288, 280, 350, 341])]:
            cloud = cli(http, 'cloud', '--frame-id', frame, '--cam', camera, '--roi', *roi,
                        '--stride', 1, '--z-range', 40, 95)
            if not xyz:
                center = np.median(cloud['xyz_mm'], axis=0)
            xyz.extend(cloud['xyz_mm'])
        # The side ROI also sees the distant rim. Keep only the neighbourhood of the head click.
        xyz = np.asarray(xyz)
        nearby = xyz[np.linalg.norm(xyz[:, :2]-center[:2], axis=1) < 44]
        lo, hi = np.percentile(nearby, [1, 99], axis=0)
        pick = np.r_[(lo+hi)[:2]/2, hi[2]-16]
        width = hi[1]-lo[1]
        args = dict(frame_id=frame, xyz_mm=pick.tolist(), rpy_deg=[0, 0, 0], opening_mm=74,
                    expected_width_mm=width)
        for extra in ({}, {'arm': 'left'}):
            rejected = http.post('/api/evaluate_grasp', json={**args, **extra}).json()
            assert rejected['code'] == 'GRIPPER_CLEARANCE' and '掌部' in rejected['message']
            assert rejected['failed_index'] is None and not rejected['steps']
        evaluated = cli(http, 'evaluate-grasp', '--frame-id', frame, '--arm', 'right', '--xyz', *pick,
                        '--rpy', 0, 0, 0, '--opening', 74, '--width', width)
        assert evaluated['grasp']['excluded_arm_samples'] > 0 and evaluated['selected_arm'] == 'right'
        actions = [line((pick+[0, 0, 72]).tolist()), dict(type='gripper', action='set', opening_mm=74),
                   line(pick.tolist()), close(width), line((pick+[0, 0, 95]).tolist())]
        result = cli(http, 'execute-program', '--arm', 'right', '--frame-id', frame,
                     '--actions', json.dumps(actions))
        assert result['ok'] and result['steps'][3]['jaw_mm'] == pytest.approx(width, abs=6)
        assert result['grasp']['excluded_arm_samples'] > 0
    # Independent post-run oracle, never used for targeting.
    record = json.loads(next((tmp_path/'episodes').glob('*.json')).read_text(encoding='utf8'))
    last = record['steps'][-1]
    def height(state):
        return next(o['xyz_mm'][2] for o in state['objects'] if o['id'] == 'orange_figure')
    assert height(last['after'])-height(last['before']) > 85
