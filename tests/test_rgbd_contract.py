"""Failure at the sensor boundary must not turn into motion or false clearance."""
from threading import Event
from types import SimpleNamespace

import numpy as np
import pytest

from shared.schemas import AnalyzeRegionRequest, ProgramRequest
from sim import frame_guard, motion_program, perception
from sim.kinematics import ObservedWorld
from sim.payload import Payload
from tests.rua_trials import OfflineRobot
from tests.test_held_surface import table_views
from tests.test_payload import frames, surface
from tests.test_serial_program import line


@pytest.mark.parametrize('source', ['fixed', 'holder'])
@pytest.mark.parametrize('fault', ['skew', 'affine_k', 'ragged_k', 'mirror', 'bad_pose', 'size',
                                   'bool_mask', 'mask_shape', 'arm_mask', 'arm_side', 'reflected', 'scaled',
                                   'integer_depth', 'depth_channels', 'no_depth'])
def test_invalid_sensor_cannot_supply_obstacles_or_an_attachment(source, fault):
    views = table_views()
    depth, camera = views[0]
    pose = camera['T_world_cam']
    device = SimpleNamespace(xpos=pose[:3, 3], xmat=np.eye(3))
    data = frames()
    data.cam = lambda _: device
    if fault == 'skew':
        camera['K'][0][1] = .9  # cloud rays and reprojection would disagree
    if fault == 'affine_k':
        camera['K'][2][1] = .1
    if fault == 'ragged_k':
        camera['K'][0].pop()
    if fault == 'mirror':
        camera['mirrored'] = True
    if fault == 'bad_pose':
        pose[3, 3] = 0.
    if fault == 'reflected':
        pose[0, 0] = -1.
    if fault == 'scaled':
        pose[0, 0] = 1.005
    if fault == 'size':
        camera['height'] = depth.shape[0]-1
    if fault == 'bool_mask':
        camera['robot_depth_m'] = np.zeros_like(depth, dtype=bool)
    if fault == 'mask_shape':
        camera['robot_depth_m'] = [0.]
    if fault == 'arm_mask':
        camera['arm_depth_m'] = depth[:1]
    if fault == 'arm_side':
        camera['arm_depth_by_side'] = dict(left=depth[:1])
    if fault == 'integer_depth':
        depth = (depth*1000).astype(np.uint16)
    if fault == 'depth_channels':
        depth = depth[..., None]
        camera['robot_depth_m'] = np.zeros_like(depth)
    if fault == 'no_depth':
        depth[:] = np.nan
    views[0] = depth, camera
    with pytest.raises(perception.VisionError) as err:
        if source == 'fixed':
            ObservedWorld.from_views(views)
        else:
            before = ObservedWorld(surface())
            load = Payload.bind(data, 'left', before.points)
            before.resume(data, load, holder_view=('left', views[0]))
    assert err.value.code == 'SENSOR_ERROR'


def test_signed_focal_and_missing_depth_do_not_create_points_at_camera_origin():
    views = table_views()
    depth, camera = views[0]
    camera['mirrored'] = True
    camera['K'][0][0] *= -1
    depth[1, :4] = 0., -1., np.inf, np.nan
    frame_guard.validate_program(views)
    assert not len(ObservedWorld.from_views(views).points)
    cloud, _ = perception.masked_cloud(depth, camera)
    assert np.isnan(cloud[1, :4]).all()
    assert cloud[2, 1, 0] > cloud[2, 2, 0]


@pytest.mark.parametrize('index, value', [(0, 0.), (2, 0.), (1, -1.), (5, -1.)])
def test_coherent_lost_or_new_patch_is_stale_for_either_view(index, value):
    views = table_views()
    depth, params = views[index]
    changed = depth.copy()
    views[index] = changed, params
    changed[1:6, 2:7] = value
    with pytest.raises(perception.VisionError) as error:
        frame_guard.validate_program(views)
    assert error.value.code == 'STALE_FRAME'


def test_faults_block_before_dispatch_and_never_consume_the_reference(monkeypatch):
    robot = OfflineRobot()
    try:
        _, observed = robot.capture_observation(('head_overview', 'table_side'))
        token = observed['frame_id']
        views = robot.skill_views(token, program=True)
        req = ProgramRequest(frame_id=token, actions=[line('left', 100, 145)])
        for name in ('consume_frame', '_submit'):
            monkeypatch.setattr(robot, name, lambda *_a, **_k: pytest.fail('unsafe commit'))

        def verify():
            current = robot.verification_views(token, views)
            depth, camera = current[1]
            bad = depth.copy()
            bad[190:200, 240:270] = 0.
            current[1] = bad, camera
            return current

        rejected = motion_program.run(robot, req, Event(), views, preview=False, refresh=verify)
        assert rejected.code == 'STALE_FRAME' and not rejected.steps
        for bad in [views[:5], [None, *views[1:]], [*views[:3], (None, {}), *views[4:]]]:
            rejected = motion_program.run(robot, req, Event(), bad, preview=False, refresh=verify)
            assert rejected.code == 'SENSOR_ERROR' and not rejected.steps
        assert robot.frame_current(token)
    finally:
        robot.close()


@pytest.mark.parametrize('lost_anchor', [False, True])
def test_inspection_needs_both_an_anchor_and_an_unchanged_approach(monkeypatch, lost_anchor):
    robot = OfflineRobot()
    try:
        _, observed = robot.capture_observation(('head_overview', 'table_side'))
        token = observed['frame_id']
        views = robot.skill_views(token, program=True, moving_arm='both')
        req = AnalyzeRegionRequest(frame_id=token, target_uv=(253, 255), scan='always', arm='left')

        def refresh():
            current = robot.verification_views(token, views)
            # Not in the local click or visible from the second camera.
            if not lost_anchor:
                current[0][0][198:214, 285:301] = .14
            return current

        def capture(name):
            depth, params = robot.inspection_depth(name)
            if lost_anchor and name == 'head_overview':
                depth[255, 253] = 0.
            return depth, params

        monkeypatch.setattr(robot, '_submit', lambda *a, **k: pytest.fail('wrist moved'))
        result = motion_program.run(robot, req, Event(), views, preview=True, refresh=refresh, scan=capture)
        assert result.code == ('SENSOR_ERROR' if lost_anchor else 'STALE_FRAME')
        assert not result.steps and robot.frame_current(token)
    finally:
        robot.close()


def test_one_view_cannot_be_replayed_as_the_fixed_pair():
    views = table_views()
    views[1] = views[5] = views[0]
    with pytest.raises(perception.VisionError) as error:
        ObservedWorld.from_views(views)
    assert error.value.code == 'SENSOR_ERROR'
