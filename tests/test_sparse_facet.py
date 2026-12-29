"""Measured facet registration must neither guess an instance nor erase obstacles."""
from dataclasses import replace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from sim import local_fusion as lf, perception
from tests import benchmark_unseen as blind
from tests.rua_trials import OfflineRobot
from tests.test_local_fusion import overhead


def exposure(*, yaw=0., mirror=True, fault=None):
    raw, head = overhead()
    k = np.array(head['K'], float)
    if not mirror:
        k[0, 0] *= -1
    rotate = Rotation.from_euler('z', yaw, degrees=True).as_matrix()
    head['T_world_cam'][:3, :3] = rotate @ head['T_world_cam'][:3, :3]
    head['K'] = k

    def translated(mm):
        t = head['T_world_cam'].copy()
        t[:3, 3] += rotate[:, 0]*mm/1000
        intrinsics = k.copy()
        intrinsics[0, 2] += mm*np.sign(k[0, 0])
        return dict(T_world_cam=t, K=intrinsics)

    second = translated(-40.)
    wrist = translated(0. if fault == 'replay' else 40.)
    near = raw.copy()
    raw[:, 80:96] = np.nan
    raw[100, 84] = .46
    if fault == 'cluster':
        raw[101, 84] = .46
    cloud = perception.point_cloud(raw, head)
    anchor = cloud[100, 100]
    prior = perception.segment(cloud, (100, 100))
    assert len(prior.obstacles) == (2 if fault == 'cluster' else 1)
    point = cloud[100, 84]
    side = np.full_like(raw, np.nan)
    if fault == 'duplicate':
        prior = replace(prior, obstacles=np.vstack((prior.obstacles, point)))
    if fault == 'line':
        prior = replace(prior, points=cloud[100, 97:116])
    if fault == 'absent':
        raw[100, 84] = np.nan
    if fault == 'projected_robot':
        wrist['arm_depth_m'] = np.full_like(raw, np.nan)
        wrist['arm_depth_m'][100, 84] = .46
    if fault == 'lost':
        near[100, 84] = np.nan
    if fault == 'step':
        near[99:102, 83:86] += .0003
    if fault == 'edge':
        near[101, 85] += .0006
    if fault == 'crack':
        near[80:121, 91] = np.nan  # same voxel label, no connected optical patch
    if fault == 'parallel':
        near[80:121, 91:96] += .0004
    if fault == 'contradiction':
        side[98:103, 82:87] = .48
    return [(raw, head), (side, second), (near, wrist)], anchor, prior, point


@pytest.mark.parametrize('yaw', [0., 38., 123.])
@pytest.mark.parametrize('mirror', [True, False])
def test_isolated_coarse_pixel_is_resolved_only_by_a_new_dense_view(yaw, mirror):
    views, anchor, prior, ray = exposure(yaw=yaw, mirror=mirror)
    before = prior.obstacles.copy()
    result = lf.fuse(views, anchor, prior, allow_patch=True)
    assert result.segment is not None and result.patch is None
    np.testing.assert_allclose(result.confirmed_rays_mm, [ray])
    np.testing.assert_array_equal(before, prior.obstacles)
    assert np.linalg.norm(result.wrist_points-ray, axis=1).min() < 1.5
    # Association is for analysis only. No changed clearance samples.
    without_labels = lf.fuse(views, anchor)
    np.testing.assert_array_equal(result.wrist_points, without_labels.wrist_points)
    np.testing.assert_array_equal(result.points, without_labels.points)
    with pytest.raises(perception.VisionError, match='障碍物'):
        lf.fuse(views, anchor, prior)


@pytest.mark.parametrize('yaw', [0., -56.25, 75.48])
@pytest.mark.parametrize('fault', ['replay', 'duplicate', 'cluster', 'line', 'absent', 'lost',
                                   'step', 'edge', 'crack', 'parallel', 'projected_robot', 'contradiction'])
def test_contact_or_missing_depth_does_not_disprove_an_obstacle(fault, yaw):
    views, anchor, prior, _ = exposure(fault=fault, yaw=yaw)
    result = lf.fuse(views, anchor, prior, allow_patch=True)
    assert result.segment is None and result.patch is not None
    assert result.confirmed_rays_mm is None


@pytest.mark.parametrize('seed,index', [(70613, 0), (70613, 1), (314171, 17)])
def test_undersampled_surface_in_a_new_anonymous_layout(seed, index):
    robot = OfflineRobot()
    try:
        frame, image = blind._place(robot, **list(blind.cases(seed, index+1))[-1])
        arm, pickup, uv = blind._lift(image)
        result = blind.analyze(robot, frame['frame_id'], uv, arm=arm, scan='always',
                               view_yaw_deg=pickup[2]['target_rpy_deg'][2]+45.)
        assert result.ok and not result.geometry['low_evidence']
        assert result.inspection['confirmed_rays_mm']
        pickup[3]['require_tracked_payload'] = True
        row = blind._check(robot, dict(frame_id=result.inspection['frame_id']), pickup)
        assert row['ok'] and row['payload']['mode'] == 'tracked'
    finally:
        robot.close()


@pytest.mark.parametrize('seed,index,ambiguous', [(80947, 12, False), (314171, 5, True), (314171, 9, True)])
def test_new_view_is_not_automatic_permission_to_close(seed, index, ambiguous):
    robot = OfflineRobot()
    try:
        frame, image = blind._place(robot, **list(blind.cases(seed, index+1))[-1])
        arm, pickup, uv = blind._lift(image)
        result = blind.analyze(robot, frame['frame_id'], uv, arm=arm, scan='always',
                               view_yaw_deg=pickup[2]['target_rpy_deg'][2]+45.)
        assert result.ok and result.geometry['low_evidence'] is ambiguous
        if ambiguous:
            assert result.geometry['scope'] == 'visible_patch' and 'confirmed_rays_mm' not in result.inspection
            return
        # Even a verified surface must not exempt any point from clearance.
        assert result.inspection['confirmed_rays_mm']
        pickup[3]['require_tracked_payload'] = True
        row = blind._check(robot, dict(frame_id=result.inspection['frame_id']), pickup)
        assert not row['ok'] and row['code'] == 'GRIPPER_CLEARANCE'
    finally:
        robot.close()
