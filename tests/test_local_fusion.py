"""Calibrated depth fixtures; no renderer, robot, or running service needed."""
import numpy as np
import pytest

from sim.local_fusion import Fusion, fuse
from sim.perception import Segment, VisionError, point_cloud, segment


def overhead(*, floor=0., wall=False):
    # Signed fx: image left is world +X. Exactly 1 mm/pixel at the target top.
    pose = np.diag([1., -1., -1., 1.])
    pose[2, 3] = .5
    camera = dict(K=[[-460., 0., 100], [0., 460., 100], [0., 0., 1.]], T_world_cam=pose)
    y, x = np.ogrid[-100:101, -100:101]
    radius = np.maximum(abs(x), abs(y))
    z = np.where(radius <= 20, 40., floor)
    if wall:
        z[radius > 80] = 0
        z[(radius <= 80) & (radius >= 74)] = 52
    return (500.-z)/1000, camera


def side():
    # +Y optical axis, pixel (60, 60) at (0, -20, 0) on the front face.
    pose = [[1, 0, 0, 0], [0, 0, 1, -.32], [0, -1, 0, 0], [0, 0, 0, 1]]
    camera = dict(K=[[300, 0, 60], [0, 300, 60], [0, 0, 1]], T_world_cam=pose)
    depth = np.full((80, 121), np.nan)
    depth[20:57, 40:81] = .3
    return depth, camera


@pytest.mark.parametrize('use_prior', [True, False])
def test_raised_floor_rim_counts_and_world_voxels(use_prior):
    head = overhead(floor=6, wall=True)
    cloud = point_cloud(*head)
    prior = segment(cloud, (100, 100)) if use_prior else None
    blank = np.full_like(head[0], np.nan), head[1]
    out = fuse(iter([head, blank, head, head, head]), cloud[100, 100], prior, voxel_mm=2.)
    assert isinstance(out, Fusion) and isinstance(out.segment, Segment)
    obj = out.segment
    assert obj.support_mm == pytest.approx(6) and obj.rim_mm == 52
    assert out.voxel_mm == 2.
    assert out.view_counts == [201**2, 0, 201**2, 201**2, 201**2]
    assert out.target_counts == [41**2, 0, 41**2, 41**2, 41**2]
    assert all(type(n) is int for n in out.view_counts+out.target_counts)
    assert len(out.points) == len(np.unique(np.floor(out.points/out.voxel_mm), axis=0))
    assert len(obj.points) < 41**2
    np.testing.assert_array_equal(obj.mask, head[0] == .46)
    np.testing.assert_allclose(obj.points[:, 2], 40.)
    np.testing.assert_allclose(obj.obstacles[:, 2], 52.)
    assert out.points[:, 2].min() == pytest.approx(0.)


def test_wrist_adds_thin_handle_without_filling_gap_or_using_prior_as_points():
    head = overhead()
    head[0][115:126, 45:80] = np.nan  # no head evidence behind an occlusion
    front = side()
    wrist, camera = side()
    wrist[:] = np.nan
    wrist[[27, 49], 81:108] = .3
    wrist[27:50, 107] = .3
    prior = segment(point_cloud(*head), (100, 100), side=point_cloud(*front))
    prior.points = np.vstack([prior.points, [0, 0, 170]])
    out = fuse([head, front, (wrist, camera)], [0, 0, 40], prior)
    assert out.target_counts == [41**2, 37*41, 75]
    assert out.segment.points[:, 2].max() == pytest.approx(40.)
    x, y, z = out.segment.points.T
    assert x.max() == pytest.approx(47.)
    assert not np.any((x > 23) & (x < 45) & (z > 13) & (z < 30))
    np.testing.assert_allclose(y[x > 21], -20.)


def test_arms_invalid_and_isolated_pixels_are_not_measurements():
    depth, camera = overhead()
    arm = np.full_like(depth, np.nan)
    arm[82:87, 80:90] = .4604
    arm[90:95, 80:90] = .4606  # foreground in front of a projected arm
    depth[95, 100:104] = [0, -1, np.nan, np.inf]
    depth[102, 102] = .35
    before = depth.copy()
    out = fuse([(depth, dict(camera, arm_depth_m=arm))], [0, 0, 40])
    assert out.target_counts == [41**2-55]
    assert out.view_counts == [depth.size-55]
    assert not out.segment.mask[82:87, 80:90].any()
    assert out.segment.mask[90:95, 80:90].all()
    assert out.points[:, 2].max() == pytest.approx(40.)
    assert out.segment.points[:, 0].max() > 19
    np.testing.assert_array_equal(depth, before)


def test_mirrored_projection_rejects_unsupported_patch_not_unknown_space():
    head = overhead()
    depth, camera = overhead()
    depth[90:110, 40:50] = .42
    depth[90:110, 150:160] = .42
    head[0][88:112, 148:162] = np.nan
    out = fuse([head, (depth, camera)], [0, 0, 40])
    assert out.view_counts[1] == depth.size-200
    assert len(out.segment.obstacles) > 0
    assert np.all(out.segment.obstacles[:, 0] < -40)
    np.testing.assert_allclose(out.segment.obstacles[:, 2], 80.)


@pytest.mark.parametrize('delta', [-.012, .012])
def test_contradictory_target_is_not_averaged_or_replaced(delta):
    head = overhead()
    second = overhead()
    second[0][80:121, 80:121] += delta
    for allow in (True, False):
        with pytest.raises(VisionError, match='矛盾'):
            fuse([head, second], [0, 0, 40], segment(point_cloud(*head), (100, 100)), allow_patch=allow)


def test_refuse_unsupported_anchor_and_merged_geometry():
    head = overhead()
    prior = segment(point_cloud(*head), (100, 100))
    for views, anchor in [([], [0, 0, 40]), ([head], [0, 0, 0]), ([head], [70, 0, 40]),
                          ([head], [np.nan, 0, 40]), ([side()], [0, -20, 40])]:
        with pytest.raises(VisionError) as exc:
            fuse(views, anchor)
        assert exc.value.code == 'SEGMENTATION_FAILED'
    head[0][100, :] = .46  # continuous bridge wider than the permitted span
    with pytest.raises(VisionError):
        fuse([head], [0, 0, 40], prior)
    for size in [0, -1, np.nan, np.inf]:
        with pytest.raises(ValueError):
            fuse([head], [0, 0, 40], voxel_mm=size)


def test_no_fallback_to_floor_or_box_rim():
    head = overhead(floor=6, wall=True)
    cloud = point_cloud(*head)
    for anchor in [cloud[100, 176], cloud[150, 100]]:
        with pytest.raises(VisionError):
            fuse([head], anchor)


def test_wrist_bridge_to_known_obstacle_is_ambiguous():
    head = overhead()
    head[0][80:121, 40:65] = .46
    head[0][80:121, 65:80] = np.nan
    prior = segment(point_cloud(*head), (100, 100))
    assert len(prior.obstacles) > 0
    wrist = np.full_like(head[0], np.nan)
    wrist[95:105, 65:80] = .46
    with pytest.raises(VisionError, match='障碍物'):
        fuse([head, (wrist, head[1])], [0, 0, 40], prior)
    from sim.region_profile import summarize_patch
    anchor = np.array([0., 0., 40.])
    out = fuse([head, head, (wrist, head[1])], anchor, prior, allow_patch=True)
    assert out.segment is None and len(out.patch) >= 25
    assert np.linalg.norm(out.patch-anchor, axis=1).max() <= 25
    assert np.linalg.norm(out.wrist_points-anchor, axis=1).max() > 25  # keep obstacles
    geometry = summarize_patch(out.patch, anchor)
    assert geometry['scope'] == 'visible_patch' and geometry['low_evidence']
    assert not geometry['instance_confirmed'] and 'height_mm' not in geometry


def test_coarser_voxels_do_not_split_continuous_face():
    head = overhead()
    out = fuse([head], [0, 0, 40], voxel_mm=3.)
    assert out.target_counts == [41**2]
    assert np.ptp(out.segment.points[:, :2], axis=0).min() > 36


def test_arm_occlusion_is_unknown_and_distant_view_does_not_contribute():
    depth, camera = overhead()
    far = camera['T_world_cam'].copy()
    far[0, 3] = .8
    hidden = np.full_like(depth, .38)
    views = [(depth, camera), (hidden, dict(camera, arm_depth_m=hidden)),
             (depth, dict(camera, T_world_cam=far))]
    out = fuse(views, [0, 0, 40])
    assert out.view_counts == [depth.size, 0, 0]
    assert out.target_counts == [41**2, 0, 0]
    assert out.points[:, 2].max() == pytest.approx(40.)
