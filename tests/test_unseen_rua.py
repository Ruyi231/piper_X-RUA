"""Anonymous depth returns only: no assets, robot, rendering or HTTP."""
from dataclasses import replace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from sim import perception, surface_grasps
from sim.grasp_suggestions import suggest
from sim.region_profile import summarize


def _depth(seed):
    """A long visible section with two unrelated jagged ends and missing rays."""
    rng = np.random.default_rng(seed)
    y, x = np.mgrid[-40:41, -60:61]
    length, radius = rng.integers([36, 7], [45, 16])
    knots = np.linspace(-radius, radius, 7)
    left, right = [np.interp(y, knots, rng.uniform(0, 12, len(knots))) for _ in range(2)]
    outline = (x >= left-length) & (x <= length-right) & (abs(y) <= radius)
    height = rng.uniform(17, 21)
    depth = np.where(outline, .48, .48+height/1000)
    missing = (rng.random(x.shape) < .12) | ((x-19)**2+(y+3)**2 < 5**2)
    depth[missing & (x*x+y*y > 4)] = np.nan

    pose = np.eye(4)
    yaw = Rotation.from_euler('z', rng.uniform(-np.pi, np.pi))
    pose[:3, :3] = yaw.as_matrix() @ np.diag([1., -1., -1.])
    pose[:3, 3] = rng.uniform([-.16, -.22, .52], [.16, .22, .58])
    # An off-axis crop, with mirroring encoded in the focal length only.
    k = np.array([[-320., 0., 53.5], [0., 320., 43.5], [0., 0., 1.]])
    return depth, dict(K=k, T_world_cam=pose)


def _measure(depth, camera):
    cloud = perception.point_cloud(depth, camera)
    v, u = np.array(depth.shape)//2
    segment = perception.segment(cloud, (u, v))
    profile = summarize(segment, cloud[v, u])
    assert not profile['low_evidence']
    return segment, profile


@pytest.mark.parametrize('seed', [141, 152, 163, 174, 185, 196])
def test_unseen_sections_recover_metric_width_without_a_pose_or_width_hint(seed):
    depth, camera = _depth(seed)
    segment, profile = _measure(depth, camera)
    rows = suggest(segment, profile)
    assert rows

    # Independent ruler: distance between observed pixel rows on the same
    # depth plane, not an object dimension or a world-axis bounding box.
    v, u = np.nonzero(segment.mask)
    observed = np.median(depth[v, u])
    pitch = observed*1000/camera['K'][1, 1]
    span = np.ptp(v)*pitch
    pose = camera['T_world_cam']
    anchor = (np.array(profile['anchor_mm'])/1000-pose[:3, 3]) @ pose[:3, :3]
    np.testing.assert_allclose(camera['K'] @ anchor/observed, [60, 40, 1])
    normal = pose[:3, 1]
    matched = []
    for row in rows:
        rotation = Rotation.from_euler('xyz', row['rpy_deg'], degrees=True)
        if abs(rotation.as_matrix()[:, 1] @ normal) < np.cos(np.deg2rad(2)):
            continue
        check = perception.evaluate_grasp([(depth, camera)], row['xyz_mm'], rotation, row['opening_mm'])
        assert check['width_source'] == 'rgbd'
        matched.append((row['expected_width_mm'], check['width_mm']))
    # Jaw reversal, approach, position and ordering are intentionally free.
    assert matched, rows
    np.testing.assert_allclose(matched, span, atol=2.)


def test_missing_contact_regions_are_not_completed_from_distant_edges():
    depth, camera = _depth(141)
    full, profile = _measure(depth, camera)
    assert suggest(full, profile)
    # Keep a thin connected trace through the click and both broad ends.
    # No depth at either pad, even though the silhouette still looks wide.
    v, u = np.indices(depth.shape)
    depth[(abs(u-60) < 18) & (abs(v-40) > 1)] = np.nan
    partial, reduced = _measure(depth, camera)
    np.testing.assert_allclose(reduced['span_mm'], profile['span_mm'])
    assert reduced['count'] < profile['count']
    assert suggest(partial, reduced) == []


def test_uneven_shell_rechecks_new_observations_in_each_suggested_frame():
    rng = np.random.default_rng(3906)
    z, angle = np.meshgrid(np.arange(4, 47, 3), np.linspace(0, 2*np.pi, 68, endpoint=False),
                           indexing='ij')
    # An asymmetric tapered shell. Omit a sector throughout its height and
    # scatter dropouts elsewhere; do not supply the hidden surface or a mesh.
    taper = 1-.25*(z/46)**3
    xyz = np.stack((34*taper*np.cos(angle)+2*np.sin(z/9),
                    16*taper*np.sin(angle)+.04*z, z), axis=-1)
    visible = (abs(angle-2.4) > .35) & (rng.random(angle.shape) > .15)
    rotation = Rotation.from_euler('z', rng.uniform(-np.pi, np.pi))
    points = rotation.apply(xyz[visible])+[81., -113., 27.]
    segment = perception.Segment(points, visible, 27., 27., np.empty((0, 3)))
    profile = summarize(segment, points[0])
    rows = suggest(segment, profile)
    assert rows

    # Challenge the actual output poses, not a fixture pose. A new patch
    # through an open finger must invalidate that hypothesis in both checks.
    patches = []
    for i, row in enumerate(rows):
        rot = Rotation.from_euler('xyz', row['rpy_deg'], degrees=True)
        half = row['opening_mm']/2
        side = (-1)**i*(half+4)
        patch = rot.apply([[x, side, z] for x in (-4, 4) for z in (-4, 4)])+row['xyz_mm']
        patches.append(patch)
        with pytest.raises(perception.ClearanceError) as caught:
            perception.evaluate_grasp([(None, {})], row['xyz_mm'], rot, row['opening_mm'],
                                      row['expected_width_mm'], cloud=(np.vstack((points, patch)), 0))
        detail = caught.value.detail
        assert detail['part'] == 'pad' and detail['samples'] == len(patch)
        # The clearance diagnostic reports both frames to 0.01 mm.
        np.testing.assert_array_equal(detail['xyz_mm'], patch.mean(0).round(2))
        bounds = np.array([[-4., side, -4.], [4., side, 4.]])
        np.testing.assert_array_equal(detail['tcp_bounds_mm'], bounds.round(2))

    blocked = replace(segment, obstacles=np.vstack(patches))
    for row in suggest(blocked, profile):
        rot = Rotation.from_euler('xyz', row['rpy_deg'], degrees=True)
        x, y, z = rot.inv().apply(blocked.obstacles-row['xyz_mm']).T
        pad_center = row['opening_mm']/2+4
        in_pad = (abs(x) < 12) & (abs(z) < 10) & (abs(abs(y)-pad_center) < 4)
        assert np.count_nonzero(in_pad) < 3, row


def test_repeated_single_return_cannot_restore_an_occluded_jaw():
    segment, _ = _measure(*_depth(141))
    points = segment.points
    options = surface_grasps.propose(segment, segment.obstacles)
    supported = [g for g in options if surface_grasps.closing_risk(points, g) is None]
    assert supported
    grasp = supported[0]
    x, y, z = ((points-grasp.xyz) @ grasp.rotation.as_matrix()).T
    hidden = (abs(x) <= 12) & (abs(z) <= 10) & (y > 0)
    last = np.flatnonzero(hidden)[y[hidden].argmax()]
    hidden[last] = False
    mask = segment.mask.copy()
    mask[segment.mask] = ~hidden
    # Repeated readings do not add coverage. Check both the pose-level
    # diagnosis and the public suggestions on a freshly measured profile.
    for copies in (1, 4):
        partial = np.vstack((points[~hidden], np.tile(points[last], (copies-1, 1))))
        sample = replace(segment, points=partial, mask=mask)
        profile = summarize(sample, partial[0])
        assert not profile['low_evidence']
        risk = surface_grasps.closing_risk(partial, grasp)
        assert (risk, suggest(sample, profile)) == ('uncertain_width', []), copies


@pytest.mark.parametrize('width_hint', [None, 36.])
def test_duplicate_pixel_cannot_verify_an_explicit_pose(width_hint):
    # Repeated records plus sub-mm jitter are not six independent cells.
    orientation = Rotation.from_euler('xyz', [14., 9., -52.], degrees=True)
    center = np.array([40., -123., 75.])
    patch = np.tile([1., 18., 2.], (100, 1)) + np.random.default_rng(631).uniform(-.08, .08, (100, 3))
    cloud = orientation.apply(patch)+center
    with pytest.raises(perception.VisionError) as exc:
        perception.evaluate_grasp([(None, {})], center, orientation, 70., width_hint, cloud=(cloud, 0))
    assert exc.value.code == 'NO_GRASP'

    # The same weak evidence in the palm remains a veto, never free space.
    hits = orientation.apply(patch+[0, 0, 80])+center
    with pytest.raises(perception.ClearanceError) as blocked:
        perception.evaluate_grasp([(None, {})], center, orientation, 70., 36., cloud=(hits, 0))
    assert blocked.value.detail['samples'] == len(hits)


@pytest.mark.parametrize('mirror', [1, -1])
def test_close_view_distinguishes_resolved_pixels_from_replayed_specks(mirror):
    # A small but spatially resolved patch fits in only four coarse voxels.
    # This checks optical presence with an externally supplied width only.
    depth = np.full((5, 5), .4)
    pose = np.eye(4)
    pose[2, 3] = -.4
    camera = dict(K=[[mirror*1000., 0, 2], [0, 1000., 2], [0, 0, 1]], T_world_cam=pose)
    xyz = perception.point_cloud(depth, camera).reshape(-1, 3)
    assert len(perception.spatial_samples(xyz)) < 6

    def verify(*views, width=34., cloud=None):
        return perception.evaluate_grasp(views, np.zeros(3), Rotation.identity(), 62., width, cloud=cloud)

    result = verify((depth, camera))
    assert result['visible_samples'] >= 6 and result['width_source'] == 'hint'
    assert result['visible_y_span_mm'] == pytest.approx(1.6)
    # The same tiny patch cannot establish an inferred width. Points without
    # their original rays and multiple copies of an incomplete view do not
    # become a resolved optical surface.
    with pytest.raises(perception.VisionError, match='缺少可见'):
        verify((depth, camera), width=None)
    with pytest.raises(perception.VisionError, match='缺少可见'):
        verify((None, {}), cloud=(np.tile(xyz, (5,1)), 0))
    depth[1:4] = np.nan
    depth[:, 1:4] = np.nan
    with pytest.raises(perception.VisionError, match='缺少可见'):
        verify((depth, camera), (depth, camera))
    line = np.full((12, 12), np.nan)
    np.fill_diagonal(line, .4)
    with pytest.raises(perception.VisionError, match='缺少可见'):
        verify((line, camera))
