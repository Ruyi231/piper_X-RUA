"""Synthetic, metric point clouds only: no GL, IK, robot or HTTP server."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from sim import grasp_planner, perception
from sim.local_grasps import propose


def _segment(points, support=0., rim=0.):
    return perception.Segment(points, np.ones((1, len(points)), bool), support, rim, np.empty((0, 3)))


def _box(dx, dy, bottom, top):
    x, y, z = np.mgrid[-dx:dx+1:2, -dy:dy+1:2, bottom:top+1:2]
    surface = (abs(x) == dx) | (abs(y) == dy) | (z == top)
    return np.stack((x, y, z), -1)[surface].astype(float)


def _wall(radius, bottom, top):
    z, theta = np.mgrid[bottom:top+1:2, 0:2*np.pi:160j]
    return np.stack((radius*np.cos(theta), radius*np.sin(theta), z), -1).reshape(-1, 3)


def test_rotated_support_and_diverse_ranked_poses():
    origin = np.array([64., -87., 14.])
    points = Rotation.from_euler('z', 32, degrees=True).apply(_box(32, 14, 4, 56))+origin
    obj = _segment(points, 14., 44.)
    options = propose(obj, points)
    first = options[0]
    assert all(isinstance(g, grasp_planner.Candidate) and g.part == 'body' for g in options)
    assert all(a.score >= b.score for a, b in zip(options, options[1:]))
    assert first.width == pytest.approx(28., abs=.5)
    assert first.rpy == pytest.approx([0, 0, 32], abs=1.)
    assert first.center == pytest.approx(origin[:2], abs=.5)
    assert (first.support_mm, first.rim_mm, first.height) == (14., 44., 70.)
    assert len({round(g.rpy[2]) for g in options}) > 1
    assert {0, 70}.issubset({round(abs(g.rpy[1])) for g in options})
    assert len({round(g.xyz[2]) for g in options}) > 1
    assert len({round(g.opening_mm-g.width) for g in options}) > 1
    assert all(g.width+2 <= g.opening_mm <= 100 for g in options)
    assert all(g.describe()['opening_mm'] == g.opening_mm for g in options)


@pytest.mark.parametrize('strategy,allowed', [('top', {0}), ('tilted', {15, 25, 40}), ('side', {70})])
def test_strategy_and_support_plane(strategy, allowed):
    points = _box(18, 14, 4, 40)+[0, 0, 37]
    options = propose(_segment(points, 37), points, 'body', strategy)
    assert options
    for g in options:
        assert round(abs(g.rpy[1])) in allowed
        for x, z in ((12, -10), (19, 10)):
            corners = g.xyz + g.rotation.apply([[x, 0, z], [-x, 0, z]])
            assert corners[:, 2].min() >= 38.


def test_top_only_segment_and_repeated_depth_speck():
    y, x = np.mgrid[-80:81, -80:81]
    z = np.where((abs(x) <= 26) & (abs(y) <= 14), 46., 6.)
    head = np.stack((x, y, z), axis=-1)
    obj = perception.segment(head, (80, 80))
    cloud = head.reshape(-1, 3)
    best = propose(obj, cloud, strategy='top')[0]
    # A single bad return in the palm swept volume, duplicated by fusion.
    spike = np.tile(best.xyz+[0., 0., 90.], (100, 1))
    noisy = propose(obj, np.vstack((cloud, spike)), strategy='top')
    assert best.xyz[2] == pytest.approx(6+.52*40)
    assert noisy[0].width == pytest.approx(28.)
    assert noisy[0].score < best.score
    assert noisy[0].xyz == pytest.approx(best.xyz)
    # Not an infinite approach ray: a surface well above the pregrasp is fine.
    overhead = _box(10, 10, 250, 260)
    assert propose(obj, np.vstack((cloud, overhead)), strategy='top')[0].score == best.score
    with pytest.raises(perception.VisionError) as exc:
        propose(obj, np.vstack((cloud, overhead-[0, 0, 130])), strategy='top')
    assert exc.value.code == 'GRIPPER_CLEARANCE'


def test_high_grasp_and_narrow_opening_inside_a_wall():
    # The wall is NOT in Segment.obstacles. Only the full fused cloud sees it.
    points = _box(10, 10, 4, 70)
    obj = _segment(points, rim=60.)
    wall = _wall(28, 4, 60)
    options = propose(obj, np.vstack((points, wall)), strategy='top')
    assert options
    for g in options:
        assert g.xyz[2] > 60-9  # keep wider shanks above the rim
        assert g.opening_mm < g.width+22
        local = (wall-g.xyz) @ g.rotation.as_matrix()
        x, y, z = local.T
        assert not np.any((abs(x) < 12) & (z > -10) & (abs(y) > g.width/2) & (abs(y) < g.opening_mm/2+8))
    # A wall all the way to the top cannot be bypassed by narrowing the pads.
    with pytest.raises(perception.VisionError) as exc:
        propose(obj, np.vstack((points, _wall(28, 4, 80))), strategy='top')
    assert exc.value.code == 'GRIPPER_CLEARANCE'


def test_wall_inside_open_jaws_still_blocks_closure():
    # At the nominal 42 mm opening this entire ring lies BETWEEN the fingers.
    # Looking at open-jaw descent alone would accept a grasp through the wall.
    points = _box(10, 10, 4, 40)
    obj = _segment(points)
    assert propose(obj, points, strategy='top')[0].opening_mm == pytest.approx(42.)
    with pytest.raises(perception.VisionError) as exc:
        propose(obj, np.vstack((points, _wall(18, 4, 40))), strategy='top')
    assert exc.value.code == 'GRIPPER_CLEARANCE'


def test_local_band_avoids_wide_base():
    points = np.vstack((_box(54, 54, 4, 20), _box(24, 13, 22, 62)))
    best = propose(_segment(points), points, strategy='top')[0]
    assert best.width == pytest.approx(26., abs=1.)
    assert best.xyz[2] > 30.


def test_explicit_handle_is_outside_wall_and_never_falls_back():
    wall = _wall(30, 4, 64)
    tip = _box(3, 5, 14, 50)+[46., 0., 0.]
    bridge = _box(9, 5, 44, 50)+[39., 0., 0.]
    rotation = Rotation.from_euler('z', -58, degrees=True)
    center = [90., -22., 0.]
    points = rotation.apply(np.vstack((wall, bridge, tip)))+center
    options = propose(_segment(points), points, 'handle', 'tilted', keep_upright=True)
    assert options
    for g in options:
        assert g.part == 'handle' and g.rpy[1] > 0
        assert g.center == pytest.approx(center[:2], abs=.1)
        assert g.width == pytest.approx(10., abs=1.)
        # Test both open and closed fingers, including their wider shanks.
        for half in (g.opening_mm/2, g.width/2):
            for x, y, z in ((-12, half, -10), (-19, half+2, 10)):
                corners = g.xyz + g.rotation.apply([[x, y, z], [x, -y, z]])
                assert np.linalg.norm(corners[:, :2]-g.center, axis=1).min() > 30
    # The end of this handle falls short of the shank clearance for a
    # vertical approach. A body grasp or another strategy must not leak in.
    with pytest.raises(perception.VisionError) as exc:
        propose(_segment(points), points, 'handle', 'top')
    assert exc.value.code == 'GRIPPER_CLEARANCE'
    with pytest.raises(perception.VisionError) as exc:
        propose(_segment(wall), wall, 'handle')
    assert exc.value.code == 'NO_GRASP'
    assert propose(_segment(wall), wall, 'auto')[0].part == 'body'


def test_loaded_ring_requires_upright_and_contacts_below_rim():
    points = np.vstack((_wall(32, 4, 60), _wall(30, 60, 60), _box(14, 13, 62, 90)))
    obj = _segment(points)
    with pytest.raises(perception.VisionError) as exc:
        propose(obj, points, 'body')
    assert exc.value.code == 'SEGMENTATION_FAILED'
    options = propose(obj, points, 'body', 'top', keep_upright=True)
    assert options and all(g.loaded and g.height == 90 and g.xyz[2] < 60 for g in options)
