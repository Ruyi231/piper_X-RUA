"""Two native scanlines at a grazing angle need measured, independent support."""
import numpy as np
import pytest
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from sim.depth_evidence import freeze_ranges, visibility
from sim.kinematics import ObservedWorld
from sim.payload import Payload
from tests.test_payload import frames


def oblique(*, mirror=False, yaw=0., fault=None):
    """An anonymous patch, about 5.2 mm/pixel across and 1.4 mm/pixel along.

    The old exposure samples between today's rays. An interpolated or grown
    mask would incorrectly erase an obstacle on the outermost column.
    """
    data = frames()
    pos = data.site('left_tcp').xpos
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_euler('z', yaw, degrees=True).as_matrix() @ np.diag([1., -1., -1.])
    pose[:3, 3] = pos+[0., 0., .5]
    k = np.array([[-500. if mirror else 500., 0., 16.], [0., 360., 16.], [0., 0., 1.]])
    z = np.full((33, 33), np.nan)
    mask = np.full_like(z, np.inf)
    camera = dict(K=k, T_world_cam=pose, robot_depth_m=mask)

    def rays(cols, rows, error=0., *, expose=False):
        x, y = np.meshgrid(cols, rows)
        depth = .5/(1.-5.*x/500.)+error
        if expose:
            z[y+16, x+16] = depth
        uv = np.column_stack((x.ravel()/k[0, 0], y.ravel()/k[1, 1], np.ones(x.size)))
        return (uv*depth.reshape(-1, 1)) @ pose[:3, :3].T+pose[:3, 3]

    fixed = rays(np.arange(-6, 1), np.arange(-7, 8), expose=True)
    main = np.vstack((fixed, rays(np.arange(-6, 0)+.5, np.arange(-7, 8))))
    old = rays([.5, 1.5], np.arange(-6, 7))
    if fault == 'outside':
        old = old[::2]
    if fault == 'offset':
        old += pose[:3, 0]*.00035
    inner = rays([1], np.arange(-5, 6), expose=True)
    shift = .0006 if fault == 'step' else 0.
    outer = rays([2], np.arange(-4, 5), shift, expose=True)
    if fault == 'gap':
        z[:, 17] = np.nan
    if fault == 'mask':
        mask[:, 17] = z[:, 17]
    if fault == 'edge_mask':
        mask[16, 18] = z[16, 18]
    if fault == 'duplicated':
        outer = np.repeat(outer[3:4], 9, axis=0)
    if fault == 'row':
        z[:16, :17] = z[17:, :17] = np.nan
    if fault == 'mismatch':
        outer[3] += pose[:3, 0]*.00035
    other = pose.copy()
    other[:3, 3] += pose[:3, :3] @ [0., .009, .035]
    if fault == 'replay':
        other = pose
    views = [(z, camera), (np.full_like(z, .9 if fault == 'veto' else .3),
                           dict(camera, T_world_cam=other, robot_depth_m=np.full_like(z, np.inf)))]
    before = freeze_ranges([(np.full_like(z, .45 if fault == 'stale' else .9), c) for _, c in views])
    eyes = np.array([p[:3, 3]-pos for p in (pose, other)])
    if fault == 'mono':
        eyes[1] = eyes[0]
    anchor = Payload.bind(data, 'left', np.vstack((main, old)), eyes=eyes, before=before)
    world = ObservedWorld(np.vstack((main, inner, outer))*1000)
    world._views = views
    return data, world, anchor, outer


@pytest.mark.parametrize('mirror,yaw', [(False, 0.), (True, 0.), (True, 37.), (False, -113.)])
def test_two_disconnected_columns_have_no_metric_bridge_or_newly_interpolated_points(mirror, yaw):
    data, world, anchor, edge = oblique(mirror=mirror, yaw=yaw)
    previous = anchor.points_at(data).copy()
    distances = anchor.tree.query(edge-data.site('left_tcp').xpos)[0]
    assert np.all((distances > .002) & (distances < .004))
    after = world.resume(data, anchor)
    assert after.payload is not None and len(after.points) == 0
    assert after.payload.anchor == len(previous) and after.payload.tree.n == len(previous)+len(world.points)
    np.testing.assert_allclose(after.payload.points_at(data)[:len(previous)], previous, atol=1.e-12)
    measured = cKDTree(after.payload.points_at(data)[len(previous):])
    assert measured.query(world.points)[0].max() < 1.e-12


FAULTS = ('gap', 'mask', 'edge_mask', 'step', 'duplicated', 'outside', 'offset',
          'row', 'mismatch', 'replay', 'veto', 'stale', 'mono')


@pytest.mark.parametrize('fault', FAULTS)
def test_patch_is_kept_static_without_two_measured_directions_and_fixed_support(fault):
    data, world, anchor, edge = oblique(fault=fault)
    if fault == 'veto':
        assert visibility(world._views, edge)[1].all()
    after = world.resume(data, anchor)
    assert after.tree.query(edge)[0].max() < 1.e-12, fault


def test_a_measured_strip_does_not_clear_an_unrelated_return_on_the_next_path():
    data, world, anchor, edge = oblique(mirror=True, yaw=51.)
    obstacle = edge[3]-[0., 0., .012]
    world._index(np.vstack((world.points, obstacle)))
    scene = world.resume(data, anchor)
    assert scene.payload is not None
    np.testing.assert_allclose(scene.points, obstacle[None, :], atol=1.e-12)
    tcp = data.site('left_tcp')
    hit = scene.payload.check_environment(scene, tcp.xpos-[0., 0., .012], tcp.xmat)
    assert hit and hit.code == 'OBSTACLE_COLLISION'
    np.testing.assert_allclose(hit.collision['xyz_mm'], obstacle*1000, atol=.01)


@pytest.mark.parametrize('index', (4, 10, 16))
def test_anonymous_lift_with_a_new_exposure_and_mixed_facets(index):
    """Different anonymous layouts, the same caller. Only the scorer reads the body."""
    from tests import benchmark_unseen as blind
    robot = blind.OfflineRobot()
    try:
        frame, image = blind._place(robot, **list(blind.cases(29122026, index+1))[-1])
        initial = robot.data.joint('object').qpos[:3].copy()
        row, lifted = {}, []
        row['code'] = blind.run_case(robot, frame, image, row,
                                     lambda: lifted.append(robot.data.joint('object').qpos[2]),
                                     ordered_pair=True)
        blind._score(robot, initial, lifted, row)
        assert row['code'] == 'OK', row
    finally:
        robot.close()
