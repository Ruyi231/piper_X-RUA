"""Cross-segment evidence, not a tolerance increase or obstacle deletion."""
import numpy as np
import pytest
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from sim.kinematics import ObservedWorld, measured_fk
from sim.payload import Payload
from tests.rua_trials import OfflineRobot
from tests.test_analyze_region import analyze
from tests.test_contact_roles import _lift, _place
from tests.test_payload import frames
from tests.test_segmented_program import photo, segment


def _grazing(fault=None, *, mirrored=False, yaw=0):
    """A tilted depth image sampled every ~5.4 mm across and ~2.2 mm along a strip.

    In the current image the narrow strip is optically continuous but not
    joined to the visible core by the 4 mm metric graph. Neither the gripper
    nor a simulated object supplies identity information.
    """
    data = frames()
    position = data.site('left_tcp').xpos
    z = Rotation.from_euler('z', yaw, degrees=True).as_matrix()
    k = np.array([[-500. if mirrored else 500., 0., 12.], [0., 225., 12.], [0., 0., 1.]])
    t = np.eye(4)
    t[:3, :3] = z @ np.diag([1., -1., -1.])
    t[:3, 3] = position+[0., 0., .5]
    depth = np.full((25, 25), np.nan)
    robot = np.full_like(depth, np.inf)

    def rays(u, v, extra=0.):
        u, v = np.broadcast_arrays(u, v)
        raw = np.column_stack(((u.ravel()-12)/k[0, 0], (v.ravel()-12)/225, np.ones(u.size)))
        lengths = .5/(1-5.25*(u.ravel()-12)/500.) + extra
        return (raw*lengths[:, None]) @ t[:3, :3].T+t[:3, 3], lengths

    u, v = np.mgrid[8:13, 7:18]
    core, a = rays(u, v)
    depth[v, u] = a.reshape(u.shape)
    # More returns on the main surface from another baseline, ending at u=12.
    extra, _ = rays(*np.mgrid[8:12:.25, 7:18])
    main = np.vstack((core, extra))
    edge, b = rays(13, [11, 12, 13], .001 if fault == 'step' else 0.)
    depth[11:14, 13] = b
    # One real sample on the edge, plus a dense independent plane at pickup.
    old_edge, _ = rays(13, 11)
    anchor = np.vstack((main, old_edge))
    if fault in ('loose', 'loose_single'):
        # Every edge pixel has an anchor within 4 mm, but the nearest
        # pickup support is not exact. The current image has no support.
        extra, _ = rays(12.3, np.arange(7, 18))
        anchor = np.vstack((main, extra))
        depth[:, 12] = np.nan
        if fault == 'loose_single':
            edge = np.repeat(edge[-1:], 20, axis=0)
    eyes = np.array([[0., 0., .5], [0., .45, .33]])
    if fault == 'no_anchor_camera':
        eyes = None
    if fault == 'replayed_anchor':
        eyes[1] = eyes[0]
    if fault == 'line':
        # Repeating one line of points is not 2-D support.
        anchor = np.vstack((core[u.ravel() < 12], np.repeat(old_edge, 25, axis=0)))
    if fault == 'mask':
        robot[:, 12] = depth[:, 12]
    if fault == 'gap':
        depth[:, 12] = np.nan
    if fault == 'one':
        edge = np.repeat(edge[-1:], 12, axis=0)
    camera = dict(K=k, T_world_cam=t, robot_depth_m=robot)
    second = np.full_like(depth, .3)
    alternate = t.copy()
    alternate[:3, 3] += z @ [0., .01, .034]
    if fault == 'replayed_camera':
        alternate = t
    if fault == 'contradiction':
        second[:] = .7
    world = ObservedWorld(np.vstack((main, edge))*1000)
    if fault != 'unregistered':
        world._views = [(depth, camera), (second, dict(camera, T_world_cam=alternate))]
    held = Payload.bind(data, 'left', anchor, eyes=eyes)
    return data, world, held, edge


@pytest.mark.parametrize('mirror,yaw', [(False, 0), (True, 0), (False, 37), (True, -125)])
def test_registered_strip_is_held_as_measured_without_filling_the_gap(mirror, yaw):
    data, world, held, edge = _grazing(mirrored=mirror, yaw=yaw)
    after = world.resume(data, held)
    assert after.payload is not None and not len(after.points)
    assert after.payload.tree.n == len(world.points) + held.tree.n
    assert after.payload.anchor == held.tree.n and held.anchor == 0
    np.testing.assert_allclose(after.payload.tree.data[:held.tree.n], held.tree.data, atol=1e-12)
    fresh = cKDTree(after.payload.points_at(data)[held.tree.n:])
    assert fresh.query(edge)[0].max() < 1e-12


@pytest.mark.parametrize('fault', ['gap', 'mask', 'step', 'contradiction', 'one', 'unregistered',
                                   'no_anchor_camera', 'replayed_anchor', 'replayed_camera', 'line',
                                   'loose', 'loose_single'])
def test_uncorroborated_strip_stays_an_obstacle(fault):
    data, world, held, edge = _grazing(fault)
    after = world.resume(data, held)
    assert after.tree.query(edge)[0].max() < 1e-12, fault


def test_pickup_anchor_cannot_be_a_repeated_line_or_parallel_plane():
    from sim.payload import _anchored_tangents
    grid = np.mgrid[-3:4, -3:4].reshape(2, -1).T
    plane = np.column_stack((grid, np.zeros(len(grid))))*.001
    point, normal = np.zeros((1, 3)), np.array([[0., 0., 1.]])
    assert _anchored_tangents(cKDTree(plane), point, normal)
    for other in (plane+[0., 0., .0003], np.repeat(plane[:7], 200, axis=0)):
        assert not _anchored_tangents(cKDTree(other), point, normal)


@pytest.mark.parametrize('bracket', [False, True])
def test_curved_strip_needs_unbroken_measured_rays_and_two_primary_pixels(bracket):
    from sim.depth_evidence import adjacent_silhouette
    d = np.full((18, 20), np.nan)
    k = np.array([[500., 0., 10.], [0., 500., 9.], [0., 0., 1.]])
    cam = dict(T_world_cam=np.eye(4), K=k, robot_depth_m=np.zeros_like(d))
    t = np.eye(4)
    t[2, 3] = -.05
    views = [(d, cam), (np.full_like(d, .3), dict(cam, T_world_cam=t))]

    def point(du, z):
        d[9, 10+du] = z
        return np.array([[du*z/500., 0., z]])

    edge = point(0, .5)
    if bracket:
        body = np.vstack((point(-1, .507), point(1, .493)))
        ray = body[:0]
    else:
        body = np.vstack((point(2, .492), point(3, .4885)))
        ray = point(1, .4955)
        assert not adjacent_silhouette(views, edge, body, registered=body[:0])
    assert adjacent_silhouette(views, edge, body, registered=ray)
    assert not adjacent_silhouette(views, edge, body[:1], registered=ray)
    cam['robot_depth_m'][9, 11] = d[9, 11]
    assert not adjacent_silhouette(views, edge, body, registered=ray)
    cam['robot_depth_m'][9, 11] = 0.
    d[9, 11] = np.nan
    assert not adjacent_silhouette(views, edge, body, registered=ray)


@pytest.mark.parametrize('reverse', [True, False])
def test_one_convenient_return_in_a_voxel_cannot_hide_a_second_obstacle(reverse):
    data = frames()
    x, y = np.mgrid[-12:1, -8:9]
    plane = np.column_stack((x.ravel(), y.ravel(), np.full(x.size, 60.)))
    anchor = Payload.bind(data, 'left', np.vstack((plane, [3.2, 0., 60.]))/1000)
    # Both rays occupy one new voxel. Only the first is within 2 mm.
    pair = np.array([[5.1, 0., 60.], [5.6, 0., 60.]])
    world = ObservedWorld(np.vstack((plane, pair[::-1] if reverse else pair)))
    after = world.resume(data, anchor)
    assert after.payload is not None
    assert after.tree.query(pair/1000)[0].max() < 1e-12
    hit = after.payload.check_environment(after, np.array([.003, 0., .06]), np.eye(3))
    assert hit and hit.code == 'OBSTACLE_COLLISION'


@pytest.mark.parametrize('x,y,angle', [(-51, 96, 29), (27, -148, -21)])
def test_new_photo_after_lift_confirms_a_fragment_but_not_a_foreign_obstacle(x, y, angle):
    robot = OfflineRobot()
    try:
        frame, image = _place(robot, x, y, angle)
        arm, pickup, uv = _lift(image)
        scan = analyze(robot, frame['frame_id'], uv, scan='always', arm=arm)
        assert scan.ok, scan
        frame = dict(frame_id=scan.inspection['frame_id'])
        check = segment(robot, frame, pickup, compare=True).evaluations[0]
        assert check['ok'] and check['grasp']['payload']['mode'] == 'tracked'
        result = segment(robot, frame, pickup)
        assert result.ok and result.grip_state[arm] == 'holding'
        fresh = photo(robot)
        view = robot.skill_views(fresh['frame_id'], program=True)
        sample = robot.sample_joints()
        anchor, fk = sample.carry.payload, measured_fk(sample.positions)
        world = ObservedWorld.from_views(view)
        bare = ObservedWorld(world.points*1000)
        # The point list alone is ambiguous. It must not become permission.
        unknown = bare.resume(fk, anchor)
        pose = fk.site(arm+'_tcp')
        axes = pose.xmat.reshape(3, 3)
        assert unknown.payload.check_environment(unknown, pose.xpos, axes).code == 'OBSTACLE_COLLISION'
        verified = world.resume(fk, anchor)
        assert verified.payload.check_environment(verified, pose.xpos, axes) is None
        # A new pixel just below the descending surface is a real obstacle.
        low = anchor.points_at(fk)
        obstacle = low[low[:, 2].argmin()] - [0., 0., .015]
        blocked = ObservedWorld(np.vstack((world.points, obstacle))*1000)
        blocked._views = world._views
        blocked = blocked.resume(fk, anchor)
        assert blocked.tree.query(obstacle)[0] < 1e-12
        hit = blocked.payload.check_environment(blocked, pose.xpos-[0., 0., .015], axes)
        assert hit and hit.code == 'OBSTACLE_COLLISION'
        landing = pickup[2]
        release = [dict(landing, target_xyz_mm=(np.array(landing['target_xyz_mm'])+[0., 0., 3.]).tolist()),
                   dict(arm=arm, type='gripper', action='open'), pickup[1]]
        check = segment(robot, fresh, release, compare=True, finish='home').evaluations[0]
        assert check['ok'], check
        result = segment(robot, fresh, release, finish='home')
        assert result.ok and result.arm_finish[arm]['status'] == 'home_verified', result
        assert robot.data.joint('object').qpos[2] == pytest.approx(.020, abs=.003)
    finally:
        robot.close()
