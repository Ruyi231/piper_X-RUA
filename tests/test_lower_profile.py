"""Rotation of a supported grasp is not evidence for a second surrounding rim."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from sim.kinematics import ObservedWorld
from sim.payload import _radial_coverage
from tests import benchmark_unseen as blind
from tests.rua_trials import OfflineRobot
from tests.test_payload import frames


def _walls(half_x, half_y, low, high):
    def face(span, offset):
        x, z = np.mgrid[-span:span+1:2, low:high+1:2]
        return np.column_stack((x.ravel(), np.full(x.size, offset, dtype=float), z.ravel()))

    a = face(half_x, half_y)
    b = face(half_y, half_x)[:, [1, 0, 2]]
    return np.unique(np.vstack((a, a*[1, -1, 1], b, b*[-1, 1, 1])), axis=0)


def _check(profile, yaw, *, tilt=0):
    data = frames()
    tcp = data.site('left_tcp')
    tcp.xmat = Rotation.from_euler('xz', [tilt, yaw], degrees=True).as_matrix()
    cloud = tcp.xpos*1000 + profile @ tcp.xmat.T
    world = ObservedWorld(cloud)
    detail = {}
    picked = world.pickup(data, 'left', 44., evidence=detail)
    if picked.payload:
        assert picked.payload.tree.n == len(cloud) and not len(picked.points)
    else:
        np.testing.assert_allclose(world.points*1000, cloud, atol=1e-12)
    return detail.get('reason')


def test_lower_profile_never_depends_on_world_sector_phase():
    walls = _walls(36, 22, -20, 16)
    outcomes = {_check(walls, yaw) for yaw in np.arange(-90., 90., 5.)}
    assert outcomes == {None}


def test_angular_sweep_matches_all_distinct_histograms():
    rng = np.random.default_rng(8129)
    for size in [12, 27, 33, 42, 65, 115]:
        for _ in range(24):
            rays = rng.uniform(0, rng.uniform(6., 12.), size)
            # Include repeated rays and simultaneous boundary crossings.
            rays[::5] = np.rint(rays[::5]) % 12.
            cut = np.unique(np.r_[0., rays % 1., 1.])
            phases = (cut[1:]+cut[:-1])/2
            expected = any(np.count_nonzero(np.bincount(((rays-p) % 12.).astype(int)) >= 3) >= 9
                           for p in phases)
            for yaw in (0., rng.uniform(-np.pi, np.pi)):
                angle = yaw + rays*(np.pi/6)
                assert _radial_coverage(np.cos(angle), np.sin(angle)) == expected


@pytest.mark.parametrize('fault', ('rim', 'lip', 'gap', 'one_side', 'replay', 'tilt'))
def test_uncertain_lower_surface_is_not_assigned_to_the_wrist(fault):
    walls = _walls(36, 22, -20, 16)
    x, y, z = walls.T
    if fault == 'rim':
        # A broad lower lip joined to the observed upper faces.
        walls = np.vstack((walls, *[_walls(36, radius, -20, -16) for radius in (24, 26, 28, 30)]))
    elif fault == 'lip':
        walls[(z < -14) & (y > 20), 1] += .8
    elif fault == 'gap':
        walls = walls[(abs(x) > 14) | (z < -14) | (z > -6)]
    elif fault in ('one_side', 'replay'):
        walls = walls[(y < 0) | (abs(x) > 14) | (z > -6)]
        if fault == 'replay':
            line = np.array([[0., 22., h] for h in np.arange(-20, -4, .25)])
            walls = np.vstack((walls, np.repeat(line, 50, axis=0)))
    reasons = {_check(walls, yaw, tilt=8 if fault == 'tilt' else 0) for yaw in (0, 9, 15, 64, 88)}
    assert reasons == {'surrounding_surface'}


def _grazing_face(yaw, mirror, at_floor, fault=None):
    """Calibrated opposing views; one physical pixel spans more than one Z bin."""
    from sim.perception import point_cloud
    data = frames()
    tcp = data.site('left_tcp')
    tcp.xmat = rot = Rotation.from_euler('z', yaw, degrees=True).as_matrix()
    if at_floor:
        tcp.xpos[2] = .03605 if fault == 'table' else .03625
    walls = _walls(36, 22, -35 if at_floor else -36, 16)
    walls = walls[(walls[:, 1] < 20) | (abs(walls[:, 0]) > 16)]
    focal = 200/1.5 * (-1 if mirror else 1)
    pitch = 7. if fault == 'steep' else 5.5
    views = []
    for sign in (1, -1):
        mat = np.eye(4)
        mat[:3, :3] = rot @ np.array([[-sign, 0, 0], [0, 0, -sign], [0, -1, 0]])
        mat[:3, 3] = tcp.xpos + rot[:, 1]*sign*.222
        d = np.full((9, 25), .200)
        k = [[focal, 0, 12], [0, 200/pitch, 8/pitch], [0, 0, 1]]
        views.append((d, dict(K=k, T_world_cam=mat, robot_depth_m=np.zeros_like(d))))
    d, camera = views[0]
    raw = point_cloud(d, camera).reshape(-1, 3)
    xyz = np.vstack((tcp.xpos*1000 + walls @ rot.T, raw))
    if fault == 'hole':
        d[4] = 0.
    elif fault == 'robot':
        camera['robot_depth_m'][4] = d[4]
    elif fault == 'line':
        d[:, :23] = np.nan
    elif fault == 'staggered':
        # Each missing height could be crossed separately, but no native
        # strip remains unbroken across the whole profile.
        d[3, :13] = d[6, 13:] = 0.
    elif fault == 'step':
        d[4] += .0009
    elif fault == 'floor':
        d[-1] = 0.
    elif fault == 'repeat':
        views[1] = views[0]
    elif fault == 'contradiction':
        views[1][0][:] = .300
    elif fault == 'no_views':
        views.clear()
    world = ObservedWorld(xyz)
    world._views = tuple(views[::-1] if mirror else views)
    evidence = {}
    picked = world.pickup(data, 'left', 44., evidence=evidence)
    if picked.payload:
        # A bottom pixel below the table filter only corroborates the profile.
        assert picked.payload.tree.n == len(world.points) and not len(picked.points)
        assert len(world.points) == len(xyz) - 25*int(at_floor)
    else:
        assert picked is world
    return evidence.get('reason')


@pytest.mark.parametrize('yaw', [0, 13, 86, -110])
@pytest.mark.parametrize('mirror', [False, True])
@pytest.mark.parametrize('at_floor', [False, True])
def test_missing_metric_band_must_have_adjacent_native_rays(yaw, mirror, at_floor):
    assert _grazing_face(yaw, mirror, at_floor) is None


@pytest.mark.parametrize('fault', ['hole', 'robot', 'line', 'step', 'floor', 'repeat',
                                   'contradiction', 'no_views', 'steep', 'staggered', 'table'])
def test_invalid_profile_evidence_does_not_reclassify_obstacles(fault):
    for mirror in (True, False):
        for yaw, at_floor in ((33, True), (-143.5845446940782, False)):
            if not at_floor and fault in ('floor', 'table'):
                continue
            assert _grazing_face(yaw, mirror, at_floor, fault) == 'surrounding_surface'


def test_depth_only_reobservation_and_return_after_oblique_grasp():
    robot = OfflineRobot()
    try:
        frame, image = blind._place(robot, **list(blind.cases(80947, 11))[-1])
        initial = robot.data.joint('object').qpos[:3].copy()
        result, lifted = {}, []
        result['code'] = blind.run_case(robot, frame, image, result,
                                        lambda: lifted.append(robot.data.joint('object').qpos[2]))
        blind._score(robot, initial, lifted, result)
        assert result['code'] == 'OK', result
    finally:
        robot.close()
