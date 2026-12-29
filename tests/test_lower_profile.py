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
