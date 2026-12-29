"""Cross-check accelerated surface rejection against exhaustive oriented boxes."""
from itertools import product
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from sim.kinematics import _box_cover, _surface_guard


def test_box_cover_contains_all_corners_and_slab_seams():
    rng = np.random.default_rng(629)
    sizes = np.vstack(([.01]*3, [.5, .001, .001], rng.uniform(.0005, .18, (128, 3))))
    before = sizes.copy()
    owner, offset, reach = _box_cover(sizes)
    np.testing.assert_array_equal(sizes, before)
    for i, size in enumerate(sizes):
        ids = owner == i
        n = ids.sum()
        assert 1 <= n <= 8
        # Also exercise the edges at the slab boundaries, not just box corners.
        axes = [[-1, 1] for _ in size]
        axes[size.argmax()] = np.linspace(-1, 1, n+1)
        points = np.vstack((list(product(*axes)), rng.uniform(-1, 1, (50, 3)))) * size
        distances = np.linalg.norm(points[:, None, :] - offset[ids], axis=-1)
        assert (distances <= reach[ids]).any(axis=1).all()


@pytest.mark.parametrize('carrying', [False, True])
def test_surface_guard_matches_exhaustive_boxes_in_world_and_moving_frames(carrying):
    rng = np.random.default_rng(910)
    parts = ['link'+str(i) for i in range(1, 7)] + ['flange_link', 'gripper_base', 'shank1', 'shank2']
    arms = ('left', 'right')
    if carrying:
        parts += ['base_link', 'riser']
    names = [arm+'_'+part for arm in arms for part in parts]
    names += [arm+'_'+pad for arm in arms for pad in ('pad1', 'pad2')]
    n = len(names)
    size = rng.uniform(.002, .008, (n, 3))
    size[np.arange(n), np.arange(n) % 3] = rng.uniform(.02, .16, n)
    local = rng.uniform(-.08, .08, (n, 3))
    model = SimpleNamespace(geom=lambda name: SimpleNamespace(id=names.index(name)),
                            geom_aabb=np.hstack((local, size)))
    tcp = SimpleNamespace(xpos=np.array([-.14, .07, .24]),
                          xmat=Rotation.from_euler('xyz', [42, 90, 180], degrees=True).as_matrix())
    rotations = Rotation.random(n, random_state=rng).as_matrix()
    rotations[:3] = Rotation.from_euler('y', [[0], [90], [180]], degrees=True).as_matrix()
    centers = np.array(list(product(range(4), range(4), range(2)))[:n])*.45
    data = SimpleNamespace(geom_xmat=rotations.reshape(n, 9),
                           geom_xpos=centers - np.einsum('ijk,ik->ij', rotations, local),
                           site=lambda name: tcp)
    payload = SimpleNamespace(arm='left') if carrying else None
    ignore = ('right',) if carrying else ()
    margin = size + .0005

    def check(world):
        points = (world-tcp.xpos) @ tcp.xmat if carrying else world
        guard = _surface_guard(model, arms, cKDTree(points), payload=payload, pad_contacts=ignore)
        hit = guard(data)
        for i, name in enumerate(names):
            if carrying and name in ('right_pad1', 'right_pad2'):
                continue
            inside = (np.abs((world-centers[i]) @ rotations[i]) <= margin[i]).all(axis=1)
            if not inside.any():
                continue
            assert hit and hit.code == 'OBSTACLE_COLLISION'
            assert hit.collision['parts'] == [name, 'left_payload' if carrying else 'RGB-D']
            found = np.asarray(hit.collision['xyz_mm'])
            assert np.any((np.abs(world[inside]*1000 - found) <= .00501).all(axis=1))
            return
        assert hit is None

    check(np.empty((0, 3)))
    check(centers + 10)
    check(centers[::-1])  # first collision follows the original link order
    for i in range(n):
        corner = rng.choice([-1, 1], 3) * margin[i]
        for fraction in (.99999999, 1.00000001):
            check(centers[i:i+1] + (corner*fraction) @ rotations[i].T)
        # Sparse interior points, and then only neighbours inside a sphere
        # but outside the true box. No point thinning is allowed.
        cloud = rng.uniform(-1.5, 1.5, (35, 3)) * margin[i]
        check(centers[i] + cloud @ rotations[i].T)
        outside = (abs(cloud) > margin[i]).any(axis=1)
        check(centers[i] + cloud[outside] @ rotations[i].T)
