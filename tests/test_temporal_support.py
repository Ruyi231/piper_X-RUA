"""Newly occupied rays are evidence for re-registration, never a clearance mask."""
from dataclasses import replace

import numpy as np
import pytest
from scipy.spatial import cKDTree

from sim import depth_evidence as evidence
from tests import benchmark_unseen as blind
from tests.rua_trials import OfflineRobot
from tests.test_optical_fringe import _grazing


def _view(x=0., *, mirrored=False):
    pose = np.eye(4)
    pose[0, 3] = x
    image = np.full((64, 80), .65)
    k = np.array([[-500. if mirrored else 500., 0., 40.], [0., 500., 32.], [0., 0., 1.]])
    return image, dict(K=k, T_world_cam=pose, robot_depth_m=np.full_like(image, np.nan))


@pytest.mark.parametrize('mirror', (True, False))
def test_lift_witness_is_compact_immutable_and_requires_a_clear_old_neighborhood(mirror):
    a, b = _view(mirrored=mirror), _view(.032, mirrored=mirror)
    xyz = np.array([[-.004, 0., .5], [0., 0., .5], [.014, 0., .5],
                    [0., 0., -.1], [1., 0., .5], [0., 0., .64]])
    # No support in B. A has a nearer surface adjacent to the right test
    # pixel and one missing pixel in a different footprint.
    b[0][:] = .4
    a[0][32, 25 if mirror else 55] = .5
    a[0][32, 46 if mirror else 36] = np.nan
    old = evidence.freeze_ranges([a, b])
    assert len(old) == 2 and all(z.shape == (16, 20) and z.dtype == np.uint16 for z, _ in old)
    assert not any(z.flags.writeable for z, _ in old)
    assert not evidence.freeze_ranges([a, a]) and not evidence.freeze_ranges([])
    a[0][:] = 1.
    a[1]['T_world_cam'][0, 3] = 10.
    np.testing.assert_array_equal(evidence.appeared(old, xyz), [False, True, False, False, False, False])


@pytest.mark.parametrize('fault', ('none', 'stale', 'repeated', 'veto', 'hole', 'robot',
                                    'mask', 'duplicate', 'step', 'projection'))
def test_new_obstacle_or_a_replayed_pixel_cannot_supply_temporal_evidence(fault):
    a, b = _view(), _view(.034)
    if fault == 'stale':
        a[0][:] = b[0][:] = .5
    old = evidence.freeze_ranges([a, b])
    a[0][:] = np.nan
    b[0][:] = .4
    x = np.array([0., .001, .002])
    xyz = np.column_stack((x, np.zeros_like(x), np.full_like(x, .5)))
    a[0][32, 40:43] = .5
    support = xyz[1:]
    if fault == 'repeated':
        b = a
    if fault == 'veto':
        b[0][:] = .6
    if fault == 'hole':
        a[0][32, 41] = np.nan
    if fault == 'robot':
        a[1]['robot_depth_m'][32, 40] = .5
    if fault == 'mask':
        a[1]['robot_depth_m'][32, 41] = .5
    if fault == 'duplicate':
        support = np.repeat(xyz[1:2], 100, axis=0)
    if fault == 'step':
        support = xyz[1:] * (1.024)
        a[0][32, 41:43] = .512
    if fault == 'projection':
        xyz[0, 0] += .0004
    verified = evidence.motion_supported(old, [a, b], xyz[:1], support)
    assert bool(verified) == (fault == 'none')


def test_sparse_anchor_or_parallel_plane_is_not_a_moving_strip():
    from sim.payload import _supported_transition
    g = np.mgrid[-6:7:2, -6:7:2].reshape(2, -1).T
    plane = np.column_stack((g*.001, np.full(len(g), .5)))
    pt = np.array([[0., 0., .5]])
    assert _supported_transition(cKDTree(plane), pt)
    for wrong in (plane+[0., 0., .001], np.repeat(plane[:7], 20, axis=0)):
        assert not _supported_transition(cKDTree(wrong), pt)


@pytest.mark.parametrize('fault', ['gap', 'mask', 'step', 'contradiction', 'one', 'unregistered',
                                   'no_anchor_camera', 'replayed_anchor', 'replayed_camera', 'line',
                                   'loose', 'loose_single'])
def test_empty_history_does_not_override_unsupported_or_conflicting_measurements(fault):
    data, world, held, edge = _grazing(fault)
    old = evidence.freeze_ranges([(np.full_like(depth, .9), p) for depth, p in world._views])
    result = world.resume(data, replace(held, before=old))
    assert result.tree.query(edge)[0].max() < 1e-12


def test_anchor_ranges_never_translate_or_expand_when_the_holder_changes():
    from sim.payload import Payload
    from tests.test_payload import frames, surface
    data = frames()
    before = evidence.freeze_ranges([_view(), _view(.04)])
    held = Payload.bind(data, 'left', surface()/1000, before=before)
    again = held.refreshed(data, held.points_at(data)).rebind(data, 'right')
    assert again.before is before and again.anchor == held.tree.n
    np.testing.assert_allclose(again.points_at(data)[:again.anchor], held.points_at(data), atol=1e-12)


@pytest.mark.parametrize('seed,idx', [(80947, i) for i in (1, 2, 3, 5)] + [(70613, 4)])
def test_cross_segment_reobservation_of_disconnected_returns(seed, idx):
    """One policy, one close: tilted, fragmented and partly occluded samples."""
    setup = list(blind.cases(seed, idx+1))[idx]
    robot = OfflineRobot()
    try:
        frame, image = blind._place(robot, **setup)
        initial = robot.data.joint('object').qpos[:3].copy()
        record, lifted = {}, []
        record['code'] = blind.run_case(robot, frame, image, record,
                                        lambda: lifted.append(robot.data.joint('object').qpos[2]))
        blind._score(robot, initial, lifted, record)
        assert record['code'] == 'OK', record
    finally:
        robot.close()
