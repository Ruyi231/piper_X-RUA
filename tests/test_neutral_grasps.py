"""Part-neutral single-item ranking, using synthetic metric point clouds only."""
from dataclasses import replace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from sim import grasp_planner as planner, local_grasps as local, perception
from tests.test_local_grasps import _box, _segment, _wall


def _cup():
    # Long enough for both a vertical and an outward tilted handle approach.
    return np.vstack((_wall(30, 4, 64)[::2], _box(3, 5, 14, 50)+[54., 0., 0.],
                      _box(12, 5, 44, 50)+[42., 0., 0.]))


def test_fixed_view_compares_the_same_outward_tilts_without_a_bonus():
    options = planner.candidates(_cup())
    scores = {part: {round(g.rpy[1]): g.score for g in options
                     if g.part == part and round(g.rpy[2]) == 0 and round(g.rpy[1]) >= 0}
              for part in ('body', 'handle')}
    # At this yaw neither wall nor tip loses bilateral support through 40 deg.
    body, handle = scores['body'], scores['handle']
    angles = {a for a in body if a <= 40}
    assert angles == {a for a in handle if a <= 40} and len(angles) >= 3
    for a in angles - {0}:
        assert handle[a] < handle[0]
        assert handle[0]-handle[a] == pytest.approx(body[0]-body[a])


@pytest.mark.parametrize('fused', [False, True])
def test_auto_follows_clearance_but_explicit_part_is_binding(fused):
    points = _cup()
    obj = _segment(points)

    def rank(segment, part):
        if fused:
            return local.propose(segment, segment.obstacles, part, 'top')
        return planner.candidates(points, part, 'top', segment=segment)

    best = rank(obj, 'auto')[0]
    assert best.part == 'body' and best.score == rank(obj, 'body')[0].score
    handle = rank(obj, 'handle')
    assert all(g.part == 'handle' for g in handle) and best.score > handle[0].score
    # Block one finger on every diametric grip, leaving the outer tip clear.
    wall = _wall(41, 12, 64)
    blocked = replace(obj, obstacles=wall[wall[:, 0] <= 1])
    with pytest.raises(perception.VisionError) as exc:
        rank(blocked, 'body')
    assert exc.value.code == 'GRIPPER_CLEARANCE'
    alternative = rank(blocked, 'auto')[0]
    assert alternative.part == 'handle' and alternative.score == rank(blocked, 'handle')[0].score


def test_score_uses_opening_reserve_and_load_lever_not_raw_width():
    def score(width, offset=0.):
        return planner._score(1., 1., width, 0., np.array([offset, 0., 30.]), np.zeros(2), 30.)

    assert score(10) == score(60) > score(90)
    assert score(10, 45) < score(60)


def test_shortlist_is_independent_of_labels_and_enumeration_and_keeps_scores():
    options = [local.LocalCandidate('body', np.zeros(2), np.array([0., 0., z]),
                                    Rotation.from_euler('z', yaw, degrees=True), 30., 80., 60.,
                                    opening_mm=gap)
               for yaw in range(0, 90, 6) for z in (26., 32.) for gap in (42., 52.)]
    mixed = [replace(g, part='handle' if i % 3 else 'body') for i, g in enumerate(options)]

    def selected(pool):
        return [(round(g.rpy[2]), g.xyz[2], g.opening_mm, g.score) for g in local._shortlist(pool)]

    expected = selected(options)
    assert expected and all(score == 80. for *_, score in expected)
    assert selected(reversed(mixed)) == expected


def test_release_margin_depends_on_lever_not_label():
    from shared.schemas import GraspOptions
    from sim.skill_executor import _actions

    def height(label, offset):
        g = planner.Candidate(label, np.zeros(2), np.array([offset, 0., 30.]),
                              Rotation.identity(), 15., 70., 55.)
        actions = _actions(GraspOptions(arm='left'), g, np.array([0., -200., 6.]))
        release = [a for a in actions if a.type == 'move_arc'][-1]
        return release.target_xyz_mm[2]

    assert height('body', 45) == height('handle', 45) > height('handle', 0) == height('body', 0)
