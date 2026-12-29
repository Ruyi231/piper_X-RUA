"""Synthetic measured surfaces only. No robot, IK, rendering or service."""
from dataclasses import replace
import json

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from shared.schemas import EvaluateGraspsRequest
from sim import surface_grasps, perception
from sim.grasp_suggestions import suggest
from sim.region_profile import summarize, summarize_patch
from tests.test_local_grasps import _box, _segment, _wall


def test_rotated_measurement_gives_diverse_wire_ready_poses_without_mutation():
    points = Rotation.from_euler('z', 32, degrees=True).apply(_box(26, 12, 4, 44)) + [63, -87, 14]
    segment = _segment(points, support=14., rim=42.)
    geometry = summarize(segment, points[0])
    before = json.dumps(geometry)
    points.flags.writeable = segment.obstacles.flags.writeable = False
    rows = suggest(segment, geometry)
    assert json.dumps(geometry) == before
    assert len(rows) == 8
    payload = dict(frame_id='same-frame', arm='right', candidates=rows)
    batch = EvaluateGraspsRequest.model_validate_json(json.dumps(payload, allow_nan=False))
    poses = batch.candidates
    assert len({(p.xyz_mm, p.rpy_deg) for p in poses}) == len(poses)
    assert np.ptp([p.xyz_mm[2] for p in poses]) > 4
    assert np.ptp([p.rpy_deg[1] for p in poses]) > 10
    assert {24, 52} <= {round(p.expected_width_mm) for p in poses}
    for p in poses:
        assert p.xyz_mm[:2] == pytest.approx([63, -87], abs=.5)
        assert p.expected_width_mm + 2 <= p.opening_mm <= 100
        rotation = Rotation.from_euler('xyz', p.rpy_deg, degrees=True)
        perception.evaluate_grasp((), p.xyz_mm, rotation, p.opening_mm, p.expected_width_mm,
                                  cloud=(points, 0))


def test_full_obstacle_cloud_changes_approach_or_rules_out_all_poses():
    segment = _segment(_box(12, 10, 4, 32))
    geometry = summarize(segment, segment.points[0])
    overhead = replace(segment, obstacles=_box(4, 4, 94, 104))
    rows = suggest(overhead, geometry)
    assert len(rows) > 1 and all(abs(row['rpy_deg'][1]) > 5 for row in rows)
    enclosed = replace(segment, obstacles=_wall(20, 4, 40)[::3])
    assert suggest(enclosed, geometry) == []


def test_weak_ambiguous_or_mismatched_evidence_never_reaches_planner(monkeypatch):
    def unexpected(*args, **kwargs):
        pytest.fail('missing or inconsistent target evidence')

    monkeypatch.setattr(surface_grasps, 'propose', unexpected)
    segment = _segment(_box(12, 10, 4, 32))
    points = segment.points
    geometry = summarize(segment, points[0])
    sparse = _segment(np.repeat(points[:20], 50, axis=0))
    assert suggest(sparse, summarize(sparse, points[0])) == []
    assert suggest(None, geometry) == []
    assert suggest(segment, summarize_patch(points[:80], points[0])) == []
    assert suggest(segment, dict(geometry, instance_confirmed=False)) == []
    assert suggest(_segment(points + [0, 20, 0]), geometry) == []
    assert suggest(replace(segment, obstacles=np.array([[0., np.nan, 40.]])), geometry) == []


def test_ignore_unsupported_pad_band_gap_variants_and_swapped_jaws(monkeypatch):
    segment = _segment(_box(12, 10, 4, 32))
    geometry = summarize(segment, segment.points[0])
    pose = surface_grasps.LocalCandidate('body', np.zeros(2), np.array([0., 0., 18.]),
                                       Rotation.identity(), 20., 85., 32., opening_mm=42.)
    options = [replace(pose, xyz=pose.xyz + [0, 0, 40]), pose, replace(pose, opening_mm=32.),
               replace(pose, rotation=Rotation.from_euler('z', 180, degrees=True)),
               replace(pose, xyz=pose.xyz + [0, 0, 6])]
    monkeypatch.setattr(surface_grasps, 'propose', lambda *_: options)
    rows = suggest(segment, geometry)
    assert [row['xyz_mm'][2] for row in rows] == [18., 24.]
    assert all(row['opening_mm'] == 42 for row in rows)
