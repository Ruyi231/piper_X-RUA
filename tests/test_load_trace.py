"""Only reobserved RGB-D points may appear as matched in the recording."""
import json
from types import SimpleNamespace

import numpy as np
import pytest

from backend import replay_data
from sim.control_trace import ControlTrace
from sim.kinematics import ObservedWorld
from sim.payload import Payload
from tests.test_payload import frames, surface


@pytest.mark.parametrize('visible', [True, False])
def test_registration_recording_keeps_only_fresh_local_returns(tmp_path, visible):
    data = frames()
    fixed = surface()
    # The old patch contains extra points that the current sensors do NOT see.
    prior = Payload.bind(data, 'left', fixed*.001)
    patch = fixed[fixed[:, 0] <= 30] if visible else np.empty((0, 3))
    nearby = [[2., 0., 35.], [3., 0., 34.]]
    outside = [[100., 100., 180.]]
    scene = ObservedWorld(np.vstack((patch, nearby, outside)))
    control = scene.resume(data, prior)
    trace = ControlTrace()
    sampled = scene.resume(data, prior, trace=trace)
    assert (sampled.payload is not None) == visible
    assert (control.payload is not None) == visible
    np.testing.assert_array_equal(control.points, sampled.points)
    np.testing.assert_array_equal(scene.points, np.vstack((patch, nearby, outside))/1000.)
    take = SimpleNamespace(events={5: dict(number=0)}, clouds=[], folder=tmp_path, bytes=0, dropped=0)
    replay_data.add_previews(take, 5, trace, 12)
    assert not take.dropped
    row = take.events[5]['load_check']
    assert row['matched'] == visible and row['arm'] == 'left'
    assert row['t_ms'] == 12 and row['cloud'] == 0 and row['wrist'] is False
    assert row['matched_points'] == len(patch) and row['static_points'] == len(nearby)
    assert row['tcp_mm'] == [0., 0., 60.]
    saved, = take.clouds
    assert saved['index'] == 0 and saved['event'] == 0 and saved['t_ms'] == 12
    assert saved['color'] == 'registration' and 'inspection_view' not in saved
    pts = np.array(json.loads((tmp_path/'cloud-0.json').read_bytes())['points'])
    assert len(pts) == len(patch)+len(nearby)
    assert {tuple(p) for p in pts[:len(patch), :3]} == set(map(tuple, patch))
    assert {tuple(p) for p in pts[len(patch):, :3]} == set(map(tuple, nearby))
    if visible:
        assert (pts[0, 3:] != pts[-1, 3:]).any()
    assert row['shown_matched'] == len(patch)


def test_missing_sensor_returns_never_replay_an_anchor(tmp_path):
    data = frames()
    scene = ObservedWorld(np.empty((0, 3)))
    prior = Payload.bind(data, 'left', surface()*.001)
    trace = ControlTrace()
    assert scene.resume(data, prior, trace=trace) is scene
    take = SimpleNamespace(events={5: dict(number=0)}, clouds=[], folder=tmp_path, bytes=0, dropped=0)
    replay_data.add_previews(take, 5, trace, 0)
    row = take.events[5]['load_check']
    assert not row['matched'] and row['t_ms'] == 0
    assert row['static_points'] == row['matched_points'] == 0
    assert 'cloud' not in row and not take.clouds and not list(tmp_path.iterdir())


def test_large_registration_trace_preserves_isolated_obstacles_without_owning_the_scene(tmp_path):
    marks = surface()
    prior = Payload.bind(frames(), 'left', marks*.001)
    # Repeats in the point cloud do not increase support. Even one unassigned
    # return in reach should remain visible after visual downsampling.
    scene = ObservedWorld(np.vstack((np.tile(marks, (30, 1)), [2., 0., 35.])))
    trace = ControlTrace()
    scene.resume(frames(), prior, trace=trace)
    take = SimpleNamespace(events={5: dict(number=0)}, clouds=[], folder=tmp_path, bytes=0, dropped=0)
    replay_data.add_previews(take, 5, trace, 37)
    row = take.events[5]['load_check']
    assert row['matched_points'] == len(marks)*30 and row['static_points'] == 1
    assert row['shown_matched'] == 11999
    data = json.loads((tmp_path/'cloud-0.json').read_bytes())
    assert data['count'] == len(data['points']) == 12000
    assert data['points'][-1][:3] == [2., 0., 35.]
    assert not take.dropped


def test_registration_observer_failure_is_passive(monkeypatch):
    source = surface()
    prior = Payload.bind(frames(), 'left', source*.001)
    scene = ObservedWorld(source)
    trace = ControlTrace()
    monkeypatch.setattr(trace, '_registration', lambda *a, **kw: 1/0)
    sampled = scene.resume(frames(), prior, trace=trace)
    assert sampled.payload and len(sampled.points) == 0
    assert trace.incomplete and trace.load_check is None
