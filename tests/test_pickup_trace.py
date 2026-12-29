"""Pre-grasp surface assignment, never a predicted physical contact."""
import json
from types import SimpleNamespace

import numpy as np
import pytest

from backend import replay_data
from shared.schemas import ProgramRequest
from sim.control_trace import ControlTrace
from sim.kinematics import ObservedWorld
from sim.payload import Payload
from tests.test_payload import frames, surface


def _plan(arm='left', after=False):
    actions = [dict(type='gripper', action='close')]
    if after:
        actions.append(dict(type='assert_grasp'))
    return ProgramRequest(frame_id='f', arm=arm, actions=actions)


def _save(tmp_path, trace, timestamp=23):
    take = SimpleNamespace(events={5: dict(number=3, action='compare_programs')}, clouds=[],
                           folder=tmp_path, bytes=0, dropped=0)
    replay_data.add_previews(take, 5, trace, timestamp)
    return take


def test_exact_pickup_prefixes_share_one_cloud_and_duplicate_plans_never_shift_it(tmp_path):
    trace, d = ControlTrace(), frames()
    world = ObservedWorld(np.vstack((surface(), [8., 6., 21.], [200., 120., 45.])))
    picked = world.pickup(d, 'left', 32.)
    assert picked.payload
    first = trace.bind(_plan(), 0)
    first.pickup(0, 'left', d, picked)
    # No capture callback on a reused geometry prefix or exact duplicate.
    trace.bind(_plan(after=True), 1)
    other = trace.bind(_plan('right'), 2)
    other.pickup(0, 'right', d, world)
    d.site('left_tcp').xpos[0] += .06  # later FK must not affect any sample
    take = _save(tmp_path, trace)
    verdict = dict(ok=True, code='OK', evaluations=[dict(index=i, ok=True) for i in range(3)] +
                   [dict(index=3, ok=True, duplicate_of=0)])
    replay_data.complete(take, 5, 80, 'compare_programs', verdict)
    assert not take.dropped and len(take.clouds) == 2
    row = take.events[5]
    assert 'load_check' not in row
    left, right = row['pickup_checks']
    assert left['candidates'] == [0, 1, 3] and right['candidates'] == [2]
    assert left['matched'] and left['arm'] == 'left' and left['stage'] == 0
    assert left['tcp_mm'] == [0., 0., 60.] and left['radius_mm'] == 120.
    assert left['matched_points'] == len(surface()) and left['static_points'] == 1
    assert right['arm'] == 'right' and not right['matched'] and not right['shown_matched']
    assert right['static_points'] == len(surface())+1
    for n, sample in enumerate((left, right)):
        cloud = take.clouds[n]
        assert cloud['index'] == sample['cloud'] == n and sample['t_ms'] == cloud['t_ms'] == 23
        assert cloud['color'] == 'pickup' and cloud['event'] == 3
        payload = json.loads((tmp_path/f'cloud-{n}.json').read_bytes())
        assert payload['pickup_view'] == cloud['pickup_view'] == dict(
            stage=sample['stage'], arm=sample['arm'], candidate=sample['candidates'][0],
            shown_matched=sample['shown_matched'], tcp_mm=sample['tcp_mm'])
        rows = np.array(payload['points'])
        assert len(rows) == len(surface())+1
        assert {tuple(p) for p in rows[:, :3]} == set(map(tuple, surface())) | {(8., 6., 21.)}
        if n == 0:
            np.testing.assert_array_equal(rows[-1, :3], [8., 6., 21.])
            assert (rows[0, 3:] != rows[-1, 3:]).any()
        else:
            assert (rows[0, 3:] == rows[:, 3:]).all()


@pytest.mark.parametrize('n,assigned', [(1, 10001), (10001, 1), (5000, 5000), (0, 0)])
def test_capture_budget_keeps_rare_points_and_never_uses_a_later_timestamp(tmp_path, n, assigned):
    d, trace = frames(), ControlTrace()
    scene = ObservedWorld(np.tile([2., 1., 68.], (n, 1)))
    if assigned:
        scene.payload = Payload.bind(d, 'left', np.tile([.006, .007, .040], (assigned, 1)))
    trace.bind(_plan(), 0).pickup(0, 'left', d, scene)
    missing = _save(tmp_path, trace, None)
    assert 'pickup_checks' not in missing.events[5] and not missing.clouds
    take = _save(tmp_path, trace, 0)
    result, = take.events[5]['pickup_checks']
    assert result['matched_points'] == assigned and result['static_points'] == n
    assert result['t_ms'] == 0 and not take.dropped
    if assigned:
        assert result['shown_matched'] == min(assigned, max(1500, 3000-n))
        cloud, = take.clouds
        assert cloud['count'] == 3000 and 0 < result['shown_matched'] < cloud['count']
    else:
        assert 'cloud' not in result and not take.clouds


def test_pickup_snapshot_failure_is_passive(tmp_path, monkeypatch):
    trace = ControlTrace()
    scene = ObservedWorld(surface())
    monkeypatch.setattr(trace, '_pickup', lambda *args: 1/0)
    trace.bind(_plan(), 0).pickup(0, 'left', frames(), scene)
    take = _save(tmp_path, trace)
    assert trace.incomplete and take.dropped == 1
    assert not take.clouds and 'pickup_checks' not in take.events[5]
    np.testing.assert_array_equal(scene.points, surface()/1000)
