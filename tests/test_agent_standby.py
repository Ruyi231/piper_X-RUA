"""Geometry-only comparison on an isolated GSO scene, with explicit agent staging."""
import importlib
import json
from pathlib import Path
from time import sleep

import numpy as np
import pytest

from tests.live import service
from tests.test_compare_programs import handover


@pytest.fixture
def planning_frame(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'skills'/'piperx-rua'))
    rua = importlib.import_module('rua')
    monkeypatch.setattr(importlib.import_module('receipts'), 'DIRECTORY', tmp_path.resolve()/'rua')
    with service(tmp_path/'episodes') as (http, _):
        monkeypatch.setenv('PIPERX_PORT', str(http.base_url.port))
        assert rua.call('reset', '--scene', 'gso_semantic_sorting')['ok']
        sleep(.6)  # Allow the newly spawned free bodies to settle before taking the planning frame.
        frame = rua.call('look')['frame_id']
        before = rua.call('state')
        yield rua, frame
        after = rua.call('state')
        for arm in ('left', 'right'):
            np.testing.assert_allclose(before[arm]['xyz_mm'], after[arm]['xyz_mm'], atol=.1)
            assert abs(before[arm]['jaw_mm']-after[arm]['jaw_mm']) < .1


def test_agent_changes_standby_and_entry_before_dispatch(planning_frame):
    rua, frame = planning_frame
    # Fixture poses belong to tests only. The agent chooses both the standby and the entry.
    def candidate(pitch):
        standby, *actions = handover(pitch)
        return json.loads(json.dumps([standby, dict(actions=actions)], default=lambda v: v.tolist()))
    standby, original = candidate(35)
    wrong_entry = candidate(45)[1]
    programs = [original, rua.plan([standby, *wrong_entry['actions']]), rua.plan([standby, *original['actions']])]
    result = rua.compare(frame, programs)
    assert result['ok'] and result['executed'] is False and result['passed_indices'] == [2], result
    blocked, entry, passed = result['evaluations']
    assert blocked['failed_arm'] == 'left' and entry['failed_arm'] == 'right'
    for failure in (blocked, entry):
        assert failure['code'] == 'SELF_COLLISION' and 'replan' not in failure
        assert {part.split('_')[0] for part in failure['collision']['parts']} == {'left', 'right'}
    assert passed['runtime_checks'] == ['grasp', 'transfer'] and not passed['contacts']
    recovered = rua.recover_comparison(result['diagnostics_id'], frame, programs)
    assert recovered['diagnostic_only'] and recovered['result']['evaluations'] == result['evaluations']


def test_single_plan_recheck_with_an_assisting_arm_is_not_a_transfer(planning_frame):
    """One plan per request. Only the caller adds an empty-arm move, not the SDK."""
    rua, frame = planning_frame

    # Regression fixture only: the starting grip is valid; the carry segment is blocked.
    def pose(y, z, yaw=0):
        return rua.move_pose([0, y, z], [0, 0, yaw])

    actions = [dict(type='gripper', action='set', opening_mm=60), pose(200, 120), pose(200, 71),
               dict(type='gripper', action='close'), pose(200, 175), pose(0, 175, 90),
               pose(-200, 175, 90), pose(-200, 100, 90), dict(type='gripper', action='open'),
               pose(-200, 175, 90)]
    original = rua.plan(actions, arm='left', finish='home')
    first = rua.Batch(frame, [original]).compare()
    assert first['executed'] is False and first['passed_indices'] == [], first
    blocked, = first['evaluations']
    assert blocked['code'] == 'SELF_COLLISION' and blocked['failed_index'] == 5
    assert {p.split('_')[0] for p in blocked['collision']['parts']} == {'left', 'right'}
    assert 'replan' not in blocked

    assist = rua.move_pose([115, -250, 190], [0, 0, 0], arm='right')
    revised = rua.plan([assist, *actions], arm='left', finish='home')
    second = rua.Batch(frame, [revised]).compare()
    assert second['executed'] is False and second['passed_indices'] == [0], second
    assert second['evaluations'][0]['runtime_checks'] == ['grasp']
