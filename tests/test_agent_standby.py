"""Geometry-only comparison on an isolated GSO scene, with explicit agent staging."""
import importlib
import json
from pathlib import Path
from time import sleep

import numpy as np

from tests.live import service
from tests.test_compare_programs import handover


def test_agent_changes_standby_and_entry_before_dispatch(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'skills'/'piperx-rua'))
    rua = importlib.import_module('rua')
    monkeypatch.setattr(importlib.import_module('receipts'), 'DIRECTORY', tmp_path.resolve()/'rua')
    with service(tmp_path/'episodes') as (http, _):
        monkeypatch.setenv('PIPERX_PORT', str(http.base_url.port))
        assert rua.call('reset', '--scene', 'gso_semantic_sorting')['ok']
        sleep(.6)  # Allow the newly spawned free bodies to settle before taking the planning frame.
        frame = rua.call('look')['frame_id']
        before = rua.call('state')
        # Fixture poses belong to tests only. The agent chooses both the standby and the entry.
        def candidate(pitch):
            standby, *actions = handover(pitch)
            return json.loads(json.dumps([standby, dict(actions=actions)], default=lambda v: v.tolist()))
        standby, original = candidate(35)
        wrong_entry = candidate(45)[1]
        programs = [original, rua.with_standby(wrong_entry, standby), rua.with_standby(original, standby)]
        result = rua.compare(frame, programs, repair_retreat=True)
        assert result['ok'] and result['executed'] is False and result['passed_indices'] == [2], result
        blocked, entry, passed = result['evaluations']
        assert blocked['replan']['focus'] == 'plan_standby' and blocked['replan']['receiver'] == 'right'
        assert entry['replan']['focus'] == 'meeting_pose_and_entry'
        assert passed['runtime_checks'] == ['grasp', 'transfer'] and not passed['contacts']
        after = rua.call('state')
        for arm in ('left', 'right'):
            np.testing.assert_allclose(before[arm]['xyz_mm'], after[arm]['xyz_mm'], atol=.1)
            assert abs(before[arm]['jaw_mm']-after[arm]['jaw_mm']) < .1
        recovered = rua.recover_comparison(result['diagnostics_id'], frame, programs, repair_retreat=True)
        assert recovered['diagnostic_only'] and recovered['result']['evaluations'] == result['evaluations']
