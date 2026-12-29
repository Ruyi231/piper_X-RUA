"""Exercise CLI validation, wire format and receipts without a running service."""
import importlib
from io import StringIO
import json
from pathlib import Path
import sys
from unittest.mock import Mock

import pytest

SKILL = Path(__file__).resolve().parents[1] / 'skills' / 'piperx-rua'
MOVE = dict(type='move_linear', target_xyz_mm=['-12', 0, 100])
LEFT = dict(arm='left', actions=[MOVE])
RIGHT = dict(actions=[dict(type='gripper', arm='right', action='close', expected_width_mm='40'),
                      dict(type='gripper', arm='left', action='close', receive_from='right', expected_width_mm='25')])


@pytest.fixture
def client(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(SKILL))
    cli = importlib.import_module('cli')
    monkeypatch.setattr(importlib.import_module('receipts'), 'DIRECTORY', tmp_path.resolve() / 'rua')
    conn = Mock()
    monkeypatch.setattr(cli, 'HTTPConnection', Mock(return_value=conn))
    response = conn.getresponse.return_value
    response.status = 200

    def run(*args, stdin='', reply=None):
        monkeypatch.setattr(sys, 'argv', ['cli', *args])
        monkeypatch.setattr(sys, 'stdin', StringIO(stdin))
        response.read.return_value = json.dumps(reply).encode()
        return cli.request()

    return run, conn


@pytest.mark.parametrize('brief', [False, True])
def test_compare_wire_evidence_and_local_diagnostics(client, brief):
    run, conn = client
    rows = [dict(index=0, ok=False, code='SELF_COLLISION', message='干涉', duration_s=0, contacts=[],
                 failed_index=0, failed_stage='move_linear', failed_arm='left', failed_waypoint_idx=0,
                 collision=dict(parts=['left_gripper_base', 'right_shank1'])),
            dict(index=1, ok=True, code='OK', message='OK', duration_s=2.75, contacts=[],
                 runtime_checks=['grasp', 'transfer'])]
    raw = json.dumps([LEFT, RIGHT])
    args = ['compare-programs', '--frame-id', '001', '--programs']
    result = run(*args, *(['-', '--brief'] if brief else [raw]), stdin=raw if brief else '',
                 reply=dict(ok=True, code='OK', preflight='geometry', steps=[], step_ms=240, evaluations=rows))
    assert result['ok'] and result['executed'] is False
    assert result['preflight'] == 'geometry' and result['evaluations'] == rows
    if brief:
        assert result['passed_indices'] == [1]
    assert run('diagnostics', result['diagnostics_id'], '--section', 'evaluations')['result'] == rows
    conn.request.assert_called_once()
    method, path, body, _ = conn.request.call_args.args
    assert (method, path) == ('POST', '/api/compare_programs')
    assert json.loads(body) == dict(frame_id='001', programs=[
        dict(arm='left', actions=[dict(MOVE, target_xyz_mm=[-12, 0, 100])]),
        dict(actions=[dict(RIGHT['actions'][0], expected_width_mm=40),
                      dict(RIGHT['actions'][1], expected_width_mm=25)])])


@pytest.mark.parametrize('brief', [False, True])
@pytest.mark.parametrize('geometry,contacts', [(False, False), (False, True), (True, True)])
def test_old_or_mixed_comparison_is_not_a_geometry_pass(client, brief, geometry, contacts):
    # A physical forecast from an older server is not evidence of a live grip.
    run, conn = client
    forecast = [dict(arm='right', jaw_mm=39.9, expected_mm=40, bilateral=True),
                dict(arm='left', jaw_mm=25.1, expected_mm=25, bilateral=True, same_load=True)]
    row = dict(index=0, ok=True, code='OK', contacts=forecast if contacts else [])
    reply = dict(ok=True, code='OK', steps=[], evaluations=[row])
    if geometry:
        reply['preflight'] = 'geometry'
    result = run('compare-programs', '--frame-id', 'f', '--programs', json.dumps([RIGHT]),
                 *(['--brief'] if brief else []), reply=reply)
    assert not result['ok'] and result['code'] == 'UNCONFIRMED' and result['executed'] is False
    assert result['failed_stage'] == 'verify_comparison'
    assert 'evaluations' not in result and 'passed_indices' not in result
    saved = run('diagnostics', result['diagnostics_id'])['result']
    assert saved['code'] == result['code'] and 'evaluations' not in saved
    conn.request.assert_called_once()


@pytest.mark.parametrize('evidence', [
    dict(code='GRIPPER_CLEARANCE', obstruction=dict(part='shank', samples=18, xyz_mm=[2, -10, 60],
                                                    tcp_bounds_mm=[[4, 7, 10], [6, 12, 18]])),
    dict(code='IK_UNREACHABLE', pos_err_mm=4.8, rot_err_deg=0.0, limit_joints=['left_joint4']),
])
def test_single_rejected_plan_exposes_replanning_evidence_without_retry(client, evidence):
    run, conn = client
    row = dict(index=0, ok=False, failed_index=0, failed_arm='left', failure_phase='preflight', **evidence)
    reply = dict(ok=True, code='OK', steps=[], preflight='geometry', evaluations=[dict(row, grasp={'width_mm': 44})])
    result = run('compare-programs', '--frame-id', 'f', '--programs', json.dumps([LEFT]), '--brief', reply=reply)
    assert result['executed'] is False and result['passed_indices'] == []
    assert result['evaluations'] == [row]
    conn.request.assert_called_once()


@pytest.mark.parametrize('count', [1, 4])
def test_completed_compare_does_not_imply_any_pass(client, count):
    run, conn = client
    rows = [dict(index=i, ok=False, code='IK_FAILED', message='不可达', duration_s=0, contacts=[],
                 failed_index=0, failed_stage='move_linear', failed_arm='left') for i in range(count)]
    plans = [dict(arm='left', actions=[dict(MOVE, target_xyz_mm=[i, 0, 100])]) for i in range(count)]
    result = run('compare-programs', '--frame-id', 'f', '--programs', json.dumps(plans), '--brief',
                 reply=dict(ok=True, code='OK', preflight='geometry', steps=[], evaluations=rows))
    assert result['ok'] and result['executed'] is False and result['passed_indices'] == []
    assert result['evaluations'] == rows
    conn.request.assert_called_once()


@pytest.mark.parametrize('raw', ['[', '[]', json.dumps([LEFT] * 5), json.dumps([LEFT, dict(actions=[MOVE])]),
                                 json.dumps([LEFT, dict(LEFT, frame_id='other')]),
                                 json.dumps([LEFT, dict(arm='right', actions=[dict(RIGHT['actions'][1], receive_from='left')])])])
def test_invalid_group_rejects_entire_request(client, raw):
    run, conn = client
    result = run('compare-programs', '--frame-id', 'f', '--programs', raw, '--brief')
    assert not result['ok'] and result['code'] == 'INVALID_REQUEST'
    assert result['sent'] is result['executed'] is False and result['failure_phase'] == 'local_validation'
    assert run('diagnostics', result['diagnostics_id'], '--section', 'issues')['result']
    conn.request.assert_not_called()


def test_nested_error_location(client):
    run, conn = client
    bad = dict(type='move_spline', waypoints=[dict(xyz_mm=[1, '2mm', 3])])
    result = run('compare-programs', '--frame-id', 'f', '--programs', '-', '--brief',
                 stdin=json.dumps([RIGHT, dict(arm='left', actions=[MOVE, bad])]))
    assert 'programs[1].actions[1].waypoints[0].xyz_mm[1] (Y)' in result['message']
    assert result['failed_index'] == 1 and result['failed_waypoint_idx'] == 0
    conn.request.assert_not_called()


@pytest.mark.parametrize('brief', [False, True])
def test_compare_timeout_is_not_replayed(client, brief):
    run, conn = client
    conn.getresponse.side_effect = TimeoutError('timeout')
    result = run('compare-programs', '--frame-id', 'f', '--programs', json.dumps([LEFT]),
                 *(['--brief'] if brief else []))
    assert not result['ok'] and result['code'] == 'UNKNOWN' and result['executed'] is None
    assert result['failure_phase'] == 'transport' and result['failed_stage'] == 'compare_programs'
    assert 'sent' not in result and 'passed_indices' not in result
    saved = run('diagnostics', result['diagnostics_id'])['result']
    assert saved['code'] == 'UNKNOWN' and saved['executed'] is None and 'evaluations' not in saved
    conn.request.assert_called_once()


def test_repaired_candidates_are_not_original_passes(client):
    run, conn = client
    patch = dict(ok=True, action_index=0, replacement=dict(type='move_spline'), reused_prefix_steps=13)
    row = dict(index=0, ok=False, code='SELF_COLLISION', repair=patch, similar_pickup_to=1)
    reply = dict(ok=True, code='OK', steps=[], preflight='geometry', evaluations=[row])
    result = run('compare-programs', '--brief', '--frame-id', 'f',
                 '--programs', json.dumps([LEFT]), reply=reply)
    assert 'repair_retreat' not in json.loads(conn.request.call_args.args[2])
    assert not result['executed'] and result['passed_indices'] == []
    assert 'repaired_indices' not in result
    assert result['evaluations'][0] == {k: v for k, v in row.items() if k != 'repair'}
