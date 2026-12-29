"""Agent-side planning only: replace transport and isolate every local receipt."""
import importlib
import json
from pathlib import Path
from unittest.mock import Mock

import pytest

SKILL = Path(__file__).resolve().parents[1] / 'skills' / 'piperx-rua'


@pytest.fixture
def sdk(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(SKILL))
    rua = importlib.import_module('rua')
    monkeypatch.setattr(importlib.import_module('receipts'), 'DIRECTORY', tmp_path.resolve() / 'receipts')
    send = Mock()
    monkeypatch.setattr(rua.cli, 'send', send)
    return rua, send


def test_skill_help_only_advertises_program_based_grasp_execution(sdk, capsys):
    rua, send = sdk
    with pytest.raises(SystemExit) as exited:
        rua.cli.run(['--help'])
    assert exited.value.code == 0
    help_text = capsys.readouterr().out
    assert all(name in help_text for name in ('analyze-region', 'evaluate-grasps', 'compare-programs', 'execute-program'))
    assert not any(name in help_text for name in ('tidy-item', 'pick-place', 'tidy_item', 'pick_and_place',
                                                   'plan-grasp', 'sequence', '--part'))
    send.assert_not_called()


@pytest.mark.parametrize('args', [
    ['tidy-item', '--brief', '--frame-id', 'f', '--target', '35', '62', '--destination', '87', '52'],
    ['pick-place', '--arm', 'right', '--object', 'blue_mug'],
    ['pick-place', '--arm', 'left', '--frame-id', 'f', '--target', '35', '62', '--destination', '87', '52'],
    ['tidy_item'], ['pick_and_place'],
    ['plan-grasp', '--arm', 'right', '--frame-id', 'f', '--target', '35', '62', '--part', 'handle'],
    ['sequence', '--arm', 'left', '--actions', '[{"type":"gripper","action":"open"}]'],
])
def test_removed_shortcuts_never_dispatch_from_cli_or_sdk(sdk, args):
    rua, send = sdk
    for result in (rua.cli.run(args), rua.call(*args)):
        assert result['ok'] is False and 'invalid choice' in result['error']
    send.assert_not_called()


def test_old_route_search_is_rejected_before_transport(sdk):
    rua, send = sdk
    plan = rua.plan([rua.move_pose([1, 2, 3], [0, 0, 0], arm='right')])
    for op in ('compare-programs', 'recover-comparison'):
        result = rua.call(op, '--receipt-id', rua.new_id(), '--frame-id', 'f', '--programs', [plan],
                          '--repair-retreat')
        assert not result['ok'] and '--repair-retreat' in result['error']
    send.assert_not_called()


@pytest.mark.parametrize('kind', ['press', 'push'])
def test_legacy_contact_strokes_are_not_skill_primitives(sdk, kind):
    rua, send = sdk
    move = rua.move_pose([10, 20, 100], [20, 30, 40])
    old = dict(type=kind, surface_xyz_mm=[10, 20, 80], target_xyz_mm=[10, 20, 76])
    plan = rua.plan([move, old], arm='left')
    for result in (rua.compare('f', [rua.plan([move], arm='left'), plan]), rua.check_program('f', plan),
                   rua.call('execute-program', '--brief', '--frame-id', 'f', '--arm', 'left', '--actions', [move, old])):
        assert not result['ok'] and result['sent'] is False and result['failed_index'] == 1
        assert 'actions[1].type' in result['message'] and 'move_guarded' in result['message']
    send.assert_not_called()


def test_no_simulated_future_in_skill(sdk):
    rua, send = sdk
    plan = rua.plan([rua.move_pose([1, 2, 3], [0, 0, 0], arm='right')])
    result = rua.call('compare-programs', '--frame-id', 'f', '--programs', [plan], '--preflight', 'physics')
    assert not result['ok']
    send.assert_not_called()


def comparison(*rows):
    return dict(ok=True, code='OK', steps=[], preflight='geometry', evaluations=list(rows))


def test_payload_evidence_in_each_brief_does_not_choose_a_candidate(sdk):
    summarize = importlib.import_module('receipts').summarize
    tracked = dict(mode='tracked', samples=137, pad_cells=[20, 14])
    static = dict(mode='static', samples=0, reason='missing_pad_support', pad_cells=[0, 91])
    result = comparison(*[dict(index=i, ok=True, code='OK', grasp={'payload': p, 'xyz_mm': [1, 2, 3]})
                          for i, p in enumerate([static, tracked])])
    brief = summarize('compare-programs', result)
    assert brief['passed_indices'] == [0, 1] and not brief['executed']
    assert [row['payload'] for row in brief['evaluations']] == [static, tracked]
    assert all('grasp' not in row for row in brief['evaluations'])
    for action in ('preview', 'execute-program'):
        detail = dict(ok=True, code='OK', steps=[dict(stage='close', arm='right')], grasp={'payload': tracked})
        assert summarize(action, detail)['payload'] == tracked


def test_same_handwritten_plan_from_preview_through_explicit_choice(sdk):
    rua, send = sdk
    rpy = [-28.5, 47, -116]
    approach = rua.move_pose([12, -13, 89], rpy, max_speed_mps=.07)
    assert approach == dict(type='move_pose', target_xyz_mm=[12, -13, 89], target_rpy_deg=rpy, max_speed_mps=.07)
    other = rua.plan([approach], arm='left', finish='home')
    plan = rua.plan([dict(type='gripper', action='set', opening_mm=31), approach,
                     rua.move_pose([30, 20, 100], [12, 28, 51], arm='left')], arm='right', finish='hold')
    batch = rua.Batch('frame', [other, plan])
    send.assert_not_called()
    send.return_value = dict(ok=True, code='OK', steps=[])
    assert rua.check_program('frame', plan)['executed'] is False
    with pytest.raises(ValueError):
        batch.submit(1, authorized=True)  # a preview is not a comparison
    send.return_value = comparison(dict(index=0, ok=True, code='OK'), dict(index=1, ok=True, code='OK'))
    report = batch.compare()
    assert report['passed_indices'] == [0, 1] and send.call_count == 2
    preview, compared = [json.loads(c.args[2]) for c in send.call_args_list]
    assert preview == dict(frame_id='frame', **plan)
    assert compared == dict(frame_id='frame', programs=[other, plan])
    # Editing the source cannot replace the checked program.
    plan['actions'][1]['target_rpy_deg'][0] = 0
    plan.update(arm='left', finish='standby')
    send.return_value = dict(ok=True, code='OK', steps=[dict(arm='left', stage='move_pose')])
    assert batch.submit(1, authorized=True)['executed'] is True
    assert json.loads(send.call_args.args[2]) == preview
    with pytest.raises(ValueError):
        batch.submit(0, authorized=True)
    assert [c.args[1] for c in send.call_args_list] == ['preview_trajectory', 'compare_programs', 'execute_program']


@pytest.mark.parametrize('overrides', [dict(ok=False, code='STALE_FRAME'), dict(preflight='physics'),
                                      dict(steps=[dict(arm='left', stage='move_pose')]), dict(evaluations=[]),
                                      dict(evaluations=[dict(index=1, ok=True, code='OK')]),
                                      dict(evaluations=[dict(index=0, ok=False, code='SELF_COLLISION',
                                                             repair=dict(ok=True))])])
def test_no_motion_from_failed_partial_or_repaired_comparison(sdk, overrides):
    rua, send = sdk
    plan = rua.plan([rua.move_pose([10, 11, 12], [25, 35, 45], arm='right')])
    batch = rua.Batch('frame', [plan])
    send.return_value = dict(comparison(dict(index=0, ok=True, code='OK')), **overrides)
    report = batch.compare()
    # Editing the public receipt cannot promote a rejected original.
    report.update(ok=True, passed_indices=[0], evaluations=[dict(index=0, ok=True, code='OK')])
    with pytest.raises(ValueError):
        batch.submit(0, authorized=True)
    with pytest.raises(RuntimeError):
        batch.compare()
    send.assert_called_once()


@pytest.mark.parametrize('patch,executed', [
    ({'executed': True}, True), ({'executed': None}, None), ({'executed': 0}, None),
    ({'diagnostic_only': True}, False), ({'steps': None}, None), ({'steps': [{}]}, None),
    ({'steps': [dict(arm='right', stage='inspect')]}, True),
    ({'preflight': 'physics'}, False), ({'evaluations': [None]}, False),
    ({'evaluations': [dict(index=False, ok=True, code='OK')]}, False),
    ({'evaluations': [dict(index=0, ok=True, code='IK_UNREACHABLE')]}, False),
    ({'evaluations': [dict(index=0, ok=True, code='OK', preflight='physics')]}, False),
    ({'evaluations': [dict(index=0, ok=True, code='OK', contacts=[{}])]}, False),
    ({'evaluations': [dict(index=0, ok=True, code='OK', diagnostic_only=True)]}, False),
    ({'evaluations': [dict(index=0, ok=True, code='OK', executed=True)]}, True),
    ({'evaluations': [dict(index=0, ok=True, code='OK', steps=[{}])]}, None),
    ({'evaluations': [dict(index=0, ok=True, code='OK', steps=[dict(arm='left', stage='close')])]}, True),
    ({'passed_indices': []}, False), ({'passed_indices': [False]}, False),
    ({'collision': {'kind': 'tcp'}}, False), ({'failed_index': 0}, False),
    ({'arm_finish': {'left': {'status': 'hold'}}}, None), ({'contacts': [{}]}, False),
    ({'evaluations': [dict(index=0, ok=True, code='OK', failed_stage='close')]}, False),
    ({'evaluations': [dict(index=0, ok=True, code='OK', obstruction={'part': 'pad'})]}, False),
    ({'evaluations': [dict(index=0, ok=True, code='OK', grip_state={'left': 'holding'})]}, None),
])
def test_inconsistent_live_receipt_cannot_authorize_or_recover(sdk, patch, executed):
    rua, send = sdk
    uid = rua.new_id()
    plans = [rua.plan([rua.move_pose([0, 0, 100], [0, 0, 0])], arm='left')]
    send.return_value = comparison(dict(index=0, ok=True, code='OK')) | patch
    batch = rua.Batch('fresh', plans)
    result = batch.compare(receipt_id=uid)
    assert not result['ok'] and result['code'] == 'UNCONFIRMED'
    assert result['executed'] is executed
    assert result['failed_stage'] == 'verify_comparison' and not result.get('passed_indices')
    with pytest.raises(ValueError):
        batch.submit(0, authorized=True)
    assert not rua.recover_comparison(uid, 'fresh', plans)['ok']
    send.assert_called_once()


@pytest.mark.parametrize('brief', [False, True])
def test_invalid_second_row_blocks_the_whole_comparison_in_both_cli_forms(sdk, brief):
    rua, send = sdk
    first = dict(index=0, ok=True, code='OK')
    plans = [rua.plan([rua.move_pose([x, 0, 100], [0, 10, 5])], arm='right') for x in (15, 30)]
    send.return_value = comparison(first, dict(index=1, ok=0, code='E'))
    args = ['compare-programs', '--frame-id', 'f', '--programs', plans]
    result = rua.call(*args, *(['--brief'] if brief else []))
    assert not result['ok'] and result['code'] == 'UNCONFIRMED'
    assert not result.get('passed_indices') and not result.get('evaluations')
    send.assert_called_once()


def test_incomplete_or_diagnostic_archive_remains_inspectable_but_not_recoverable(sdk):
    rua, send = sdk
    import receipts

    plans = [rua.plan([rua.move_pose([0, 0, 100], [0, 0, 0])], arm='right')]
    for extra in ('no_steps', 'diagnostic', 'invalid_index', 'mixed', 'conflict'):
        result = comparison(dict(index=0, ok=True, code='OK'))
        if extra == 'no_steps':
            del result['steps']
        elif extra == 'diagnostic':
            result.update(diagnostic_only=True)
        elif extra == 'invalid_index':
            result['evaluations'][0]['index'] = 0.
        elif extra == 'mixed':
            result['evaluations'][0]['preflight'] = 'physics'
        else:
            result['evaluations'][0]['code'] = 'STALE_FRAME'
        uid = rua.new_id()
        with receipts.reserve(uid) as f:
            json.dump(dict(result, _comparison_request=dict(frame_id='f', programs=plans)), f)
        assert rua.call('diagnostics', uid)['result'] == result
        assert not rua.recover_comparison(uid, 'f', plans)['ok']
    send.assert_not_called()


@pytest.mark.parametrize('error,executed', [
    (dict(code='BUSY', steps=[]), False),
    (dict(code='BUSY', steps=[], step_ms='?'), False),
    (dict(code='STALE_FRAME', steps=[], passed_indices=[0]), False),
    (dict(code='ESTOP_ACTIVE', steps=[{}]), None),
    (dict(code='ESTOP_ACTIVE', evaluations=[dict(index=0, ok=True, code='OK')]), None),
    (dict(code='ESTOP_ACTIVE', steps=[], executed=None), None),
    (dict(code='UNKNOWN'), None),
])
def test_rejected_comparison_preserves_cause_but_never_candidates(sdk, error, executed):
    rua, send = sdk
    batch = rua.Batch('f', [rua.plan([rua.move_pose([0, 0, 100], [0, 0, 0])], arm='right')])
    if error['code'] == 'UNKNOWN':
        send.side_effect = TimeoutError('no response')
    else:
        send.return_value = dict(ok=False, message='stop', **error)
    report = batch.compare()
    assert report['ok'] is False and report['code'] == error['code']
    assert report['executed'] is executed
    assert not report.get('passed_indices') and not report.get('evaluations')
    with pytest.raises(ValueError):
        batch.submit(0, authorized=True)
    send.assert_called_once()


@pytest.mark.parametrize('reason', ['ESTOP_ACTIVE', 'BUSY', 'STALE_FRAME', 'SENSOR_ERROR'])
def test_global_invalidation_in_one_row_is_not_a_local_geometry_rejection(sdk, reason):
    rua, send = sdk
    plans = [rua.plan([rua.move_pose([i, 20, 100], [0, 0, 0])], arm='left') for i in (0, 1)]
    send.return_value = comparison(dict(index=0, ok=True, code='OK'),
                                   dict(index=1, ok=False, code=reason))
    batch = rua.Batch('f', plans)
    result = batch.compare()
    assert not result['ok'] and not result.get('passed_indices')
    assert result['code'] == reason or reason in result.get('message', '')
    with pytest.raises(ValueError):
        batch.submit(0, authorized=True)
    send.assert_called_once()


def test_an_impossible_offline_stage_is_not_service_contention(sdk):
    rua, send = sdk
    plans = [rua.plan([rua.move_pose([i, 20, 100], [0, 0, 0])], arm='left') for i in (0, 1)]
    blocked = dict(index=1, ok=False, code='BUSY', failed_index=0, failed_stage='move_pose')
    for phase in ('preflight', 'execution'):
        send.return_value = comparison(dict(index=0, ok=True, code='OK'), dict(blocked, failure_phase=phase))
        report = rua.compare('f', plans)
        if phase == 'preflight':
            assert report['ok'] and report['passed_indices'] == [0]
        else:
            assert not report['ok'] and report['executed'] is None and not report.get('passed_indices')
    assert send.call_count == 2


def test_payload_downgrade_removes_only_that_index_even_in_full_and_archived_reports(sdk):
    rua, send = sdk
    plans = [rua.segment([dict(type='gripper', action='close')], arm='right'),
             rua.plan([rua.move_pose([12, 0, 100], [0, 0, 0])], arm='left')]
    def reply(*args, **kwargs):
        return dict(comparison(*(dict(index=i, ok=True, code='OK') for i in (0, 1))), passed_indices=[0, 1])
    send.side_effect = reply
    full = rua.call('compare-programs', '--frame-id', 'f', '--programs', plans)
    assert full['ok'] and full['passed_indices'] == [1]
    assert full['evaluations'][0]['code'] == 'UNCONFIRMED'
    uid = rua.new_id()
    batch = rua.Batch('f', plans)
    assert batch.compare(receipt_id=uid)['passed_indices'] == [1]
    assert rua.recover_comparison(uid, 'f', plans)['result']['passed_indices'] == [1]
    with pytest.raises(ValueError):
        batch.submit(0, authorized=True)
    assert send.call_count == 2


@pytest.mark.parametrize('phase', ['fresh', 'compared'])
def test_live_comparison_cannot_be_cloned_or_serialized(sdk, phase):
    import copy
    import pickle

    rua, send = sdk
    plan = rua.plan([rua.move_pose([0, 0, 100], [15, 0, 2])], arm='left')
    batch = rua.Batch('f', [plan])
    if phase == 'compared':
        send.return_value = comparison(dict(index=0, ok=True, code='OK'))
        assert batch.compare()['passed_indices'] == [0]
    for clone in (copy.copy, copy.deepcopy, pickle.dumps):
        with pytest.raises(TypeError, match='Batch'):
            clone(batch)
    assert send.call_count == (phase == 'compared')


def test_concurrent_submission_neither_queues_nor_consumes_a_future_comparison(sdk):
    from concurrent.futures import ThreadPoolExecutor
    from threading import Event

    rua, send = sdk
    plans = [rua.plan([rua.move_pose([x, 0, 100], [0, 0, 0])], arm='right') for x in (0, 5)]
    batch = rua.Batch('f', plans)
    entered, release = Event(), Event()

    def blocked(method, route, *args, **kwargs):
        entered.set()
        assert release.wait(6), 'client admission must not hold a lock over HTTP'
        if route == 'compare_programs':
            return comparison(*(dict(index=i, ok=True, code='OK') for i in (0, 1)))
        raise TimeoutError('no acknowledgement')

    send.side_effect = blocked
    with ThreadPoolExecutor(max_workers=2) as pool:
        pending = pool.submit(batch.compare)
        try:
            assert entered.wait(3)
            with pytest.raises(RuntimeError):
                batch.compare()
            with pytest.raises(ValueError):
                batch.submit(1, authorized=True)
        finally:
            release.set()
        assert pending.result()['passed_indices'] == [0, 1]
        entered.clear()
        release.clear()
        pending = pool.submit(batch.submit, 0, authorized=True)
        try:
            assert entered.wait(3)
            with pytest.raises(ValueError):
                batch.submit(1, authorized=True)
        finally:
            release.set()
        assert pending.result()['executed'] is None
        with pytest.raises(ValueError):
            batch.submit(0, authorized=True)
    assert [c.args[1] for c in send.call_args_list] == ['compare_programs', 'execute_program']


def test_selection_requires_explicit_authority_and_timeout_consumes_batch(sdk):
    rua, send = sdk
    plan = rua.plan([rua.move_pose([21, 22, 23], [13, 14, 15], arm='right')])
    batch = rua.Batch('f', [plan])
    send.side_effect = [comparison(dict(index=0, ok=True, code='OK')), TimeoutError('unknown motion')]
    batch.compare()
    for bad in (None, False, 1, 'true'):
        with pytest.raises(PermissionError):
            batch.submit(0, authorized=bad)
    for bad in (False, 0., -1, 1, None):
        with pytest.raises(ValueError):
            batch.submit(bad, authorized=True)
    send.assert_called_once()
    result = batch.submit(0, authorized=True)
    assert not result['ok'] and result['executed'] is None and result['code'] == 'UNKNOWN'
    with pytest.raises(ValueError):
        batch.submit(0, authorized=True)
    assert [c.args[1] for c in send.call_args_list] == ['compare_programs', 'execute_program']
    assert json.loads(send.call_args.args[2]) == dict(frame_id='f', **plan)


def test_guarded_move_keeps_explicit_approach_and_defaults_to_home(sdk):
    rua, send = sdk
    surface, end = [36, -15, 50], [44, -9, 39]
    guard = rua.move_guarded(surface, end, retract_mm=8, force_limit_n=2.5, contact_radius_mm=13, max_speed_mps=.02)
    assert guard == dict(type='move_guarded', surface_xyz_mm=surface, target_xyz_mm=end, retract_mm=8,
                         force_limit_n=2.5, contact_radius_mm=13, max_speed_mps=.02)
    minimal = rua.move_guarded(surface, end, retract_mm=2, force_limit_n=.5, arm='left')
    assert minimal == dict(type='move_guarded', surface_xyz_mm=surface, target_xyz_mm=end,
                           arm='left', retract_mm=2, force_limit_n=.5)
    for bad in (None, '123', [1, 2]):
        with pytest.raises(ValueError):
            rua.move_pose(surface, bad)
    send.assert_not_called()

    plan = rua.plan([dict(type='gripper', action='set', opening_mm=22),
                     rua.move_pose([27, -18, 59], [-19, -5, 58]), guard], arm='left')
    batch = rua.Batch('f', [plan])
    send.return_value = comparison(dict(index=0, ok=True, code='OK', runtime_checks=['contact']))
    assert batch.compare()['passed_indices'] == [0]
    checked = dict(plan, finish='home')
    assert json.loads(send.call_args.args[2]) == dict(frame_id='f', programs=[checked])
    send.return_value = dict(ok=True, code='OK', steps=[dict(arm='left', stage='move_guarded',
                                                            contact=dict(released=True))])
    result = batch.submit(0, authorized=True)
    assert result['code'] == 'UNCONFIRMED' and not result['ok'] and result['executed']
    assert json.loads(send.call_args.args[2]) == dict(frame_id='f', **checked)
    assert send.call_count == 2


@pytest.mark.parametrize('reason', ['user_requested', 'continuation'])
def test_contact_hold_requires_explicit_exception_and_never_implies_home(sdk, reason):
    rua, send = sdk
    actions = [rua.move_guarded([36, -15, 50], [44, -9, 39], retract_mm=8, force_limit_n=2)]
    for bad in (None, 'faster'):
        plan = rua.plan(actions, arm='right', finish='hold', hold_reason=bad)
        rejected = rua.compare('f', [plan])
        assert rejected['code'] == 'INVALID_REQUEST' and rejected['sent'] is False
        assert 'programs[0].hold_reason' in rejected['message']
    for command in ('preview', 'execute-program'):
        rejected = rua.call(command, '--brief', '--frame-id', 'f', '--arm', 'right', '--finish', 'hold',
                            '--actions', actions)
        assert not rejected['ok'] and rejected['sent'] is False
    send.assert_not_called()
    plan = rua.plan(actions, arm='right', finish='hold', hold_reason=reason)
    batch = rua.Batch('f', [plan])
    send.return_value = comparison(dict(index=0, ok=True, code='OK', runtime_checks=['contact']))
    assert batch.compare()['passed_indices'] == [0]
    checked = json.loads(send.call_args.args[2])['programs'][0]
    assert checked == dict(arm='right', actions=actions, finish='hold')
    send.return_value = dict(ok=True, code='OK', steps=[dict(arm='right', stage='move_guarded',
                                                            contact=dict(released=True))],
                             arm_finish={'right': dict(status='local_retract')})
    result = batch.submit(0, authorized=True)
    assert result['ok'] and result['arm_finish']['right']['status'] == 'local_retract'
    assert json.loads(send.call_args.args[2]) == dict(frame_id='f', **checked)
    assert send.call_count == 2


@pytest.mark.parametrize('bad', [dict(contact_radius_mm=4), dict(contact_radius_mm=48), dict(retract_mm=1),
                                 dict(force_limit_n=.49), dict(force_limit_n=12.1), dict(max_speed_mps=.081)])
def test_guarded_limits_are_not_clamped_or_sent(sdk, bad):
    rua, send = sdk
    options = dict(retract_mm=10, force_limit_n=2) | bad
    move = rua.move_guarded([40, 10, 30], [45, 20, 25], **options)
    batch = rua.Batch('frame', [rua.plan([move], arm='right')])
    rejected = batch.compare()
    assert rejected['code'] == 'INVALID_REQUEST' and rejected['sent'] is False
    with pytest.raises(ValueError):
        batch.submit(0, authorized=True)
    send.assert_not_called()


def test_inspect_is_read_only_by_default_and_scan_needs_an_arm(sdk):
    rua, send = sdk
    send.return_value = dict(ok=True, code='OK', steps=[], inspection=dict(frame_id='f'), geometry=dict(count=10))
    result = rua.inspect('f', [113, 92])
    assert result['ok'] and result['executed'] is False
    assert send.call_args.args[1] == 'analyze_region'
    assert json.loads(send.call_args.args[2]) == dict(frame_id='f', target_uv=[113, 92], scan='off')
    assert rua.inspect('f', [113, 92], scan='auto')['sent'] is False
    send.assert_called_once()


def test_inspect_suggestions_are_opt_in_and_do_not_choose_a_grasp(sdk):
    rua, send = sdk
    suggestions = [dict(xyz_mm=[10, 20, 30], rpy_deg=[-19, -5, 58])]
    send.return_value = dict(ok=True, code='OK', steps=[dict(stage='scan_return', arm='right')],
                             inspection=dict(frame_id='returned'), geometry=dict(grasp_suggestions=suggestions))
    result = rua.inspect('f', (12, 71), arm='right', scan='auto', suggest_grasps=True)
    assert result['ok'] and result['executed'] is True and result['frame_id'] == 'returned'
    assert result['geometry']['grasp_suggestions'] == suggestions
    send.assert_called_once()
    assert send.call_args.args[1] == 'analyze_region'
    assert json.loads(send.call_args.args[2]) == dict(frame_id='f', target_uv=[12, 71], scan='auto',
                                                    arm='right', suggest_grasps=True)


def test_inspection_pair_is_explicit_and_sent_in_original_order(sdk):
    rua, send = sdk
    for options in (dict(arm='auto'), dict(arm=None), dict(scan='off'), dict(view_yaw_deg=0),
                    *(dict(view_yaws_deg=p) for p in [(0, 29.9), (-70, 60), (-180, 180), (181, 90), (0, float('inf'))])):
        settings = dict(scan='always', arm='left', view_yaws_deg=[5, 60]) | options
        result = rua.inspect('f', [128, 219], **settings)
        assert result['code'] == 'INVALID_REQUEST' and result['sent'] is result['executed'] is False
    for bad in [('0', 60), (False, 51)]:
        with pytest.raises(TypeError):
            rua.inspect('f', [128, 219], arm='right', scan='always', view_yaws_deg=bad)
    for bad in ['30', [0], [0, 30, 60]]:
        with pytest.raises(ValueError):
            rua.inspect('f', [128, 219], arm='right', scan='auto', view_yaws_deg=bad)
    send.assert_not_called()
    pair = [174., -140.]
    send.return_value = dict(ok=True, code='OK', steps=[], geometry=dict(count=23),
                             inspection=dict(frame_id='f', reason='sufficient', view_yaws_deg=pair))
    result = rua.inspect('f', [128, 219], arm='right', scan='auto', view_yaws_deg=tuple(pair))
    assert not result['executed'] and result['inspection']['view_yaws_deg'] == pair
    send.assert_called_once()
    assert json.loads(send.call_args.args[2]) == dict(frame_id='f', target_uv=[128, 219], arm='right',
                                                    scan='auto', view_yaws_deg=pair)


def test_explicit_view_is_not_a_grasp_or_an_implicit_permission(sdk):
    rua, send = sdk
    for fields in (dict(arm='right'), dict(scan='always', arm='auto'), dict(scan='auto')):
        result = rua.inspect('f', [12, 71], view_yaw_deg=0, **fields)
        assert result['code'] == 'INVALID_REQUEST' and result['executed'] is result['sent'] is False
    for yaw in (-180.001, 181, float('nan')):
        result = rua.inspect('f', [12, 71], arm='right', scan='always', view_yaw_deg=yaw)
        assert result['code'] == 'INVALID_REQUEST' and result['sent'] is False
    for yaw in (False, '30'):
        with pytest.raises(TypeError):
            rua.inspect('f', [12, 71], arm='right', scan='auto', view_yaw_deg=yaw)
    send.assert_not_called()
    send.return_value = dict(ok=True, code='OK', steps=[dict(stage='inspect', arm='right')],
                             inspection=dict(frame_id='returned', view_yaw_deg=-46.5), geometry=dict(count=17))
    result = rua.inspect('f', [12, 71], arm='right', scan='always', view_yaw_deg=-46.5)
    assert result['executed'] and result['inspection']['view_yaw_deg'] == -46.5
    assert json.loads(send.call_args.args[2]) == dict(frame_id='f', target_uv=[12, 71], arm='right',
                                                    scan='always', view_yaw_deg=-46.5)
    send.assert_called_once()


def test_agent_can_compare_and_submit_just_a_receive_from_an_existing_hold(sdk):
    rua, send = sdk
    actions = [dict(type='gripper', arm='left', action='close', receive_from='right')]
    part = rua.segment(actions)
    batch = rua.Batch('fresh', [part])
    send.return_value = comparison(dict(index=0, ok=True, code='OK'))
    assert batch.compare()['passed_indices'] == [0]
    plan = dict(actions=actions, finish='hold')
    assert json.loads(send.call_args.args[2]) == dict(frame_id='fresh', programs=[plan])
    state = dict(left='holding', right='holding', same_load=True)
    send.return_value = dict(ok=True, code='OK', steps=[dict(arm='left', stage='close', same_load=True)],
                             grip_state=state)
    result = batch.submit(0, authorized=True)
    assert result['grip_state'] == state and result['transfers'][0]['same_load'] is True
    assert json.loads(send.call_args.args[2]) == dict(frame_id='fresh', **plan)
    with pytest.raises(ValueError):
        batch.submit(0, authorized=True)


def test_client_requires_tracking_only_when_a_new_pickup_continues(sdk):
    rua, send = sdk
    close = dict(type='gripper', action='close')
    release = dict(type='gripper', action='open')
    contact = dict(type='gripper', action='close', arm='right', receive_from='left')
    first = rua.segment([close], arm='left')
    completed = rua.segment([close, release], arm='left')
    transferred = rua.segment([close, contact, dict(release, release_to='right')], arm='left')
    chosen = rua.plan([close], arm='left', finish='hold', hold_reason='user_requested')
    evidence = dict(mode='tracked', samples=202, pad_cells=[22, 49])
    programs = [first, completed, transferred, chosen]
    send.return_value = comparison(*(dict(index=i, ok=True, code='OK', grasp=dict(payload=evidence))
                                     for i in range(len(programs))))
    batch = rua.Batch('fresh', programs)
    assert batch.compare()['passed_indices'] == [0, 1, 2, 3]
    plans = json.loads(send.call_args.args[2])['programs']
    expected = close | dict(require_tracked_payload=True)
    assert plans[0]['actions'] == [expected] and plans[1]['actions'] == [close, release]
    assert plans[2]['actions'] == [expected, contact, dict(release, release_to='right')]
    assert plans[3]['actions'] == [close] and first['actions'] == [close]
    send.return_value = dict(ok=True, code='OK', steps=[], preview=[], grasp=dict(payload=evidence))
    assert rua.check_program('fresh', first)['ok']
    assert json.loads(send.call_args.args[2]) == dict(frame_id='fresh', **plans[0])
    send.return_value = dict(ok=True, code='OK', steps=[dict(stage='close', arm='left')],
                             grasp=dict(payload=evidence))
    assert batch.submit(0, authorized=True)['executed']
    assert json.loads(send.call_args.args[2]) == dict(frame_id='fresh', **plans[0])


def test_continuation_rejects_conflicting_or_missing_tracking_evidence(sdk):
    rua, send = sdk
    close = dict(type='gripper', action='close', arm='left')
    disabled = rua.segment([dict(close, require_tracked_payload=False)])
    assert rua.compare('f', [disabled])['sent'] is False
    send.assert_not_called()
    for unverified in (None, dict(mode='static', samples=0), dict(mode='tracked', samples=0)):
        send.return_value = comparison(dict(index=0, ok=True, code='OK', grasp=dict(payload=unverified)))
        batch = rua.Batch('f', [rua.segment([close])])
        report = batch.compare()
        assert not report['passed_indices'] and report['evaluations'][0]['code'] == 'UNCONFIRMED'
        with pytest.raises(ValueError):
            batch.submit(0, authorized=True)
    assert send.call_count == 3


def test_missing_payload_after_dispatch_cannot_be_mistaken_for_a_rejected_request(sdk):
    rua, send = sdk
    actions = [dict(type='gripper', action='close', arm='left', require_tracked_payload=True)]
    send.return_value = dict(ok=True, code='OK', steps=[])
    result = rua.call('execute-program', '--brief', '--frame-id', 'f', '--actions', actions)
    assert not result['ok'] and result['code'] == 'UNCONFIRMED' and result['executed'] is None
    send.assert_called_once()
