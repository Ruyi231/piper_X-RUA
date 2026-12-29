"""The JSON pipe must work with both native Windows and UTF-8 callers."""
import json
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

SKILL = Path(__file__).resolve().parents[1] / 'skills' / 'piperx-rua'


@pytest.mark.parametrize('encoding', ['gbk', 'utf-8', None])
def test_redirected_cli_round_trips_localized_receipts(tmp_path, encoding):
    # Run the actual entrypoint against an isolated archive, without HTTP.
    folder = tmp_path/'skills'/'piperx-rua'
    folder.mkdir(parents=True)
    for name in ('cli.py', 'receipts.py'):
        shutil.copyfile(SKILL/name, folder/name)
    archive = tmp_path/'logs'/'rua'
    archive.mkdir(parents=True)
    uid = 'a'*32
    row = dict(code='SELF_COLLISION', message='航点 0: 指杆与掌部碰撞，间隙 −1.4 mm', path='D:/相机/图📷.png')
    (archive/f'{uid}.json').write_text(json.dumps(dict(evaluations=[row]), ensure_ascii=False), encoding='utf8')
    process = subprocess.run([sys.executable, '-B', str(folder/'cli.py'), 'diagnostics', uid,
                              '--section', 'evaluations'], encoding=encoding, capture_output=True,
                             text=True, timeout=10, check=True)
    assert process.stdout.isascii() and not process.stderr
    assert json.loads(process.stdout)['result'] == [row]


@pytest.fixture
def sdk(tmp_path, monkeypatch):
    import importlib
    from unittest.mock import Mock

    monkeypatch.syspath_prepend(str(SKILL))
    rua = importlib.import_module('rua')
    receipts = importlib.import_module('receipts')
    monkeypatch.setattr(receipts, 'DIRECTORY', tmp_path.resolve()/'rua')
    send = Mock()
    monkeypatch.setattr(rua.cli, 'send', send)
    return rua, send


def plans():
    return [dict(arm='left', actions=[dict(type='move_linear', target_xyz_mm=[-60, 0, 145])])]


def test_in_process_compare_preserves_batch_and_no_global_io(sdk, monkeypatch, capsys):
    rua, send = sdk
    monkeypatch.setattr(subprocess, 'run', lambda *a, **kw: pytest.fail('no child process'))
    argv, stdin = sys.argv, sys.stdin
    rejected = dict(index=0, ok=False, code='SELF_COLLISION', message='航点 0：左右臂碰撞')
    send.return_value = dict(ok=True, code='OK', steps=[], preflight='geometry', evaluations=[rejected])
    r = rua.compare('frame', plans(), repair_retreat=True)
    assert r['ok'] and r['executed'] is False and not r['passed_indices']
    assert r['evaluations'] == [rejected] and sys.argv is argv and sys.stdin is stdin
    assert not capsys.readouterr().out
    send.assert_called_once()
    method, route, body = send.call_args.args
    assert (method, route) == ('POST', 'compare_programs')
    assert json.loads(body) == dict(frame_id='frame', programs=plans(), repair_retreat=True)


def test_sdk_sends_one_request_per_call_and_never_retries(sdk):
    rua, send = sdk
    p = plans()[0]
    pose = dict(xyz_mm=[1, 2, 3], rpy_deg=[0, 0, 0], opening_mm=45, expected_width_mm=35)
    send.return_value = dict(ok=True, code='OK', steps=[])
    assert rua.evaluate_grasps('f', 'left', [pose])['ok']
    assert rua.preview('f', p['actions'], arm=p['arm'])['ok']
    send.side_effect = TimeoutError('no response')
    r = rua.call('execute-program', '--brief', '--frame-id', 'f', '--arm', 'left', '--actions', p['actions'])
    assert not r['ok'] and r['code'] == 'UNKNOWN' and r['executed'] is None
    assert [c.args[1] for c in send.call_args_list] == ['evaluate_grasps', 'preview_trajectory', 'execute_program']
    assert rua.compare('f', [])['sent'] is False
    assert rua.compare('f', [float('nan')])['sent'] is False
    assert send.call_count == 3


def test_preassigned_receipt_recovers_only_this_geometry_comparison(sdk):
    rua, send = sdk
    row = dict(index=0, ok=False, code='SELF_COLLISION', message='指杆与掌部干涉', failed_index=0)
    reply = dict(ok=True, code='OK', preflight='geometry', steps=[], evaluations=[row])
    send.return_value = reply
    uid = rua.new_id()
    # Deliberately discard the entire response, including diagnostics_id.
    rua.compare('f', plans(), repair_retreat=True, receipt_id=uid)
    recovered = rua.recover_comparison(uid, 'f', plans(), repair_retreat=True)
    assert recovered['diagnostic_only'] and 'passed_indices' not in recovered
    assert recovered['result']['executed'] is False and recovered['result']['evaluations'] == [row]
    assert rua.call('diagnostics', uid)['result'] == reply
    for frame, programs, repair in [('other', plans(), True), ('f', plans()*2, True), ('f', plans(), False)]:
        assert not rua.recover_comparison(uid, frame, programs, repair_retreat=repair)['ok']
    assert not rua.compare('f', plans(), receipt_id=uid)['ok']  # no overwrite, no second send
    assert not rua.recover_comparison(rua.new_id(), 'f', plans())['ok']
    assert not rua.recover_comparison('../file', 'f', plans())['ok']
    assert not rua.compare('f', plans(), receipt_id='../file')['ok']
    assert not rua.call('execute-program', '--brief', '--arm', 'left', '--frame-id', 'f',
                        '--actions', plans()[0]['actions'], '--receipt-id', uid)['ok']
    send.assert_called_once()


@pytest.mark.parametrize('failure', ['timeout', 'stale', 'physics', 'incomplete', 'steps', 'truncated', 'motion'])
def test_recovery_does_not_replay_or_promote_untrusted_results(sdk, failure):
    rua, send = sdk
    import receipts
    row = dict(index=0, ok=True, code='OK')
    reply = dict(ok=True, code='OK', preflight='geometry', steps=[], evaluations=[row])
    uid = rua.new_id()
    if failure == 'timeout':
        send.side_effect = TimeoutError('no response')
    elif failure == 'stale':
        reply.update(ok=False, code='STALE_FRAME')
    elif failure == 'physics':
        reply.update(preflight='physics')
    elif failure == 'incomplete':
        reply.update(evaluations=[])
    elif failure == 'steps':
        reply.update(steps=[dict(stage='inspect', arm='left')])
    send.return_value = reply
    if failure == 'motion':
        uid = receipts.receipt('execute-program', reply)['diagnostics_id']
    else:
        rua.compare('f', plans(), receipt_id=uid)
    if failure == 'truncated':
        (receipts.DIRECTORY/f'{uid}.json').write_text('{', encoding='utf8')
    result = rua.recover_comparison(uid, 'f', plans())
    assert not result['ok'] and 'result' not in result
    assert send.call_count == (0 if failure == 'motion' else 1)


def transfer(arm):
    other = 'right' if arm == 'left' else 'left'
    line = plans()[0]['actions'][0]
    close = dict(type='gripper', action='close', expected_width_mm=40)
    return dict(arm=arm, actions=[line, close, line, dict(line, arm=other),
                                 dict(close, arm=other, receive_from=arm), dict(type='gripper', action='open')])


@pytest.mark.parametrize('donor,receiver', [('left', 'right'), ('right', 'left')])
@pytest.mark.parametrize('explicit', [False, True])
def test_replan_hints_use_explicit_roles_segment_and_parts(sdk, donor, receiver, explicit):
    rua, send = sdk
    p = transfer(donor)
    if explicit:
        for action in p['actions']:
            if action['type'] == 'move_linear':
                action.update(type='move_pose', target_rpy_deg=[2, -9, 14])
    line = p['actions'][3]
    staged = rua.with_standby(p, line)
    assert staged['actions'][0] == line and staged['actions'][1:] == p['actions']
    assert not send.called
    with pytest.raises(ValueError):
        rua.with_standby(staged, line)
    with pytest.raises(ValueError):
        rua.with_standby(p, dict(line, arm=donor))
    with pytest.raises(ValueError):
        rua.with_standby(plans()[0], line)
    with pytest.raises(ValueError):
        rua.with_standby(p, p['actions'][4])

    def row(index, i, arm, *parts):
        return dict(index=index, ok=False, code='SELF_COLLISION', failure_phase='preflight',
                    failed_index=i, failed_arm=arm, collision=dict(kind='geometry', parts=list(parts)))
    rows = [row(0, 0, donor, receiver+'_shank1', donor+'_gripper_base'),
            row(1, 2, donor, donor+'_link3', receiver+'_link4'),
            row(2, 3, receiver, donor+'_link2', receiver+'_link4'),
            row(3, 1, donor, donor+'_link2', donor+'_link6')]
    send.return_value = dict(ok=True, code='OK', preflight='geometry', steps=[], evaluations=rows)
    batch = [p, p, p, staged]
    result = rua.compare('f', batch)
    assert json.loads(send.call_args.args[2])['programs'] == batch
    assert not result['passed_indices'] and not result['repaired_indices']
    a, b, c, d = result['evaluations']
    assert a['replan'] == dict(phase='pickup', focus='plan_standby', contact='grippers',
                               donor=donor, receiver=receiver, blocking_arm=receiver)
    assert b['replan']['phase'] == 'donor_carry' and b['replan']['contact'] == 'arm_links'
    assert c['replan']['focus'] == 'meeting_pose_and_entry' and c['replan']['blocking_arm'] == donor
    assert 'replan' not in d
    assert rua.recover_comparison(result['diagnostics_id'], 'f', batch)['result']['evaluations'] == result['evaluations']
    send.assert_called_once()


def test_segment_diagnostics_follow_explicit_transfer_not_second_close(sdk):
    rua, send = sdk
    plan = transfer('right')
    plan['actions'] = plan['actions'][2:]
    row = dict(index=0, ok=False, code='SELF_COLLISION', failure_phase='preflight',
               failed_index=1, failed_arm='left', collision=dict(kind='tcp'))
    send.return_value = dict(ok=True, code='OK', preflight='geometry', steps=[], evaluations=[row])
    verdict, = rua.compare('f', [plan])['evaluations']
    assert verdict['replan']['donor'] == 'right'
    assert verdict['replan']['phase'] == 'receiver_entry'
    assert json.loads(send.call_args.args[2])['programs'] == [plan]
    send.assert_called_once()
