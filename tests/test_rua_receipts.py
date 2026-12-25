"""Keep the agent fast path small and fail closed without replaying requests."""
import importlib
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
SKILL = ROOT / 'skills' / 'piperx-rua'


def test_progressive_entry_budget():
    assert (ROOT/'AGENTS.md').stat().st_size <= 1000
    skill = (SKILL/'SKILL.md').read_text(encoding='utf8')
    assert len(skill.encode()) <= 1800 and 'tidy-item --brief --scan auto' in skill
    for topic in ('grasp', 'trajectory', 'perception', 'bimanual', 'recovery'):
        assert topic+'.md' in skill and (SKILL/'references'/(topic+'.md')).is_file()
    assert 'execute-program' not in skill and 'PROGRESS.md' not in skill


@pytest.fixture
def client(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(SKILL))
    cli = importlib.import_module('cli')
    receipts = importlib.import_module('receipts')
    monkeypatch.setattr(receipts, 'DIRECTORY', tmp_path.resolve()/'rua')
    monkeypatch.setattr(cli, 'send', lambda *_a, **_k: pytest.fail('unexpected HTTP'))
    return cli, receipts


@pytest.mark.parametrize('code,stages,executed', [
    ('GRIPPER_CLEARANCE', [], False), ('STALE_FRAME', [], False), ('BUSY', [], False),
    ('SEGMENTATION_FAILED', ['inspect', 'scan_return'], True), ('ESTOP_ACTIVE', [], None),
    ('ESTOP_ACTIVE', ['inspect'], True), ('PLACEMENT_UNCONFIRMED', ['approach', 'open'], True),
])
def test_failure_receipts(client, code, stages, executed):
    cli, receipts = client
    result = dict(ok=False, code=code, message='停止', failed_index=0,
                  steps=[dict(arm='left', stage=stage) for stage in stages])
    brief = receipts.receipt('tidy-item', result)
    assert brief['code'] == code and brief['executed'] is executed and not brief['ok']
    assert brief['failed_index'] == 0 and brief['message'] == '停止'
    if 'inspect' in stages:
        assert brief['scan_arm'] == 'left' and brief['last_stage'] == stages[-1]
    assert receipts.read(brief['diagnostics_id'], 'all')['result'] == result


def test_single_dispatch_and_offline_detail(client, monkeypatch):
    cli, receipts = client
    sent = []

    def send(method, route, body, **kwargs):
        sent.append((method, route, json.loads(body)))
        return dict(ok=True, code='OK', selected_arm='left', steps=[dict(stage='close', arm='left')])

    monkeypatch.setattr(cli, 'send', send)
    args = ['cli', 'execute-program', '--arm', 'left', '--frame-id', 'f', '--actions', '[]']
    monkeypatch.setattr(sys, 'argv', args + ['--brief'])
    brief = cli.request()
    assert brief['ok'] and brief['executed'] and 'steps' not in brief
    assert sent == [('POST', 'execute_program', dict(arm='left', frame_id='f', actions=[]))]
    monkeypatch.setattr(sys, 'argv', ['cli', 'diagnostics', brief['diagnostics_id'], '--section', 'steps'])
    assert cli.request()['result'][0]['stage'] == 'close' and len(sent) == 1
    monkeypatch.setattr(sys, 'argv', args)
    assert cli.request()['steps'][0]['stage'] == 'close' and sent[0] == sent[1]


def test_unknown_dispatch_and_invalid_id(client, monkeypatch):
    cli, receipts = client
    calls = []

    def timeout(*args, **kwargs):
        calls.append(args)
        raise TimeoutError('disconnected')

    monkeypatch.setattr(cli, 'send', timeout)
    monkeypatch.setattr(sys, 'argv', ['cli', 'tidy-item', '--brief', '--frame-id', 'f', '--scan', 'auto',
                                      '--target', '35', '62', '--destination', '87', '52'])
    brief = cli.request()
    assert brief['executed'] is None and not brief['ok'] and brief['code'] == 'UNKNOWN'
    assert len(calls) == 1 and json.loads(calls[0][2])['scan'] == 'auto'
    for uid in ('../secret', 'C:/tmp/x', 'f'*31, 'f'*32):
        monkeypatch.setattr(sys, 'argv', ['cli', 'diagnostics', uid])
        with pytest.raises(ValueError):
            cli.request()
    assert len(calls) == 1


def test_missing_evidence_and_disk_error(client):
    _, receipts = client
    receipts.DIRECTORY.write_text('blocked')
    result = dict(ok=True, code='OK', steps=[dict(stage='open', arm='right')])
    incomplete = receipts.receipt('tidy-item', result)
    assert not incomplete['ok'] and incomplete['executed'] and incomplete['code'] == 'UNCONFIRMED'
    result['verification'] = dict(confirmed=True, head_path='frame.png')
    brief = receipts.receipt('tidy-item', result)
    assert brief['ok'] and brief['image'] == 'frame.png' and brief['diagnostics_unavailable']


def test_preflight_is_not_the_last_successful_scan(client):
    _, receipts = client
    failed = dict(ok=False, code='SELF_COLLISION', failed_arm='left', failed_stage='approach',
                  failure_phase='preflight', failed_index=3, failed_waypoint_idx=4,
                  collision=dict(parts=['right_shank1', 'left_gripper_base']),
                  steps=[dict(arm='left', stage=s, code='OK') for s in ('inspect', 'inspect', 'scan_return')])
    report = receipts.receipt('tidy-item', failed)
    assert report['last_stage'] == 'scan_return' and report['executed']
    assert report['failure_phase'] == 'preflight' and report['failed_stage'] == 'approach'
    assert report['failed_arm'] == 'left' and report['failed_waypoint_idx'] == 4
    assert report['collision'] == failed['collision']
    ok = receipts.receipt('preview', dict(ok=True, code='OK', steps=[]))
    assert ok['ok'] and ok['executed'] is False
    row = dict(ok=False, code='GRIPPER_CLEARANCE', obstruction=dict(part='pad'), steps=[])
    reject = receipts.receipt('evaluate-grasp', row)
    assert reject['executed'] is False and reject['obstruction']['part'] == 'pad'
    assert receipts.read(reject['diagnostics_id'], 'all')['result'] == row
