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
