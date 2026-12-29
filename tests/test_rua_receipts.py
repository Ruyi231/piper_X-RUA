"""Keep the agent fast path small and fail closed without replaying requests."""
import importlib
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
SKILL = ROOT / 'skills' / 'piperx-rua'


def test_progressive_entry_budget():
    agents = (ROOT/'AGENTS.md').read_bytes()
    entry = (SKILL/'SKILL.md').read_bytes()
    assert len(agents) <= 1000 and len(entry) <= 1800
    assert entry == (ROOT/'.agents'/'skills'/SKILL.name/'SKILL.md').read_bytes()
    root, skill = agents.decode('utf8'), entry.decode('utf8')
    for text in (root, skill):
        for key in ('RUA_FRAME', 'estop', '不拍照', 'Agent', 'RGB-D', '选臂', '部位', '6DOF', '整段动作',
                    '预检', '执行一次', '实动失败', '不重发'):
            assert key in text
    for topic in ('grasp', 'trajectory', 'perception', 'bimanual', 'recovery', 'compare', 'contact'):
        path = SKILL/'references'/(topic+'.md')
        assert path.name in skill and path.is_file()
        text = path.read_text(encoding='utf8')
        assert '`push`' not in text and '`press`' not in text
    assert not (SKILL/'references'/'shortcut.md').exists()
    for path in (ROOT/'AGENTS.md', *SKILL.rglob('*.md')):
        text = path.read_text(encoding='utf8')
        for removed in ('tidy-item', 'pick-place', 'tidy_item', 'pick_and_place', 'shortcut.md'):
            assert removed not in text, path
    for key in ('analyze-region', '--scan off', 'motion_enabled=true', 'move_pose', 'move_guarded',
                'compare-programs', '最多三轮', '不解锁', 'finish=home', 'home_verified'):
        assert key in skill
    assert 'execute-program' in skill and 'batch.submit' in skill and 'PROGRESS.md' not in skill
    assert all(word in skill for word in ('自主分段', 'rua.segment', 'grip_state'))
    assert '整案预检通过才' not in root and '每段预检' in root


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
    actions = [dict(type='gripper', action='close')]
    args = ['cli', 'execute-program', '--arm', 'left', '--frame-id', 'f', '--actions', json.dumps(actions)]
    monkeypatch.setattr(sys, 'argv', args + ['--brief'])
    brief = cli.request()
    assert brief['ok'] and brief['executed'] and 'steps' not in brief
    assert sent == [('POST', 'execute_program', dict(arm='left', frame_id='f', actions=actions))]
    monkeypatch.setattr(sys, 'argv', ['cli', 'diagnostics', brief['diagnostics_id'], '--section', 'steps'])
    assert cli.request()['result'][0]['stage'] == 'close' and len(sent) == 1
    monkeypatch.setattr(sys, 'argv', args)
    assert cli.request()['steps'][0]['stage'] == 'close' and sent[0] == sent[1]


@pytest.mark.parametrize('brief', [False, True])
@pytest.mark.parametrize('feedback', [None, {'right': dict(status='home_verified')},
                                      {'right': dict(status='home_verified', xyz_mm=[1, 2, 3], rpy_deg=[0, 0, 0],
                                                     home_pos_err_mm=.1, home_rot_err_deg=15)}])
def test_command_ok_without_final_feedback_is_not_home(client, monkeypatch, brief, feedback):
    cli, _ = client
    calls = []

    def old_server(*args, **kwargs):
        calls.append(args)
        return dict(ok=True, code='OK', arm_finish=feedback, steps=[dict(stage='return_home', arm='right', code='OK')])

    monkeypatch.setattr(cli, 'send', old_server)
    args = ['execute-program', '--arm', 'right', '--frame-id', 'f', '--finish', 'home',
            '--actions', json.dumps([dict(type='return_home')])]
    report = cli.request(args + (['--brief'] if brief else []))
    assert not report['ok'] and report['code'] == 'UNCONFIRMED'
    assert report['failed_stage'] == 'verify_finish' and len(calls) == 1
    if brief:
        assert report['executed'] is True


def test_unknown_dispatch_and_invalid_id(client, monkeypatch):
    cli, receipts = client
    calls = []

    def timeout(*args, **kwargs):
        calls.append(args)
        raise TimeoutError('disconnected')

    monkeypatch.setattr(cli, 'send', timeout)
    monkeypatch.setattr(sys, 'argv', ['cli', 'analyze-region', '--brief', '--frame-id', 'f', '--scan', 'auto',
                                      '--arm', 'left', '--target', '35', '62'])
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


@pytest.mark.parametrize('source', ['stdin', 'argument'])
def test_program_numeric_compatibility_and_identical_dispatch(client, monkeypatch, source):
    from io import StringIO
    from shared.schemas import ProgramRequest
    from pydantic import ValidationError

    cli, _ = client
    sent = []

    def send(method, route, body, **kwargs):
        sent.append((route, json.loads(body)))
        return dict(ok=True, code='OK', steps=[])

    monkeypatch.setattr(cli, 'send', send)
    actions = [dict(type='move_arc', target_xyz_mm=['-120', '-55.25', 60], clearance_mm='25'),
               dict(type='move_linear', target_xyz_mm=[0, 1, 2], target_rpy_deg=[0, '-30', 90]),
               dict(type='gripper', action='close', expected_width_mm='40'),
               dict(type='move_spline', waypoints=[dict(xyz_mm=['-2e1', 2, 3], rpy_deg=None)],
                    duration_s='1.5', max_speed_mps='0.25'),
               dict(type='gripper', arm='right', action='close', receive_from='left', expected_width_mm='40')]
    with pytest.raises(ValidationError):  # the HTTP contract itself must still be strict
        ProgramRequest(arm='left', frame_id='001', actions=actions)
    raw = json.dumps(actions)
    for command in ('preview', 'execute-program'):
        monkeypatch.setattr(sys, 'stdin', StringIO(raw))
        monkeypatch.setattr(sys, 'argv', ['cli', command, '--arm', 'left', '--frame-id', '001',
                                          '--actions', '-' if source == 'stdin' else raw])
        result = cli.request()
        assert result['ok']
        if command == 'preview':
            assert result['executed'] is False
        else:
            assert 'executed' not in result
    assert [s[0] for s in sent] == ['preview_trajectory', 'execute_program']
    assert sent[0][1] == sent[1][1] and sent[0][1]['frame_id'] == '001'
    program = ProgramRequest.model_validate(sent[0][1])
    assert program.actions[0].target_xyz_mm == (-120, -55.25, 60)
    assert program.actions[1].target_rpy_deg == (0, -30, 90)
    assert program.actions[3].waypoints[0].xyz_mm == (-20, 2, 3)
    assert program.actions[4].receive_from == 'left'


@pytest.mark.parametrize('bad', [None, True, ['-80'], {'value': -80}, '80mm', '1,5', ' 90', '+7',
                                'NaN', 'Infinity', '-1e999', '1e-999', float('nan'), float('inf'), 1e7])
def test_reject_invalid_coordinates_without_http(client, monkeypatch, bad):
    cli, receipts = client
    actions = [dict(type='move_linear', target_xyz_mm=[1, 2, 3]),
               dict(type='move_spline', waypoints=[dict(xyz_mm=[1, bad, 3], rpy_deg=[0, 'oops', 0])])]
    monkeypatch.setattr(sys, 'argv', ['cli', 'preview', '--arm', 'left', '--frame-id', 'f',
                                      '--brief', '--actions', json.dumps(actions)])
    result = cli.request()
    assert result['code'] == 'INVALID_REQUEST' and result['issue_count'] == 2
    assert result['sent'] is result['executed'] is False
    assert result['failed_index'] == 1 and result['failed_waypoint_idx'] == 0
    assert 'actions[1].waypoints[0].xyz_mm[1] (Y)' in result['message']
    monkeypatch.setattr(sys, 'argv', ['cli', 'diagnostics', result['diagnostics_id'], '--section', 'issues'])
    issues = cli.request()['result']
    assert issues[1]['axis'] == 'P' and 'oops' not in json.dumps(issues)


@pytest.mark.parametrize('raw', ['[]', '[', '[{"type":"return_home","type":"assert_grasp"}]',
                                 '[{"type":"move_linear","target_xyz_mm":[1,2,3],"max_speed_mps":"0.8"}]',
                                 '[{"type":"gripper","action":"close","expected_width_mm":"40","receive_from":"left"}]',
                                 '[{"type":"gripper","action":"close","min_opening_mm":0}]'])
def test_entire_program_validated_before_sending(client, monkeypatch, raw):
    cli, _ = client
    monkeypatch.setattr(sys, 'argv', ['cli', 'execute-program', '--arm', 'left', '--frame-id', 'f', '--actions', raw])
    result = cli.request()
    assert not result['ok'] and result['failure_phase'] == 'local_validation'
    assert result['sent'] is result['executed'] is False and not result['steps']


def test_batch_and_waypoint_inputs(client, monkeypatch):
    cli, _ = client
    sent = []

    def send(method, route, body, **kwargs):
        sent.append(json.loads(body))
        return dict(ok=True, code='OK')

    monkeypatch.setattr(cli, 'send', send)
    point = dict(xyz_mm=['-20', '40', 80], rpy_deg=['-15', 0, 0])
    monkeypatch.setattr(sys, 'argv', ['cli', 'check', '--arm', 'left', '--waypoints', json.dumps([point])])
    assert cli.request()['ok'] and sent[0]['waypoints'][0]['xyz_mm'][0] == -20
    pose = dict(point, opening_mm='70', expected_width_mm='40')
    monkeypatch.setattr(sys, 'argv', ['cli', 'evaluate-grasps', '--arm', 'left', '--frame-id', '5',
                                      '--candidates', json.dumps([pose])])
    assert cli.request()['ok'] and sent[1]['candidates'][0]['rpy_deg'][0] == -15
    assert sent[1]['candidates'][0]['opening_mm'] == 70 and len(sent) == 2


@pytest.mark.parametrize('command', ['preview', 'execute-program'])
@pytest.mark.parametrize('failure', [422, 'timeout', 'ESTOP_ACTIVE', 'STALE_FRAME', 'BUSY'])
def test_validation_does_not_replay_a_dispatched_request(client, monkeypatch, command, failure):
    cli, _ = client
    calls = []

    def send(method, route, body, **kwargs):
        calls.append(route)
        if failure == 'timeout':
            raise TimeoutError('no reply')
        if failure == 422:
            return dict(ok=False, status=422)
        return dict(ok=False, code=failure, steps=[])

    monkeypatch.setattr(cli, 'send', send)
    monkeypatch.setattr(sys, 'argv', ['cli', command, '--arm', 'left', '--frame-id', 'f', '--brief',
                                      '--actions', '[{"type":"move_arc","target_xyz_mm":["-12",0,100]}]'])
    result = cli.request()
    assert not result['ok'] and len(calls) == 1
    assert 'sent' not in result and result.get('failure_phase') != 'local_validation'
    if command == 'execute-program' and failure == 'timeout':
        assert result['executed'] is None
