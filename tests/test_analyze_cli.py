"""Offline wire, motion evidence and local diagnostics for region analysis."""
import importlib
import json
from pathlib import Path
import sys
from unittest.mock import Mock

import pytest

SKILL = Path(__file__).resolve().parents[1] / 'skills' / 'piperx-rua'
ANALYZE = ('analyze-region', '--frame-id', '001', '--target', '231', '156')
ROI = ('--frame-id', '001', '--roi', '20', '30', '50', '60', '--z-range', '90', '100')
BAND = dict(z_range_mm=[20, 30], count=110, min_mm=[1, 5, 21], max_mm=[13, 21, 30],
            span_mm=[12, 16, 9], median_mm=[7, 13, 25])
GEOMETRY = dict(count=610, anchor_mm=[7, 12, 45], support_mm=10, rim_mm=20, height_mm=35,
                min_mm=[1, 5, 12], max_mm=[14, 22, 45], span_mm=[13, 17, 33], median_mm=[7, 13, 28],
                bands=[BAND], points_mm=[[7, 13, 25]] * 512, low_evidence=False)
STEPS = [dict(stage=stage, arm='right') for stage in ('inspect', 'inspect', 'scan_return')]


@pytest.fixture
def client(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(SKILL))
    cli = importlib.import_module('cli')
    monkeypatch.setattr(importlib.import_module('receipts'), 'DIRECTORY', tmp_path.resolve() / 'rua')
    conn = Mock()
    monkeypatch.setattr(cli, 'HTTPConnection', Mock(return_value=conn))

    def run(*args, reply=None, status=200):
        monkeypatch.setattr(sys, 'argv', ['cli', *args])
        response = conn.getresponse.return_value
        response.status = status
        response.read.return_value = json.dumps(reply).encode()
        return cli.request()

    return run, conn


@pytest.mark.parametrize('options,mode,arm,moved', [
    ([], 'off', None, False),
    (['--scan', 'off', '--arm', 'right'], 'off', 'right', False),
    (['--scan', 'auto', '--arm', 'left'], 'auto', 'left', False),
    (['--scan', 'auto', '--arm', 'auto'], 'auto', 'auto', True),
    (['--scan', 'always', '--arm', 'right'], 'always', 'right', True),
])
@pytest.mark.parametrize('brief', [False, True])
def test_analyze_one_post_and_local_evidence(client, options, mode, arm, moved, brief):
    run, conn = client
    inspection = dict(mode=mode, reason='occluded' if moved else 'sufficient',
                      frame_id='002' if moved else '001', views=[dict(camera='head_overview')])
    if moved:
        inspection.update(arm='right')
    reply = dict(ok=True, code='OK', steps=STEPS if moved else [], geometry=GEOMETRY, inspection=inspection)
    result = run(*ANALYZE, *options, *(['--brief'] if brief else []), reply=reply)
    assert result['ok'] and result['executed'] is moved
    assert result['inspection']['reason'] == inspection['reason']
    if brief:
        assert result['frame_id'] == inspection['frame_id']
        assert 'steps' not in result and 'points_mm' not in result['geometry']
        assert result['geometry']['low_evidence'] is False and result['geometry']['height_mm'] == 35
        assert result['geometry']['bands'] == [{k: BAND[k] for k in ('z_range_mm', 'count', 'span_mm', 'median_mm')}]
        if moved:
            assert result['scan_arm'] == 'right' and result['last_stage'] == 'scan_return'
    else:
        assert result['geometry'] == GEOMETRY and result['inspection'] == inspection
    uid = result['diagnostics_id']
    assert run('diagnostics', uid, '--section', 'geometry')['result'] == GEOMETRY
    assert run('diagnostics', uid, '--section', 'inspection')['result'] == inspection
    conn.request.assert_called_once()
    method, path, body, _ = conn.request.call_args.args
    assert (method, path) == ('POST', '/api/analyze_region')
    expected = dict(frame_id='001', target_uv=[231, 156], scan=mode)
    if arm:
        expected['arm'] = arm
    assert json.loads(body) == expected


@pytest.mark.parametrize('mode', ['auto', 'always'])
def test_scan_never_defaults_to_both_arms(client, mode):
    run, conn = client
    result = run(*ANALYZE, '--scan', mode, '--brief')
    assert not result['ok'] and result['code'] == 'INVALID_REQUEST' and '--arm' in result['message']
    assert result['sent'] is result['executed'] is False
    conn.request.assert_not_called()


@pytest.mark.parametrize('code,steps,executed', [
    ('INSUFFICIENT_POINTS', [], False), ('INSUFFICIENT_POINTS', STEPS, True),
    ('ESTOP_ACTIVE', STEPS[:1], True), ('ESTOP_ACTIVE', [], None),
    ('UNKNOWN', [], None), ('TIMEOUT', [], None), ('SENSOR_ERROR', [], None), ('BUSY', [], False),
])
def test_analysis_rejection_is_not_a_retry(client, code, steps, executed):
    run, conn = client
    reply = dict(ok=False, code=code, steps=steps, inspection=dict(mode='auto', reason='sparse'))
    result = run(*ANALYZE, '--scan', 'auto', '--arm', 'right', '--brief', reply=reply)
    assert not result['ok'] and result['code'] == code and result['executed'] is executed
    assert result['inspection']['reason'] == 'sparse'
    assert run('diagnostics', result['diagnostics_id'])['result'] == reply
    conn.request.assert_called_once()


@pytest.mark.parametrize('options', [[], ['--brief']])
def test_analysis_timeout_does_not_imply_no_motion(client, options):
    run, conn = client
    conn.getresponse.side_effect = TimeoutError('no reply')
    result = run(*ANALYZE, '--scan', 'auto', '--arm', 'left', *options)
    assert not result['ok'] and result['code'] == 'UNKNOWN' and result['executed'] is None
    assert run('diagnostics', result['diagnostics_id'])['result']['code'] == 'UNKNOWN'
    conn.request.assert_called_once()


@pytest.mark.parametrize('command,path', [('measure', '/api/measure_geometry'), ('cloud', '/api/get_pointcloud')])
@pytest.mark.parametrize('code,status', [('OK', 200), ('EMPTY_SELECTION', 200), ('EMPTY_SELECTION', 400),
                                         ('INSUFFICIENT_POINTS', 200), ('SENSOR_ERROR', 200), ('INVALID_REQUEST', 422)])
def test_fixed_view_diagnostics_only_on_error(client, command, path, code, status):
    run, conn = client
    reply = dict(ok=code == 'OK', code=code, count=0)
    if code == 'EMPTY_SELECTION':
        reply.update(raw_z_range_mm=[4.5, 39.8])
    result = run(command, *ROI, reply=reply, status=status)
    if code == 'OK':
        assert result == reply
    else:
        assert not result['ok'] and result['code'] == code
        if code == 'EMPTY_SELECTION':
            assert result['raw_z_range_mm'] == reply['raw_z_range_mm']
        uid = result.pop('diagnostics_id')
        assert run('diagnostics', uid)['result'] == result
    conn.request.assert_called_once()
    method, route, body, _ = conn.request.call_args.args
    assert (method, route) == ('POST', path)
    assert json.loads(body) == dict(frame_id='001', cam_id='head_overview', stride=4,
                                    roi=[[20, 30], [50, 60]], z_range_mm=[90, 100])


@pytest.mark.parametrize('missing', ['steps', 'geometry', 'inspection'])
def test_incomplete_analysis_is_not_confirmed(client, missing):
    run, conn = client
    reply = dict(ok=True, code='OK', steps=[], geometry=GEOMETRY, inspection=dict(frame_id='001'))
    del reply[missing]
    result = run(*ANALYZE, '--brief', reply=reply)
    assert not result['ok'] and result['code'] == 'UNCONFIRMED'
    if missing == 'steps':
        assert result['executed'] is None
    conn.request.assert_called_once()


@pytest.mark.parametrize('args,stage', [
    (('measure', *ROI), 'measure_geometry'), (('cloud', *ROI), 'get_pointcloud'),
    (('pixel2world', '--cam', 'table_side', '--u', '1', '--v', '2'), 'pixel_to_3d'),
    (('look',), 'look'), (('observe',), 'observe'),
])
def test_sensor_busy_receipt_on_legacy_or_current_server(client, args, stage):
    run, conn = client
    reply = dict(ok=False, code='BUSY')
    if args[0] == 'cloud':
        reply.update(busy_reason='exclusive_sensor', blocking_action='look')
    result = run(*args, reply=reply)
    assert result['executed'] is False and result['failed_stage'] == stage
    assert reply.items() <= result.items()
    uid = result.pop('diagnostics_id')
    assert run('diagnostics', uid)['result'] == result
    conn.request.assert_called_once()


@pytest.mark.parametrize('operation,error,code,phase,sent', [
    ('connect', TimeoutError(), 'CONNECT_TIMEOUT', 'connect', False),
    ('connect', ConnectionRefusedError(), 'CONNECT_FAILED', 'connect', False),
    ('request', ConnectionResetError(), 'SENSOR_TRANSPORT', 'send', None),
    ('getresponse', TimeoutError(), 'SENSOR_TIMEOUT', 'response', True),
])
def test_look_connection_and_capture_failures_are_distinct(client, operation, error, code, phase, sent):
    run, conn = client
    getattr(conn, operation).side_effect = error
    result = run('look')
    assert result['code'] == code and result['failure_phase'] == phase
    assert result['sent'] is sent and not result['executed'] and result['failed_stage'] == 'look'
    assert run('diagnostics', result['diagnostics_id'])['result']['code'] == code
    conn.connect.assert_called_once()
    assert conn.request.call_count == int(sent is not False)
    if sent:
        conn.sock.settimeout.assert_called_once_with(8)
