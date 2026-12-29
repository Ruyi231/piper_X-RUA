"""Small agent receipts; local drill-down never contacts the simulation."""
import json
import math
from pathlib import Path
import re
from uuid import uuid4

DIRECTORY = Path(__file__).resolve().parents[2] / 'logs' / 'rua'


def _path(uid):
    if not re.fullmatch('[0-9a-f]{32}', uid):
        raise ValueError('invalid diagnostics id')
    return DIRECTORY / (uid + '.json')


def reserve(uid):
    """An explicit id must be fresh before dispatch, never overwrite a past result."""
    path = _path(uid)
    if DIRECTORY.resolve() != DIRECTORY:
        raise OSError('redirected diagnostics directory')
    DIRECTORY.mkdir(parents=True, exist_ok=True)
    return path.open('x', encoding='utf-8')


def _load(uid):
    path = _path(uid)
    if not path.is_file() or path.resolve() != path:
        raise ValueError('diagnostics not found')
    report = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(report, dict):
        raise ValueError('invalid diagnostics')
    return report


def read(uid, section):
    report = _load(uid)
    report.pop('_comparison_request', None)
    # A successful read does not imply the original action succeeded.
    return dict(ok=True, diagnostics_id=uid, result=report if section == 'all' else report.get(section))


def analysis_executed(result):
    """A scan request may complete from fixed views alone, even in auto mode."""
    steps = result.get('steps')
    if steps:
        return True
    if result.get('status') == 422:
        return False
    # Do not infer no motion from an interruption or unknown error. SENSOR_ERROR
    # can also mean a camera timeout, so only trust explicit no-motion outcomes.
    if steps == [] and result.get('code') in (
        'OK', 'INVALID_REQUEST', 'BUSY', 'UNSUPPORTED', 'STALE_FRAME', 'INSUFFICIENT_POINTS',
        'SEGMENTATION_FAILED', 'GRIPPER_CLEARANCE', 'IK_UNREACHABLE', 'JOINT_LIMIT',
        'TRAJECTORY_LIMIT', 'WORKSPACE_LIMIT', 'SELF_COLLISION', 'TABLE_COLLISION', 'OBSTACLE_COLLISION',
    ):
        return False
    return None


def _analysis_summary(result, brief):
    inspection = result.get('inspection') or {}
    fields = ('mode', 'reason', 'arm', 'frame_id', 'view_yaw_deg', 'view_yaws_deg', 'baseline_mm')
    brief['inspection'] = {k: inspection[k] for k in fields if k in inspection}
    geometry = result.get('geometry')
    if geometry:
        fields = ('scope', 'instance_confirmed', 'reason', 'radius_mm', 'count', 'anchor_mm', 'support_mm', 'rim_mm', 'min_mm', 'max_mm', 'span_mm',
                  'median_mm', 'height_mm', 'low_evidence', 'grasp_suggestions')
        brief['geometry'] = {k: geometry[k] for k in fields if k in geometry}
        section = ('z_range_mm', 'count', 'span_mm', 'median_mm')
        brief['geometry']['bands'] = [{k: band[k] for k in section if k in band}
                                      for band in geometry.get('bands', [])]


def _verified_home(row):
    if not isinstance(row, dict) or row.get('status') != 'home_verified':
        return False
    for key in ('xyz_mm', 'rpy_deg'):
        v = row.get(key)
        if not isinstance(v, list) or len(v) != 3 or not all(type(x) in (float, int) and math.isfinite(x) for x in v):
            return False
    return all(type(row.get(k)) in (float, int) and 0 <= row[k] <= limit
               for k, limit in (('home_pos_err_mm', 3.), ('home_rot_err_deg', 2.)))


def check_home_evidence(request, result):
    """An older server may acknowledge a program without measuring the requested return."""
    if result.get('ok') is not True:
        return
    last = {a.get('arm') or request.get('arm'): a['type'] for a in request['actions']}
    measured = result.get('arm_finish') or {}
    for arm, action in last.items():
        finish = request.get('finish', 'hold')
        if finish != 'home' and not (finish == 'hold' and action == 'return_home'):
            continue
        row = measured.get(arm) if isinstance(measured, dict) else None
        if not _verified_home(row):
            result['arm_finish'] = {arm: dict(status='unverified')}
            result.update(ok=False, code='UNCONFIRMED', failed_arm=arm, failed_stage='verify_finish',
                          failure_phase='execution', message=f'{arm} 缺少 Home 到位证据，禁止重发')
            return


def _comparison_motion(result):
    """No-action evidence must survive summarization, even on a mixed reply."""
    unknown = False
    rows = result.get('evaluations')
    items = rows if isinstance(rows, list) else []
    for row in [result, *items]:
        if not isinstance(row, dict):
            continue
        steps = row.get('steps', [] if row is not result else None)
        executed = row.get('executed', False)
        if executed is True or (isinstance(steps, list) and any(
                isinstance(s, dict) and s.get('arm') in ('left', 'right') and
                isinstance(s.get('stage'), str) and s['stage'] for s in steps)):
            return True
        if (executed is not False or steps != [] or row.get('failure_phase') == 'execution' or
                any(row.get(k) is not None for k in ('arm_finish', 'grip_state', 'verification', 'inspection'))):
            unknown = True
    return None if unknown else False


def _conflicts_with_pass(row):
    return any(row.get(key) is not None for key in (
        'collision', 'obstruction', 'failed_index', 'failed_waypoint_idx', 'failed_stage',
        'failed_arm', 'failure_phase',
    ))


def comparison_issue(result, count):
    """Validate raw evidence before a compact receipt drops any fields."""
    if _comparison_motion(result) is not False:
        return '比较回执含实动记录或缺少未执行证据'
    if (result.get('ok') is not True or result.get('code') != 'OK' or
            result.get('preflight') != 'geometry' or result.get('diagnostic_only', False) is not False or
            result.get('contacts', []) != [] or _conflicts_with_pass(result)):
        return '不是本次几何预检的有效回执'
    rows = result.get('evaluations')
    if not isinstance(rows, list) or len(rows) != count:
        return '候选数量不匹配'
    passed = []
    for i, row in enumerate(rows):
        if (not isinstance(row, dict) or type(row.get('index')) is not int or row['index'] != i or
                type(row.get('ok')) is not bool or not isinstance(row.get('code'), str) or
                not row['code'] or row['ok'] != (row['code'] == 'OK') or
                row.get('preflight', 'geometry') != 'geometry' or row.get('contacts', []) != [] or
                row.get('diagnostic_only', False) is not False or (row['ok'] and _conflicts_with_pass(row))):
            return f'候选 #{i} 的索引、状态或几何证据不一致'
        # A particular proposed stage can be incompatible with a held
        # load. Only that local BUSY is distinct from service contention.
        stage_rejection = (row.get('failure_phase') == 'preflight' and
                           type(row.get('failed_index')) is int and row['failed_index'] >= 0)
        if (row['code'] in ('ESTOP_ACTIVE', 'STALE_FRAME', 'SENSOR_ERROR') or
                (row['code'] == 'BUSY' and not stage_rejection) or
                row.get('failure_phase') not in (None, 'preflight')):
            return f"候选 #{i} 报告 {row['code']}，本批已失效"
        if row['ok']:
            passed.append(i)
    stated = result.get('passed_indices', passed)
    if stated != passed or any(type(i) is not int for i in stated):
        return '通过索引与逐案结果不一致'
    return None


def checked_comparison(request, result):
    if result.get('ok') is False and result.get('code') != 'OK':
        # Preserve BUSY, ESTOP_ACTIVE etc. even if a stale candidate leaked into
        # the failure. Never expose a pass, or parse mixed steps as a live action.
        failure = dict(result, executed=_comparison_motion(result))
        for key in ('evaluations', 'passed_indices', 'inspection', 'verification'):
            failure.pop(key, None)
        if failure.get('steps') != []:
            failure.pop('steps', None)
        return failure
    issue = comparison_issue(result, len(request['programs']))
    if not issue:
        return result
    return dict(ok=False, code='UNCONFIRMED', executed=_comparison_motion(result),
                failed_stage='verify_comparison', failure_phase='response',
                message=issue+'；禁止提交或重发')


def check_tracking_evidence(request, result):
    """A passing flag alone is not the requested measured surface."""
    if result.get('ok') is not True:
        return
    plans = request.get('programs', [request])
    if not any(a.get('require_tracked_payload') for plan in plans for a in plan['actions']):
        return
    if 'programs' in request:  # already validated before summarizing or recovering
        pairs = zip(plans, result['evaluations'])
    else:
        pairs = [(request, result)]
    for plan, row in pairs:
        if row.get('ok') is not True or not any(a.get('require_tracked_payload') for a in plan['actions']):
            continue
        evidence = _load_evidence(row).get('payload', {})
        cells = evidence.get('pad_cells')
        if (evidence.get('mode') != 'tracked' or type(evidence.get('samples')) is not int or
                evidence['samples'] < 1 or not isinstance(cells, list) or len(cells) != 2 or
                any(type(v) is not int or v < 3 for v in cells)):
            row.update(ok=False, code='UNCONFIRMED', failed_stage='verify_payload',
                       message='缺少要求的负载表面证据，禁止重发')
    if 'programs' in request and 'passed_indices' in result:
        result['passed_indices'] = [r['index'] for r in result['evaluations'] if r.get('ok') is True]


def _load_evidence(row):
    grasp = row.get('grasp')
    payload = grasp.get('payload') if isinstance(grasp, dict) else None
    if not isinstance(payload, dict):
        return {}
    return dict(payload={k: payload[k] for k in ('mode', 'samples', 'reason', 'pad_cells') if k in payload})


def _failure_evidence(row):
    """Keep measured causes for the agent, not a prescribed replacement motion."""
    fields = ('obstruction', 'collision', 'pos_err_mm', 'rot_err_deg')
    evidence = {key: row[key] for key in fields if row.get(key) is not None}
    if row.get('limit_joints'):
        evidence['limit_joints'] = row['limit_joints']
    return evidence


def summarize(command, result):
    """Distinguish dispatch (including scans) from placement confirmation."""
    steps = result.get('steps')
    last = steps[-1] if steps else None
    code = result.get('code', 'INVALID_REQUEST' if result.get('status') == 422 else 'UNKNOWN')
    ok = result.get('ok') is True and code == 'OK'
    # No recorded steps after a disconnect, driver fault or interruption is
    # not proof of no motion. Never suggest resubmitting such a command.
    executed = None
    offline = command in ('preview', 'compare-programs', 'evaluate-grasp', 'evaluate-grasps')
    if command == 'analyze-region':
        executed = analysis_executed(result)
    elif last:
        executed = True
    elif offline:
        executed = result.get('executed', None if command == 'compare-programs' and steps is None else False)
        if type(executed) is not bool:
            executed = None
    elif result.get('status') == 422 or (steps == [] and not ok and code not in ('ESTOP_ACTIVE', 'UNKNOWN', 'UNCONFIRMED')
                                        and not result.get('verification')):
        executed = False
    brief = dict(ok=ok, code=code, executed=executed)
    brief.update(_load_evidence(result))
    if result.get('preflight'):
        brief['preflight'] = result['preflight']
    if result.get('selected_arm'):
        brief['arm'] = result['selected_arm']
    elapsed = result.get('step_ms')
    if type(elapsed) in (int, float) and 0 <= elapsed < math.inf:
        brief['duration_s'] = round(elapsed / 1000, 3)
    if last:
        brief.update(last_stage=last['stage'], last_arm=last['arm'])
    for step in steps or []:
        if step['stage'] == 'inspect':
            brief['scan_arm'] = step['arm']
            break
    if command == 'execute-program':
        if result.get('grip_state'):
            brief['grip_state'] = result['grip_state']
        transfers = [dict(index=i, arm=s['arm'], same_load=s['same_load'])
                     for i, s in enumerate(steps or []) if 'same_load' in s]
        if transfers:
            brief['transfers'] = transfers
        if result.get('arm_finish'):
            brief['arm_finish'] = result['arm_finish']
        contacts = [dict(index=i, arm=step['arm'], **step['contact'])
                    for i, step in enumerate(steps or []) if step['stage'] == 'move_guarded' and step.get('contact')]
        if contacts:
            brief['contacts'] = contacts
    verification = result.get('verification') or {}
    if verification:
        brief.update(confirmed=verification.get('confirmed') is True, image=verification.get('head_path'))
    evaluations = result.get('evaluations')
    if evaluations is not None:
        brief['passed_indices'] = [row['index'] for row in evaluations if row['ok'] is True]
        if command == 'compare-programs':
            fields = ('index', 'ok', 'code', 'message', 'duration_s', 'contacts', 'failed_index',
                      'preflight', 'runtime_checks', 'joint_travel_rad', 'min_joint_margin_deg',
                      'failed_waypoint_idx', 'failed_stage', 'failed_arm', 'failure_phase',
                      'reused_prefix_steps', 'duplicate_of', 'similar_pickup_to', 'pickup_arm')
            brief['evaluations'] = [{key: row[key] for key in fields if row.get(key) is not None}
                                    | _failure_evidence(row) | _load_evidence(row) for row in evaluations]
    if (result.get('inspection') or {}).get('frame_id'):
        brief['frame_id'] = result['inspection']['frame_id']
    if command == 'analyze-region':
        _analysis_summary(result, brief)
    if not ok:
        brief['message'] = result.get('message', code)
        brief.update(_failure_evidence(result))
        for key in ('failed_index', 'failed_waypoint_idx', 'failed_arm', 'failed_stage', 'failure_phase',
                    'sent', 'issue_count'):
            if result.get(key) is not None:
                brief[key] = result[key]
    elif command == 'analyze-region':
        if executed is None or not brief.get('frame_id') or not brief.get('geometry'):
            brief.update(ok=False, code='UNCONFIRMED', message='Incomplete analysis evidence; do not retry')
    elif (not last and not offline) or (command == 'tidy-item' and not (brief.get('confirmed') and brief.get('image'))):
        brief.update(ok=False, code='UNCONFIRMED', message='Incomplete action evidence; do not retry')
    return brief


def receipt(command, result):
    return archive(result, summarize(command, result))


def recover_comparison(uid, request):
    """Never search by timestamp or return an archived pass as a live decision."""
    result = _load(uid)
    if (result.pop('_comparison_request', None) != request or
            comparison_issue(result, len(request['programs']))):
        raise ValueError('incomplete or mismatched offline comparison; do not retry')
    check_tracking_evidence(request, result)
    # Nested like diagnostics, not the shape consumed by the execution guard.
    return dict(ok=True, diagnostics_id=uid, diagnostic_only=True,
                result=summarize('compare-programs', result))


def archive(result, brief=None):
    if brief is None:
        brief = dict(result)
    try:
        uid = uuid4().hex
        with reserve(uid) as file:
            json.dump(result, file, ensure_ascii=False, allow_nan=False)
        brief['diagnostics_id'] = uid
    except (OSError, ValueError):
        # A local disk error must not turn a completed action into a retry.
        brief['diagnostics_unavailable'] = True
    return brief
