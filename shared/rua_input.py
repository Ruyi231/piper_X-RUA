"""CLI-only input adapter. HTTP validation stays strict; never infer missing poses."""
import json
import math
import re
import sys

from pydantic import ValidationError

from shared import schemas


REQUESTS = {
    'compare-programs': schemas.CompareProgramsRequest,
    'preview': schemas.ProgramRequest, 'execute-program': schemas.ProgramRequest,
    'check': schemas.CheckRequest,
    'move-traj': schemas.TrajectoryRequest, 'evaluate-grasp': schemas.EvaluateGraspRequest,
    'evaluate-grasps': schemas.EvaluateGraspsRequest, 'inspect-grasps': schemas.InspectGraspsRequest,
}
AXES = {'surface_xyz_mm': 'XYZ', 'target_xyz_mm': 'XYZ', 'xyz_mm': 'XYZ', 'target_rpy_deg': 'RPY', 'rpy_deg': 'RPY'}
SCALARS = {'retract_mm', 'force_limit_n', 'contact_radius_mm', 'clearance_mm', 'duration_s', 'max_speed_mps', 'opening_mm', 'expected_width_mm', 'min_opening_mm'}
NUMBER = re.compile(r'-?(?:0|[1-9][0-9]*)(?:\.[0-9]+)?(?:[eE][+-]?[0-9]+)?')


def _number(value):
    # PowerShell 5.1 untyped function arguments can turn -120 into "-120".
    if not isinstance(value, str) or not NUMBER.fullmatch(value):
        return value
    number = float(value)
    if not math.isfinite(number) or (number == 0 and re.search('[1-9]', value.lower().split('e')[0])):
        return value  # reject overflow and nonzero values that would silently become zero
    return number


def _object(pairs):
    row = dict(pairs)
    if len(row) != len(pairs):
        raise ValueError('Duplicate JSON field')
    for name in SCALARS.intersection(row):
        row[name] = _number(row[name])
    for name in AXES.keys() & row.keys():
        if isinstance(row[name], list):
            row[name] = [_number(value) for value in row[name]]
    return row


def _issue(error):
    loc = error['loc']
    # The discriminated union tag is not a JSON key.
    if 'actions' in loc:
        tag = loc.index('actions') + 2
        if tag < len(loc) and isinstance(loc[tag-1], int):
            loc = loc[:tag] + loc[tag+1:]
    path = ''.join(f'[{key}]' if isinstance(key, int) else '.' + key for key in loc).lstrip('.')
    issue = dict(path=path or 'request', type=error['type'], message=error['msg'],
                 received_type='missing' if error['type'] == 'missing' else type(error['input']).__name__)
    if len(loc) >= 2 and loc[-2] in AXES and isinstance(loc[-1], int) and loc[-1] in range(3):
        issue['axis'] = AXES[loc[-2]][loc[-1]]
    if len(loc) > 1 and loc[0] == 'programs' and isinstance(loc[1], int):
        issue['program_index'] = loc[1]
    for key in ('actions', 'candidates', 'waypoints'):
        if key in loc:
            index = loc.index(key) + 1
            if index < len(loc) and isinstance(loc[index], int):
                issue['failed_waypoint_idx' if key == 'waypoints' else 'failed_index'] = loc[index]
    return issue


class FinishError(ValueError):
    """The action list is valid, but the task ending is ambiguous."""


def _task_end(program, hold_reason=None):
    """Apply the task boundary before preview, comparison and execution, never after."""
    if hold_reason is not None and (program.get('finish') != 'hold' or
                                    hold_reason not in ('user_requested', 'continuation')):
        raise FinishError('hold_reason requires finish=hold and user_requested or continuation')
    if program.get('finish') not in (None, 'hold'):
        return
    active = set()
    pickup = None
    completed = False
    last = {}
    for a in program['actions']:
        arm = a.get('arm') or program.get('arm')
        last[arm] = a['type']
        if a['type'] == 'move_guarded':
            completed = True
        if a.get('action') == 'close':
            active.add(arm)
            if not a.get('receive_from'):
                pickup = a
        elif a.get('action') == 'open' and arm in active:
            active.remove(arm)
            completed = True
    # A declared continuation with a new load needs an anchor now. This
    # constrains evidence, never the next move, arm or number of segments.
    if hold_reason == 'continuation' and active and pickup is not None:
        if pickup.get('require_tracked_payload') is False:
            raise FinishError('跨段保留新负载需要可跟踪表面，不能设置 require_tracked_payload=false')
        pickup['require_tracked_payload'] = True
    if not completed or active or any(t in ('standby', 'retreat') for t in last.values()) or all(
            t == 'return_home' for t in last.values()):
        return  # partial, loaded or already explicitly routed
    if program.get('finish') == 'hold':
        if not hold_reason:
            raise FinishError('完整任务默认回 Home；仅明确要求留位或连续操作可用 hold，须提供 hold_reason')
        return
    program['finish'] = 'home'


def prepare(command, args):
    """Normalize the wire body in place and validate it as a whole before dispatch."""
    field = next((k for k in ('programs', 'actions', 'candidates', 'waypoints') if k in args), None)
    try:
        if field:
            raw = args[field]
            args[field] = json.loads(sys.stdin.read() if raw == '-' else raw,
                                     object_pairs_hook=_object, parse_float=_number)
        # Client-only policy metadata must never alter the strict HTTP schema.
        plans = []
        if command in ('execute-program', 'preview'):
            plans = [args]
        elif command == 'compare-programs' and isinstance(args.get('programs'), list):
            plans = [p for p in args['programs'] if isinstance(p, dict)]
        reasons = [p.pop('hold_reason', None) for p in plans]
        checked = REQUESTS[command].model_validate(args)
        for index, (plan, reason) in enumerate(zip(plans, reasons)):
            # HTTP compatibility strokes infer limits and withdrawal. An
            # Agent must provide both in its own contact primitive.
            batch = command == 'compare-programs'
            parsed = checked.programs[index] if batch else checked
            for step, action in enumerate(parsed.actions):
                if isinstance(action, schemas.ContactStroke):
                    prefix = ('programs', index) if batch else ()
                    return _invalid([_issue(dict(loc=(*prefix, 'actions', step, action.type, 'type'),
                                                 type='legacy_action', input=action.type,
                                                 msg='Use move_guarded with explicit force_limit_n and retract_mm'))])
            _task_end(plan, reason)
        return None
    except FinishError as exc:
        path = f'programs[{index}].hold_reason' if command == 'compare-programs' else 'hold_reason'
        issues = [dict(path=path, type='invalid_finish', message=str(exc))]
    except ValidationError as exc:
        issues = [_issue(e) for e in exc.errors(include_url=False)]
    except (ValueError, RecursionError) as exc:
        issues = [dict(path=field, type='invalid_json', message=str(exc))]
    return _invalid(issues)


def _invalid(issues):
    first = issues[0]
    axis = f" ({first['axis']})" if 'axis' in first else ''
    message = f"{first['path']}{axis}: {first['message']}"
    if 'received_type' in first:
        message += f"; received {first['received_type']}"
    return dict(ok=False, code='INVALID_REQUEST', sent=False, executed=False, steps=[],
                failure_phase='local_validation', failed_stage='parameters', message=message,
                failed_index=first.get('failed_index'), failed_waypoint_idx=first.get('failed_waypoint_idx'),
                issue_count=len(issues), issues=issues)
