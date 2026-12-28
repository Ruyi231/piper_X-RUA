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
    'sequence': schemas.SequenceRequest, 'check': schemas.CheckRequest,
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


def _task_end(program):
    """Only a complete released task implies home, never a partial action list."""
    if 'finish' in program:
        return
    active = set()
    completed = False
    for a in program['actions']:
        arm = a.get('arm') or program.get('arm')
        if a['type'] in ('return_home', 'standby', 'retreat'):
            return  # explicit routing, no implicit suffix
        if a['type'] in ('push', 'press'):
            completed = True
        if a.get('action') == 'close':
            active.add(arm)
        elif a.get('action') == 'open' and arm in active:
            active.remove(arm)
            completed = True
    if completed and not active:
        program['finish'] = 'home'


def prepare(command, args):
    """Normalize the wire body in place and validate it as a whole before dispatch."""
    field = next((k for k in ('programs', 'actions', 'candidates', 'waypoints') if k in args), None)
    try:
        if field:
            raw = args[field]
            args[field] = json.loads(sys.stdin.read() if raw == '-' else raw,
                                     object_pairs_hook=_object, parse_float=_number)
        REQUESTS[command].model_validate(args)
        if command in ('execute-program', 'preview'):
            _task_end(args)
        elif command == 'compare-programs':
            for program in args['programs']:
                _task_end(program)
        return None
    except ValidationError as exc:
        issues = [_issue(e) for e in exc.errors(include_url=False)]
    except (ValueError, RecursionError) as exc:
        issues = [dict(path=field, type='invalid_json', message=str(exc))]
    first = issues[0]
    axis = f" ({first['axis']})" if 'axis' in first else ''
    message = f"{first['path']}{axis}: {first['message']}"
    if 'received_type' in first:
        message += f"; received {first['received_type']}"
    return dict(ok=False, code='INVALID_REQUEST', sent=False, executed=False, steps=[],
                failure_phase='local_validation', failed_stage='parameters', message=message,
                failed_index=first.get('failed_index'), failed_waypoint_idx=first.get('failed_waypoint_idx'),
                issue_count=len(issues), issues=issues)
