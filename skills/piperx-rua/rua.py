"""In-process RUA client. No shell, implicit retries, plan selection or execution."""
from copy import deepcopy
import json
from threading import Lock
from uuid import uuid4

import cli


def call(*args):
    """CLI arguments as Python values; arrays are sent in memory, not via stdin."""
    try:
        argv = [v if isinstance(v, str) else json.dumps(v, allow_nan=False) for v in args]
    except (TypeError, ValueError) as error:
        return dict(ok=False, code='INVALID_REQUEST', failure_phase='local_validation',
                    sent=False, executed=False, message=str(error))
    return cli.run(argv)


def new_id():
    return uuid4().hex


def _vector(value, size=3):
    # Do not split a single numeric string into separate axes.
    if not isinstance(value, (list, tuple)) or len(value) != size:
        raise ValueError(f'expected a vector with {size} components')
    return list(value)


def inspect(frame_id, target_uv, *, scan='off', arm=None, view_yaw_deg=None, view_yaws_deg=None,
            suggest_grasps=False):
    """Analyze the chosen pixel. Wrist motion is opt-in; suggestions are not actions."""
    if not isinstance(suggest_grasps, bool):
        raise TypeError('suggest_grasps must be boolean')
    u, v = _vector(target_uv, 2)
    options = [] if arm is None else ['--arm', arm]
    for flag, values in (('--view-yaw', [view_yaw_deg] if view_yaw_deg is not None else []),
                         ('--view-yaws', _vector(view_yaws_deg, 2) if view_yaws_deg is not None else [])):
        if values:
            if any(isinstance(yaw, bool) or not isinstance(yaw, (int, float)) for yaw in values):
                raise TypeError(f'{flag} must be numeric')
            options.extend([flag, *values])
    if suggest_grasps:
        options.append('--suggest-grasps')
    return call('analyze-region', '--brief', '--frame-id', frame_id, '--target', u, v, '--scan', scan, *options)


def _fields(**values):
    return {k: v for k, v in values.items() if v is not None}


def move_pose(target_xyz_mm, target_rpy_deg, *, arm=None, max_speed_mps=None, duration_s=None):
    """Build a straight TCP move with explicit attitude, not an inferred grasp."""
    return dict(type='move_pose', target_xyz_mm=_vector(target_xyz_mm), target_rpy_deg=_vector(target_rpy_deg),
                **_fields(arm=arm, max_speed_mps=max_speed_mps, duration_s=duration_s))


def move_guarded(surface_xyz_mm, target_xyz_mm, *, retract_mm, force_limit_n, arm=None,
                 max_speed_mps=None, contact_radius_mm=None):
    """Keep the preceding pose's orientation and jaw opening through contact and withdrawal."""
    return dict(type='move_guarded', surface_xyz_mm=_vector(surface_xyz_mm), target_xyz_mm=_vector(target_xyz_mm),
                retract_mm=retract_mm, force_limit_n=force_limit_n,
                **_fields(arm=arm, max_speed_mps=max_speed_mps, contact_radius_mm=contact_radius_mm))


def plan(actions, *, arm=None, finish=None, hold_reason=None):
    """Copy an agent-written program without adding moves or selecting an arm."""
    return dict(actions=deepcopy(actions), **_fields(arm=arm, finish=finish, hold_reason=hold_reason))


def segment(actions, *, arm=None):
    """One nonfinal, independently checked program. No implicit future moves."""
    return plan(actions, arm=arm, finish='hold', hold_reason='continuation')


def _batch(command, frame_id, programs, receipt_id):
    options = ['--brief'] if command == 'compare-programs' else []
    return call(command, '--receipt-id', receipt_id, '--frame-id', frame_id, '--programs', programs, *options)


def compare(frame_id, programs, *, receipt_id=None):
    """Check all candidates; ok means comparison completed, not that a plan passed."""
    return _batch('compare-programs', frame_id, programs, new_id() if receipt_id is None else receipt_id)


def recover_comparison(receipt_id, frame_id, programs):
    """Local only. A diagnostic record never grants permission to move."""
    return _batch('recover-comparison', frame_id, programs, receipt_id)


def _program(command, frame_id, actions, *, arm=None, finish=None, hold_reason=None):
    options = [] if arm is None else ['--arm', arm]
    if finish is not None:
        options.extend(['--finish', finish])
    if hold_reason is not None:
        options.extend(['--hold-reason', hold_reason])
    return call(command, '--brief', '--frame-id', frame_id, '--actions', actions, *options)


def preview(frame_id, actions, *, arm=None, finish=None, hold_reason=None):
    return _program('preview', frame_id, actions, arm=arm, finish=finish, hold_reason=hold_reason)


def check_program(frame_id, plan):
    """Preview a single plan; this does not select it or enable submission."""
    return preview(frame_id, **plan)


class Batch:
    """One live comparison and at most one explicit submission of an original plan."""

    def __init__(self, frame_id, programs):
        if not isinstance(programs, (list, tuple)):
            raise TypeError('expected a sequence of plans')
        self._frame_id = frame_id
        self._programs = deepcopy(programs)
        self._passed = None
        self._lock = Lock()

    def __reduce_ex__(self, protocol):
        # Both copying and pickling would duplicate a live admission.
        raise TypeError('Batch is single-use; copy plans or receipts instead')

    def compare(self, *, receipt_id=None):
        with self._lock:
            if self._passed is not None:
                raise RuntimeError('batch already compared')
            self._passed = set()
        # Never queue a submission behind a network call.
        report = compare(self._frame_id, self._programs, receipt_id=receipt_id)
        rows = report.get('evaluations')
        if (report.get('ok') is True and report.get('code') == 'OK' and not report.get('diagnostic_only')
                and report.get('preflight') == 'geometry' and report.get('executed') is False
                and isinstance(rows, list) and len(rows) == len(self._programs)
                and all(isinstance(row, dict) and type(row.get('index')) is int and row['index'] == i
                        for i, row in enumerate(rows))):
            with self._lock:
                self._passed.update(i for i, row in enumerate(rows) if row.get('ok') is True
                                    and row.get('code') == 'OK' and i in report.get('passed_indices', []))
        return report

    def submit(self, index, *, authorized):
        """The caller must check live authority and choose a passed original index."""
        if authorized is not True:
            raise PermissionError('explicit motion authorization required')
        with self._lock:
            if type(index) is not int or not self._passed or index not in self._passed:
                raise ValueError('expected an unsubmitted passing plan from this comparison')
            self._passed.clear()  # Consume before dispatch, including on timeout.
        return _program('execute-program', self._frame_id, **self._programs[index])


def evaluate_grasps(frame_id, arm, candidates):
    return call('evaluate-grasps', '--frame-id', frame_id, '--arm', arm, '--candidates', candidates)
