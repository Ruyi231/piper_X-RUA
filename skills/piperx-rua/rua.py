"""In-process RUA client. No shell, implicit retries, plan selection or execution."""
import json
from uuid import uuid4

import cli
from handover import with_standby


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


def _batch(command, frame_id, programs, repair_retreat, receipt_id):
    if not isinstance(repair_retreat, bool):
        raise TypeError('repair_retreat must be boolean')
    options = ['--repair-retreat'] if repair_retreat else []
    if command == 'compare-programs':
        options.append('--brief')
    return call(command, '--receipt-id', receipt_id, '--frame-id', frame_id, '--programs', programs, *options)


def compare(frame_id, programs, *, repair_retreat=False, receipt_id=None):
    """Check all candidates; ok means comparison completed, not that a plan passed."""
    return _batch('compare-programs', frame_id, programs, repair_retreat,
                  new_id() if receipt_id is None else receipt_id)


def recover_comparison(receipt_id, frame_id, programs, *, repair_retreat=False):
    """Local only. A diagnostic record never grants permission to move."""
    return _batch('recover-comparison', frame_id, programs, repair_retreat, receipt_id)


def preview(frame_id, actions, *, arm=None, finish=None):
    options = [] if arm is None else ['--arm', arm]
    if finish is not None:
        options.extend(['--finish', finish])
    return call('preview', '--brief', '--frame-id', frame_id, '--actions', actions, *options)


def evaluate_grasps(frame_id, arm, candidates):
    return call('evaluate-grasps', '--frame-id', frame_id, '--arm', arm, '--candidates', candidates)
