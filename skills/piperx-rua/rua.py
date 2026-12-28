"""In-process RUA client. No shell, implicit retries, plan selection or execution."""
import json

import cli


def call(*args):
    """CLI arguments as Python values; arrays are sent in memory, not via stdin."""
    try:
        argv = [v if isinstance(v, str) else json.dumps(v, allow_nan=False) for v in args]
    except (TypeError, ValueError) as error:
        return dict(ok=False, code='INVALID_REQUEST', failure_phase='local_validation',
                    sent=False, executed=False, message=str(error))
    return cli.run(argv)


def compare(frame_id, programs, *, repair_retreat=False):
    """Check all candidates; ok means comparison completed, not that a plan passed."""
    options = ['--repair-retreat'] if repair_retreat else []
    return call('compare-programs', '--brief', '--frame-id', frame_id, '--programs', programs, *options)


def preview(frame_id, actions, *, arm=None):
    options = [] if arm is None else ['--arm', arm]
    return call('preview', '--brief', '--frame-id', frame_id, '--actions', actions, *options)


def evaluate_grasps(frame_id, arm, candidates):
    return call('evaluate-grasps', '--frame-id', frame_id, '--arm', arm, '--candidates', candidates)
