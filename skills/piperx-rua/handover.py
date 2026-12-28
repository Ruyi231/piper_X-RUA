"""Agent-side route diagnostics. No scene coordinates, motion or automatic plan edits."""
from copy import deepcopy

MOVES = ('move_linear', 'move_pose', 'move_arc', 'move_spline')


def _roles(program):
    actions = program['actions']
    closes = [i for i, a in enumerate(actions) if a.get('action') == 'close']
    if len(closes) != 2:
        return None
    pickup, receive = closes
    donor, receiver = (actions[i].get('arm') or program.get('arm') for i in closes)
    if {donor, receiver} != {'left', 'right'} or actions[receive].get('receive_from') != donor:
        return None
    return donor, receiver, pickup, receive


def _moves_by(program, arm, before):
    return [i for i, a in enumerate(program['actions'][:before])
            if a['type'] in MOVES and (a.get('arm') or program.get('arm')) == arm]


def with_standby(program, move):
    """Build a new candidate from an explicit agent-chosen receiver move, never dispatch it."""
    roles = _roles(program)
    if not roles or move.get('arm') != roles[1] or move.get('type') not in MOVES:
        raise ValueError('expected an explicit receiver move and same-load handover')
    _, receiver, pickup, _ = roles
    if _moves_by(program, receiver, pickup):
        raise ValueError('revise the existing receiver standby instead of stacking moves')
    return deepcopy(dict(program, actions=[move, *program['actions']]))


def _conflict(program, row):
    roles = _roles(program)
    if not roles or row.get('code') != 'SELF_COLLISION' or row.get('failure_phase') != 'preflight':
        return None
    donor, receiver, pickup, receive = roles
    i = row.get('failed_index')
    if type(i) is not int or not 0 <= i < receive:
        return None  # post-release retreat has its own verified repair protocol
    action = program['actions'][i]
    arm = action.get('arm') or program.get('arm')
    if arm != row.get('failed_arm') or action['type'] not in MOVES:
        return None
    collision = row.get('collision') or {}
    parts = collision.get('parts', [])
    if collision.get('kind') == 'tcp':
        contact = 'tcp'
    elif collision.get('kind') == 'geometry' and {p.partition('_')[0] for p in parts} == {'left', 'right'}:
        contact = 'arm_links' if any('_link' in p for p in parts) else 'grippers'
    else:
        return None  # do not redirect same-arm or environmental failures to the other arm
    staged = _moves_by(program, receiver, i)
    if arm == donor:
        phase = 'pickup' if i < pickup else 'donor_carry'
        focus = 'revise_standby' if staged else 'plan_standby'
    elif i < pickup:
        phase, focus = 'receiver_standby', 'revise_standby'
    else:
        phase = 'receiver_entry'
        focus = 'meeting_pose_and_entry' if contact == 'arm_links' else 'entry_and_grip_clearance'
    return dict(phase=phase, focus=focus, contact=contact, donor=donor, receiver=receiver,
                blocking_arm=receiver if arm == donor else donor)


def annotate(programs, result):
    """Explain the failing segment without changing verdicts or generating a path."""
    rows = result.get('evaluations')
    if (result.get('ok') is not True or result.get('preflight') != 'geometry'
            or result.get('steps') != [] or not rows or len(rows) != len(programs)):
        return
    for i, (program, row) in enumerate(zip(programs, rows)):
        if row.get('index') == i and row.get('ok') is False:
            if hint := _conflict(program, row):
                row['replan'] = hint
