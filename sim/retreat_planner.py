"""Bounded, offline-only search for a released donor's blocked exit."""
import numpy as np

from shared.schemas import ProgramLine, ProgramPlan, Spline, Waypoint
from .safety import HIGH, LOW


def _eligible(plan, failure, evidence):
    if (failure.code not in ('SELF_COLLISION', 'OBSTACLE_COLLISION') or
            failure.failed_stage not in ('move_linear', 'move_pose') or evidence.start_pose is None or
            not (evidence.planned_receive or (evidence.contacts and evidence.contacts[-1].get('same_load')
                                              and evidence.contacts[-1]['stable']))):
        return False
    index, arm = failure.failed_index, failure.failed_arm
    action = plan.actions[index]
    if not isinstance(action, ProgramLine) or failure.failed_stage != action.type or action.duration_s is not None:
        return False
    # Accept consecutive retreat legs, but never change a carry, an approach,
    # a receiver move, a gripper command or a timed segment.
    released = False
    for previous in reversed(plan.actions[:index]):
        if previous.type == 'assert_grasp':
            continue
        if released:
            return getattr(previous, 'receive_from', None) == arm
        if (previous.arm or plan.arm) != arm:
            return False
        if getattr(previous, 'action', None) == 'open':
            released = True
        elif previous.type not in ('move_linear', 'move_pose', 'move_arc', 'move_spline'):
            return False
    return False


def _unit(v):
    return v / max(np.linalg.norm(v), 1e-9)


def _detours(action, arm, start_pose, collision):
    start, rot, other = start_pose
    destination = np.array(action.target_xyz_mm)
    up = np.array([0., 0., 1.])
    tool = rot.apply(up)
    away = _unit(start-other)
    normal = away
    if collision and collision.get('kind') == 'geometry':
        # Contact normal is from geom 0 toward geom 1. Move the donor away.
        sign = -1 if collision['parts'][0].startswith(arm+'_') else 1
        normal = sign*np.asarray(collision['normal_0_to_1'])
    lateral = _unit(np.cross(up, away))
    if lateral @ (destination-start) < 0:
        lateral = -lateral
    directions = (tool, up, tool+.55*away, up+.7*normal, away+.5*up,
                  tool+.65*lateral, tool-.65*lateral, normal, away)
    # Two scales, bounded local offsets. The first leg retains the release
    # orientation, and the caller's exact terminal pose and speed are preserved.
    end = Waypoint(xyz_mm=action.target_xyz_mm, rpy_deg=action.target_rpy_deg)
    tried = []
    for distance in (105., 65.):
        # Some exits must first clear the jaws along the tool axis, then
        # turn around the receiver. A single bend can cut across the payload.
        lift = start + distance*tool
        if np.all(lift >= LOW*1000) and np.all(lift <= HIGH*1000):
            bends = []
            for offset in (lateral, away, normal, -lateral):
                bend = (lift+destination)/2 + offset*distance
                if (any(np.linalg.norm(bend-p) < 6 for p in bends) or
                        np.any(bend < LOW*1000) or np.any(bend > HIGH*1000) or
                        min(np.linalg.norm(bend-p) for p in (lift, destination)) < 15):
                    continue
                bends.append(bend)
                yield Spline(type='move_spline', arm=arm, max_speed_mps=action.max_speed_mps,
                             waypoints=[Waypoint(xyz_mm=p.round(3)) for p in (lift, bend)] + [end])
        for vector in directions:
            mid = start + distance*_unit(vector)
            if (np.any(mid < LOW*1000) or np.any(mid > HIGH*1000) or
                    np.linalg.norm(mid-start) < 10 or np.linalg.norm(mid-destination) < 10 or
                    any(np.linalg.norm(mid-p) < 6 for p in tried)):
                continue
            tried.append(mid)
            yield Spline(type='move_spline', arm=arm, max_speed_mps=action.max_speed_mps,
                         waypoints=[Waypoint(xyz_mm=mid.round(3)), end])


def search(plan, failure, evidence, cancel, rehearse):
    """Keep the original rejection intact. Only publish fully verified alternatives."""
    if not _eligible(plan, failure, evidence):
        return None
    index = failure.failed_index
    report = dict(ok=False, action_index=index, attempts=0)
    remaining = 128 - sum(len(a.waypoints) for a in plan.actions if isinstance(a, Spline))
    if remaining < 2:
        return dict(report, code='TRAJECTORY_LIMIT')
    for replacement in _detours(plan.actions[index], failure.failed_arm, evidence.start_pose, failure.collision):
        if cancel.is_set():
            raise InterruptedError
        if len(replacement.waypoints) > remaining:
            continue
        actions = plan.actions.copy()
        actions[index] = replacement
        verdict, trial = rehearse(ProgramPlan(arm=plan.arm, actions=actions, finish=plan.finish))
        report['attempts'] += 1
        if verdict.ok:
            report.pop('failed_index', None)
            via = np.asarray(replacement.waypoints[0].xyz_mm)
            return dict(report, ok=True, code='OK', duration_s=trial.duration_s,
                        reused_prefix_steps=trial.reused, contacts=trial.contacts,
                        exit_direction=_unit(via-evidence.start_pose[0]).round(4).tolist(),
                        replacement=replacement.model_dump(mode='json', exclude_none=True))
        report.update(code=verdict.code, failed_index=verdict.failed_index)
        # A new failure outside this leg is not permission to rewrite the task.
        if (verdict.failed_index != index or verdict.code in ('ESTOP_ACTIVE', 'GRASP_LOST', 'BUSY')
                or report['attempts'] >= 20):
            break
    report.setdefault('code', failure.code)
    return report
