"""Task end policies, not task semantics. Coordinates are in the calibrated robot frame."""
from copy import copy

import mujoco as mj
import numpy as np

from shared.schemas import ProgramGuard, Waypoint
from . import trajectory_planner
from .ik_solver import arm_slice, pose, within_tolerance
from .safety import HIGH, LOW


END_STAGES = ('return_home', 'standby', 'retreat')


def expand(plan):
    """Include only arms already authorized by the caller, last active arm first."""
    if plan.finish == 'hold':
        return plan
    final = {}
    for action in reversed(plan.actions):
        final.setdefault(action.arm or plan.arm, action.type)
    name = 'return_home' if plan.finish == 'home' else plan.finish
    extra = [ProgramGuard(type=name, arm=a) for a, last in final.items() if last != name]
    return plan.model_copy(update={'actions': [*plan.actions, *extra]})


def measured_finish(source, context, steps):
    """Check both final TCPs in one fresh encoder sample, against the preflight calibration."""
    last = {s['arm']: s for s in steps}
    try:
        measured = np.asarray(source.sample_joints().positions, dtype=float)
    except (AttributeError, TypeError, ValueError, OSError):
        measured = None
    d = copy(context.initial)
    if measured is None or measured.shape != d.qpos.shape or not np.isfinite(measured).all():
        return {arm: dict(status='unverified') for arm in last}
    d.qpos[:] = measured
    mj.mj_fwdPosition(d.model, d)
    actual = {arm: pose(d, arm) for arm in last}
    d.qpos[:] = context.home
    mj.mj_fwdPosition(d.model, d)
    report = {}
    for arm, step in last.items():
        xyz, rotation = actual[arm]
        home, nominal = pose(d, arm)
        mm = float(np.linalg.norm(xyz-home)*1000)
        deg = float(np.rad2deg((nominal*rotation.inv()).magnitude()))
        stage = step['stage']
        if stage == 'return_home':
            status = 'home_verified' if within_tolerance(mm, deg, False) else 'home_mismatch'
        elif stage in ('retreat', 'standby'):
            status = stage
        elif (step.get('contact') or {}).get('released') is True:
            status = 'local_retract'
        else:
            status = 'hold'
        report[arm] = dict(status=status, xyz_mm=(xyz*1000).round(3).tolist(),
                           rpy_deg=rotation.as_euler('xyz', degrees=True).round(3).tolist(),
                           home_pos_err_mm=round(mm, 4), home_rot_err_deg=round(deg, 4))
    return report


def standby_candidates(d, arm, world, *, corridor_mm=None):
    """Rank an outboard working envelope by travel, visibility and clearance.

    The ranker is not a feasibility check. Every proposed route still passes
    the normal IK, joint, observed surface and inter-arm guards before use.
    """
    base = d.body(arm+'_base_link').xpos
    side = np.sign(base[1])
    here = pose(d, arm)[0]
    partner = pose(d, 'right' if arm == 'left' else 'left')[0]
    cam = d.cam('head_overview').xpos
    pts = world.points[::12]
    pts = pts[(pts[:, 2] < .21) & (pts[:, 2] > .003)]
    if corridor_mm is not None:
        pickup, drop = np.asarray(corridor_mm)[:, :2] / 1000.
        path = drop - pickup
    scored = []
    for depth in (.125, .19, .265):
        for outward in (.085, .145):
            for rise in (.05, .105):
                xyz = base + [-depth, side*outward, rise]
                if np.any(xyz < LOW) or np.any(xyz > HIGH):
                    continue
                # Project visible points onto a horizontal slice through the palm.
                valid = pts[pts[:, 2] < xyz[2]]
                projected = cam[:2] + (valid[:, :2]-cam[:2])*((cam[2]-xyz[2])/(cam[2]-valid[:, 2:]))
                shadow = np.sum(np.sum((projected-xyz[:2])**2, axis=1) < .065**2)
                clearance = min(.12, world.tree.query(xyz)[0])
                rank = (.4*np.linalg.norm(xyz-here) - .2*np.linalg.norm(xyz-partner)
                        - clearance + min(1., shadow/50.) + .25*rise)
                if corridor_mm is not None:
                    # Leave space for the *other* wrist along the planned transfer,
                    # not just at its current pose. Avoid rewarding excessive detours.
                    t = np.clip((xyz[:2]-pickup) @ path / max(path @ path, 1e-9), 0., 1.)
                    rank -= min(.18, np.linalg.norm(xyz[:2]-pickup-t*path))
                scored.append((rank, xyz*1000))
    for _, point in sorted(scored, key=lambda item: item[0]):
        yield point


def exit_paths(d, arm, name, home, world):
    start, _ = pose(d, arm)
    if name == 'retreat':
        # An explicit retreat is a full vertical stroke or a preflight failure.
        yield [Waypoint(xyz_mm=start*1000+[0., 0., 90.])]
        return
    if name == 'standby':
        for xyz in standby_candidates(d, arm, world):
            yield trajectory_planner.arc_waypoints(start, xyz, [0., 0., 0.], 30.)
        return
    ref = copy(d)
    joints = arm_slice(d.model, arm)
    ref.qpos[joints] = home[joints]
    mj.mj_fwdPosition(d.model, ref)
    xyz, orientation = pose(ref, arm)
    angles = orientation.as_euler('xyz', degrees=True)
    yield trajectory_planner.arc_waypoints(start, xyz*1000, angles, 35.)
    # Unwind a tilted tool in free space before descending towards home.
    z = max(start[2], xyz[2], .185)*1000 + 25.
    yield [Waypoint(xyz_mm=[*list(start[:2]*1000), z]),
           Waypoint(xyz_mm=[*list(xyz[:2]*1000), z], rpy_deg=angles),
           Waypoint(xyz_mm=xyz*1000, rpy_deg=angles)]
