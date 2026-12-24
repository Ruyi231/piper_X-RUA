"""Single-admission local skills. Plan on disposable data; only the PD driver moves."""
from copy import copy
from dataclasses import dataclass
from time import perf_counter

import mujoco as mj
import numpy as np

from shared.schemas import (ActionResult, Arc, Grip, GripperRequest, Guard, Linear, NamedPickRequest,
                            SequenceRequest, SkillProgress, SkillResult, TidyRequest, Waypoint)
from . import grasp_planner, perception, trajectory_planner
from .ik_solver import ArmIK, arm_slice, pose
from .safety import reject


@dataclass
class Approach:
    pre: Arc
    target: Linear
    opening_mm: float
    type = 'approach'


def _actions(req, grasp, drop):
    width = min(100., grasp.width+22)
    distance = max(60., grasp.height-grasp.xyz[2]+30)
    if grasp.rim_mm > grasp.support_mm:
        distance = max(distance, (grasp.rim_mm+35.-grasp.xyz[2]) / -grasp.approach[2])
    pre = grasp.xyz - grasp.approach*distance
    arc = Arc(type='move_arc', target_xyz_mm=pre, target_rpy_deg=grasp.rpy, clearance_mm=25)
    line = Linear(type='move_linear', target_xyz_mm=grasp.xyz, target_rpy_deg=grasp.rpy)
    if isinstance(req, TidyRequest):
        steps = [Approach(arc, line, width)]
    else:
        steps = [Grip(type='gripper', action='set', opening_mm=width), arc, line]
    steps.extend([Grip(type='gripper', action='close'), Guard(type='assert_grasp')])
    if drop is not None:
        # Place the object's centre, not its offset handle, over the destination.
        rpy = grasp.rpy if req.keep_upright else np.zeros(3)
        offset = np.r_[grasp.xyz[:2]-grasp.center, 0.]
        if not req.keep_upright:
            offset = grasp.rotation.inv().apply(offset)
        end = drop + offset
        offset_z = grasp.xyz[2]-grasp.support_mm
        end[2] = max(65., drop[2]+offset_z+25., 85. if grasp.part == 'handle' else 0.)
        clearance = req.clearance_mm
        if grasp.rim_mm > grasp.support_mm:
            # The rounded arc starts moving laterally up to 30 mm below
            # its apex. Clear the rim with the load, not just the TCP.
            clearance = max(clearance, grasp.rim_mm+offset_z+45.-max(end[2], grasp.xyz[2]))
        steps.extend([Arc(type='move_arc', target_xyz_mm=end, target_rpy_deg=rpy,
                          clearance_mm=clearance), Guard(type='assert_grasp'),
                      Grip(type='gripper', action='open')])
        if req.return_home:
            steps.append(Guard(type='return_home'))
        else:
            steps.append(Linear(type='move_linear', target_xyz_mm=end+[0, 0, 90]))
    return steps


def _rank(robot, data, req, options, cancel):
    """Cheap endpoint pass before the costlier whole-path collision checks."""
    solver = ArmIK(data.model, req.arm, data.model.key(robot.scene).qpos)
    q = data.qpos[solver.joints]
    valid = []
    for candidate in options:
        if cancel.is_set():
            raise InterruptedError
        solution = solver.solve(copy(data), candidate.xyz/1000, candidate.rotation, cancel=cancel)
        if solution.ok:
            margin = np.minimum(solution.q-solver.low, solver.high-solution.q).min()
            candidate.score += 5*min(.5, margin) - 2*np.linalg.norm(solution.q-q)
            valid.append(candidate)
        if len(valid) >= 6:
            break
    return sorted(valid, key=lambda item: -item.score)


@dataclass
class Stage:
    arm: str
    name: str
    start: np.ndarray
    command: trajectory_planner.Plan | GripperRequest | None


def _prepare(robot, initial, arm, actions, cancel, width=None, *, tidy=False):
    """Dry-run every segment in order, including the predicted jaw envelope."""
    d = copy(initial)
    m = d.model
    joints = arm_slice(m, arm)
    fingers = slice(joints.stop, joints.stop+2)
    other = 'right' if arm == 'left' else 'left'
    home = m.key(robot.scene).qpos
    prepared = []
    duration = 0.
    for i, action in enumerate(actions):
        if cancel.is_set():
            raise InterruptedError
        name = action.action if isinstance(action, Grip) else action.type
        opening = None
        start = d.qpos[joints].copy()
        if isinstance(action, Grip):
            command = GripperRequest(arm=arm, action=action.action, opening_mm=action.opening_mm)
            opening = width if width and action.action == 'close' else command.target_mm
            target = np.array([opening, -opening])/2000
            error = robot.sweep_jaws(d, command, d.qpos[fingers].copy(), target, fingers, other)
            if error:
                return None, i, error
        elif action.type == 'assert_grasp':
            command = None
        else:
            if action.type == 'return_home':
                ref = copy(initial)
                ref.qpos[joints] = home[joints]
                mj.mj_fwdPosition(m, ref)
                xyz, r = pose(ref, arm)
                action = Arc(type='move_arc', target_xyz_mm=xyz*1000,
                             target_rpy_deg=r.as_euler('xyz', degrees=True), clearance_mm=35)
            leg = action.pre if isinstance(action, Approach) else action
            arc = isinstance(leg, Arc)
            points = (trajectory_planner.arc_waypoints(pose(d, arm)[0], leg.target_xyz_mm,
                                                        leg.target_rpy_deg, leg.clearance_mm)
                      if arc else [Waypoint(xyz_mm=leg.target_xyz_mm, rpy_deg=leg.target_rpy_deg)])
            if isinstance(action, Approach):
                opening = action.opening_mm
                points.append(Waypoint(xyz_mm=action.target.target_xyz_mm, rpy_deg=action.target.target_rpy_deg))
            command = trajectory_planner.plan(d, arm, points, home, robot._allowed, cancel,
                                              arc=arc, opening_mm=opening, cruise=tidy)
            if not command.report.ok:
                return None, i, command.report
            duration += command.report.duration_s
            if duration > 110:
                return None, i, reject('整组运动超过 110 s，请拆分任务', 'TRAJECTORY_LIMIT')
            # The planner's final FK query is a spline midpoint, not its endpoint.
            d.qpos[joints] = command.controls[-1, :6]
            if opening is not None:
                d.qpos[fingers] = command.controls[-1, 6:]
            mj.mj_fwdPosition(m, d)
        prepared.append(Stage(arm, name, start, command))
    return prepared, None, None


def _holding(robot, arm):
    with robot._lock:
        return robot._grasp_contact(robot._live, arm)


def _execute(robot, live, prepared, cancel, result):
    guarded = False
    previous = None
    for i, item in enumerate(prepared):
        arm, stage, start, command = item.arm, item.name, item.start, item.command
        if cancel.is_set():
            raise InterruptedError
        robot.skill_progress = SkillProgress(arm=arm, stage=stage, index=i, count=len(prepared))
        t = perf_counter()
        timing = dict(arm=arm, stage=stage, gap_ms=round((t-previous)*1000, 3) if previous else 0.)
        if command is None:
            guarded = _holding(robot, arm)
            status = ActionResult() if guarded else reject('未确认双指夹住同一物体', 'GRASP_FAILED')
        elif isinstance(command, GripperRequest):
            status = robot.gripper(command, cancel)
            guarded = status.ok and command.action == 'close' and _holding(robot, arm)
            with robot._lock:
                d = robot._live
                gap = d.joint(arm+'_gripper_joint1').qpos[0] - d.joint(arm+'_gripper_joint2').qpos[0]
            timing['jaw_mm'] = round(float(gap)*1000, 2)
            if status.ok and result.grasp and command.action == 'close':
                width = result.grasp['width_mm']
                if not guarded or timing['jaw_mm'] < 1.2:
                    status = reject('未检测到可靠双指夹持，停止搬运', 'GRASP_FAILED')
                elif abs(timing['jaw_mm']-width) > min(12., width*.45):
                    status = reject('夹持宽度与视觉候选不符，停止搬运', 'GRASP_FAILED')
            if status.ok and command.action == 'open' and _holding(robot, arm):
                status = reject('张爪后仍有夹持接触', 'RELEASE_FAILED')
        elif guarded and not _holding(robot, arm):
            status = reject('搬运前失去夹持', 'GRASP_LOST')
        elif np.max(abs(robot.data.qpos[arm_slice(robot.model, arm)]-start)) > .01:
            status = reject('实际关节与预检起点偏离，请重新观察', 'TRACKING_ERROR')
        else:
            status = robot.submit_plan(command, arm, cancel, live, require_grasp=guarded)
        previous = perf_counter()
        result.steps.append(dict(**timing, code=status.code, elapsed_ms=round((previous-t)*1000, 2)))
        if not status.ok:
            return _failure(result, status, i)
    return result


def _failure(result, error, index=None):
    result.failed_index = index
    for key in ActionResult.model_fields:
        setattr(result, key, getattr(error, key))
    return result


def _reposition(robot, d, arm, xyz, angles, name, cancel):
    """Plan an empty-arm move, then advance the offline start for both arms."""
    joints = arm_slice(d.model, arm)
    q0 = d.qpos[joints].copy()
    # Both endpoints of an empty-arm yield are already above the workpiece
    # envelope. Avoid an extra up/down excursion, but still check every knot.
    points = [Waypoint(xyz_mm=xyz, rpy_deg=angles)]
    plan = trajectory_planner.plan(d, arm, points, d.model.key(robot.scene).qpos,
                                   robot._allowed, cancel, arc=True, cruise=True)
    if not plan.report.ok:
        return None, plan.report
    step = Stage(arm, name, q0, plan)
    d.qpos[joints] = plan.controls[-1]
    mj.mj_fwdPosition(d.model, d)
    return step, None


def _tidy_plan(robot, initial, req, candidates, drop, cancel):
    """Search only offline. A live failure must never start another attempt."""
    arms = ['left', 'right'] if req.arm == 'auto' else [req.arm]
    # Bias towards a short approach; use the return distance to break close calls.
    def cost(arm):
        start = pose(initial, arm)[0]*1000
        return np.linalg.norm(start-candidates[0].xyz) + .5*np.linalg.norm(start-drop)
    arms.sort(key=cost)
    if any(robot._grasp_contact(initial, arm) for arm in ('left', 'right')):
        return None, None, None, None, reject('夹爪已有负载，禁止整理', 'BUSY')
    failure = reject('没有可达的候选夹持姿态', 'IK_UNREACHABLE')
    failed = None
    for arm in arms:
        robot.skill_progress = SkillProgress(arm=arm, stage='planning', index=0, count=0)
        other = 'right' if arm == 'left' else 'left'
        partner, rot = pose(initial, other)
        options = _rank(robot, initial, req.model_copy(update={'arm': arm}),
                        [copy(g) for g in candidates], cancel)
        # First try without touching the partner. Only automatic arm selection
        # grants permission to move an empty, elevated partner out of the way.
        parked = None
        for g in options:
            actions = _actions(req, g, drop)
            stages, idx, error = _prepare(robot, initial, arm, actions, cancel, g.width, tidy=True)
            if stages:
                return arm, g, stages, None, None
            failure, failed = error, idx
            if req.arm != 'auto' or error.code != 'SELF_COLLISION' or partner[2] < .14:
                continue
            if parked is None:
                d = copy(initial)
                # A clearance pose for the robot, independent of object locations.
                side = 1 if other == 'left' else -1
                parked, obstacle = _reposition(robot, d, other, [115., side*250., 190.],
                                                rot.as_euler('xyz', degrees=True), 'park', cancel)
                if obstacle:
                    failure, failed = obstacle, 0
                    continue
            stages, idx, error = _prepare(robot, d, arm, actions, cancel, g.width, tidy=True)
            if error:
                failure, failed = error, idx+1
                continue
            stages.insert(0, parked)
            if req.return_home:
                final = copy(d)
                joints = arm_slice(final.model, arm)
                final.qpos[joints] = stages[-1].command.controls[-1]
                final.qpos[joints.stop:joints.stop+2] = [.05, -.05]
                mj.mj_fwdPosition(final.model, final)
                restore, error = _reposition(robot, final, other, partner*1000,
                                               rot.as_euler('xyz', degrees=True), 'restore', cancel)
                if error:
                    failure, failed = error, len(stages)
                    continue
                stages.append(restore)
            return arm, g, stages, None, None
    return None, None, None, failed, failure


def run(robot, req, cancel, views=None, preview=False):
    start = perf_counter()
    arm = req.arm
    result = SkillResult()
    robot.skill_progress = SkillProgress(arm='left' if arm == 'auto' else arm, stage='planning', index=0, count=0)
    try:
        with robot._lock:
            live = robot._live
        initial = robot.data
        drop = None
        if cancel.is_set():
            raise InterruptedError
        if isinstance(req, SequenceRequest):
            options = [None]
        else:
            if not views:
                return _failure(result, reject('请重新拍照', 'STALE_FRAME'))
            if isinstance(req, NamedPickRequest):
                target, destination = perception.identify(views[2][0], req.target)
            else:
                destination = getattr(req, 'destination_uv', None)
                target = req.target_uv
                for uv in (target, destination):
                    if uv is None:
                        continue
                    u, v = uv
                    region = np.s_[max(0,v-5):v+6, max(0,u-5):u+6]
                    change = abs(views[0][0][region]-views[2][0][region])
                    if not np.isfinite(change).all() or np.percentile(change, 90) > .005:
                        return _failure(result, reject('目标或落点深度变化，请重新拍照', 'STALE_FRAME'))
            if arm != 'auto' and _holding(robot, arm):
                return _failure(result, reject('夹爪已有负载，禁止自动张爪', 'BUSY'))
            obj, drop = perception.local_object(views[:2], target, destination, details=True)
            options = grasp_planner.candidates(obj.points, req.grasp_part, req.strategy,
                                               getattr(req, 'target', None), segment=obj)
            if isinstance(req, TidyRequest):
                arm, grasp, prepared, index, error = _tidy_plan(robot, initial, req, options, drop, cancel)
                if error:
                    return _failure(result, error, index)
                if sum(s.command.report.duration_s for s in prepared
                       if isinstance(s.command, trajectory_planner.Plan)) > 110:
                    return _failure(result, reject('整组运动超过 110 s', 'TRAJECTORY_LIMIT'))
                result.selected_arm = arm
            else:
                options = _rank(robot, initial, req, options, cancel)
                if not options:
                    return _failure(result, reject('没有可达的候选夹持姿态', 'IK_UNREACHABLE'))
        if not isinstance(req, TidyRequest):
            for grasp in options:
                actions = _actions(req, grasp, drop) if grasp else req.actions
                prepared, index, error = _prepare(robot, initial, arm, actions, cancel, grasp.width if grasp else None)
                if prepared:
                    break
            else:
                return _failure(result, error, index)
        if grasp:
            result.grasp = grasp.describe()
        result.planning_ms = round((perf_counter()-start)*1000, 2)
        if preview:
            return result
        return _execute(robot, live, prepared, cancel, result)
    except perception.VisionError as exc:
        return _failure(result, reject(str(exc), exc.code))
    except InterruptedError:
        return _failure(result, reject('任务已中断', 'ESTOP_ACTIVE'))
    finally:
        if not result.planning_ms:
            result.planning_ms = round((perf_counter()-start)*1000, 2)
        robot.skill_progress = None
