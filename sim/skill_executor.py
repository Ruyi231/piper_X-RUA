"""Single-admission local skills. Plan on disposable data; only the PD driver moves."""
from copy import copy
from dataclasses import dataclass
from time import perf_counter

import mujoco as mj
import numpy as np

from shared.schemas import (ActionResult, Arc, Grip, GripperRequest, Guard, Linear, NamedPickRequest,
                            SequenceRequest, SkillProgress, SkillResult, TidyRequest, Waypoint)
from . import frame_guard, grasp_planner, legacy_targets, perception, placement_planner, trajectory_planner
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
        end[2] = max(65., grasp.release_min, drop[2]+offset_z+25., 85. if grasp.part == 'handle' else 0.)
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


def _visual_plan(req, views):
    """Resolve only measured geometry. No motion, model state or scene metadata."""
    named = isinstance(req, NamedPickRequest)
    if named:
        target, destination = legacy_targets.identify(views[2][0], req.target)
    else:
        target = frame_guard.register(views, req.target_uv)
        destination = getattr(req, 'destination_uv', None)
        if destination is not None:
            frame_guard.register(views, destination, destination=True)
    head, side = (perception.point_cloud(*view) for view in views[:2])
    obj = perception.segment(head, target, side=side)
    ring = grasp_planner.ring_profile(obj.points, obj.support_mm)
    if named:
        legacy_targets.validate(req.target, obj, ring)
    if ring and ring.loaded:
        if not req.keep_upright or head[target[1], target[0], 2] > ring.height+5:
            raise perception.VisionError('检测到突出物，请选容器外壁并保持直立', 'SEGMENTATION_FAILED')
    options = grasp_planner.candidates(obj.points, req.grasp_part, req.strategy, segment=obj, ring=ring)
    placement = None
    if destination is not None:
        # Check the full silhouette, not the narrow strip between the pads.
        center = options[0].center
        # Do not change the assumed payload reference frame after choosing a site.
        options = [g for g in options if np.linalg.norm(g.center-center) <= 1.5]
        footprint = obj.points
        if not req.keep_upright:
            # Bound all candidate rotations by a disc around the payload
            # reference. A long object's yaw cannot be ignored at release.
            radius = max(np.linalg.norm(obj.points-np.r_[center, g.xyz[2]], axis=1).max() for g in options)
            theta = np.arange(64)*np.pi/32
            footprint = center + radius*np.c_[np.cos(theta), np.sin(theta)]
        placement = placement_planner.choose(head, side, destination, footprint, center)
        for g in options:
            g.release_min = placement.release_height(g, req.keep_upright)
        options = [g for g in options if g.release_min <= placement.xyz[2]+g.xyz[2]-g.support_mm+65]
        if not options:
            raise perception.VisionError('张爪空间不足，无法安全释放', 'INVALID_DESTINATION')
    return options, target, placement


def _plan_once(robot, req, cancel, views):
    result = SkillResult()
    arm = req.arm
    initial = robot.data
    drop = None
    if cancel.is_set():
        raise InterruptedError
    if isinstance(req, SequenceRequest):
        options = [None]
    else:
        if not views:
            return None, _failure(result, reject('照片已被替换或复位，请重新拍照', 'STALE_FRAME'))
        if arm != 'auto' and _holding(robot, arm):
            return None, _failure(result, reject('夹爪已有负载，禁止自动张爪', 'BUSY'))
        options, target, placement = _visual_plan(req, views)
        drop = placement.xyz if placement else None
        if isinstance(req, TidyRequest):
            arm, grasp, prepared, index, error = _tidy_plan(robot, initial, req, options, drop, cancel)
            if error:
                return None, _failure(result, error, index)
            if sum(s.command.report.duration_s for s in prepared
                   if isinstance(s.command, trajectory_planner.Plan)) > 110:
                return None, _failure(result, reject('整组运动超过 110 s', 'TRAJECTORY_LIMIT'))
            result.selected_arm = arm
        else:
            options = _rank(robot, initial, req, options, cancel)
            if not options:
                return None, _failure(result, reject('没有可达的候选夹持姿态', 'IK_UNREACHABLE'))
    if not isinstance(req, TidyRequest):
        for grasp in options:
            actions = _actions(req, grasp, drop) if grasp else req.actions
            prepared, index, error = _prepare(robot, initial, arm, actions, cancel, grasp.width if grasp else None)
            if prepared:
                break
        else:
            return None, _failure(result, error, index)
    if grasp:
        result.grasp = grasp.describe()
        result.grasp['target_uv'] = target
        if placement:
            result.grasp.update(destination_uv=placement.uv, destination_xyz_mm=placement.xyz.tolist(),
                                destination_shift_mm=round(placement.shift_mm, 2))
    return prepared, result


def run(robot, req, cancel, views=None, preview=False, refresh=None):
    """At most one *offline* replan. Never replay a live action on failure."""
    start = perf_counter()
    result = SkillResult()
    arm = 'left' if req.arm == 'auto' else req.arm
    robot.skill_progress = SkillProgress(arm=arm, stage='planning', index=0, count=0)
    try:
        with robot._lock:
            live = robot._live
        for attempt in range(2):
            prepared, result = _plan_once(robot, req, cancel, views)
            if not result.ok or preview:
                return result
            if cancel.is_set():
                raise InterruptedError
            if not refresh or not result.grasp:
                break
            try:
                latest = refresh()
            except TimeoutError:
                return _failure(result, reject('预检复拍超时', 'SENSOR_ERROR'))
            if cancel.is_set():
                raise InterruptedError
            result.grasp['replans'] = attempt
            if not frame_guard.changed(views, latest, result.grasp['target_uv'],
                                       result.grasp.get('destination_uv')):
                break
            if attempt or isinstance(req, NamedPickRequest) or perf_counter()-start > 4.:
                return _failure(result, reject('预检期间场景持续变化，请重新拍照', 'STALE_FRAME'))
            # Re-register against the original frozen observation; never
            # accumulate incremental shifts or use old pixels for verification.
            views[:] = latest
        result.planning_ms = round((perf_counter()-start)*1000, 2)
        return _execute(robot, live, prepared, cancel, result)
    except perception.VisionError as exc:
        return _failure(result, reject(str(exc), exc.code))
    except InterruptedError:
        return _failure(result, reject('任务已中断', 'ESTOP_ACTIVE'))
    finally:
        if not result.planning_ms:
            result.planning_ms = round((perf_counter()-start)*1000, 2)
        robot.skill_progress = None
