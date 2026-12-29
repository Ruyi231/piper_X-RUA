"""Compatibility HTTP executor. Agent-defined programs never call this module."""
from copy import copy
from time import perf_counter

import mujoco as mj
import numpy as np

from shared.schemas import (Arc, Grip, Guard, Linear, NamedPickRequest,
                            SequenceRequest, SkillProgress, SkillResult, TidyRequest, Waypoint)
from . import active_perception, frame_guard, grasp_planner, legacy_targets, perception, placement_planner, trajectory_planner
from .ik_solver import ArmIK, arm_slice, pose
from .safety import reject
from .kinematics import Kinematics
from .task_finish import standby_candidates
from .motion_program import Approach, Stage, _execute, _failure, _holding, _prepare


def _actions(req, grasp, drop):
    width = getattr(grasp, 'opening_mm', min(100., grasp.width+22))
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
        # An eccentric hold can swing further under gravity. Reserve extra
        # clearance by measured lever length, independent of the part label.
        swing = min(20., .5*np.linalg.norm(offset))
        end[2] = max(65.+swing, grasp.release_min, drop[2]+offset_z+25.)
        clearance = req.clearance_mm
        if grasp.rim_mm > grasp.support_mm:
            # The rounded arc starts moving laterally up to 30 mm below
            # its apex. Clear the rim with the load, not just the TCP.
            clearance = max(clearance, grasp.rim_mm+offset_z+45.-max(end[2], grasp.xyz[2]))
        steps.extend([Arc(type='move_arc', target_xyz_mm=end, target_rpy_deg=rpy,
                          clearance_mm=clearance), Guard(type='assert_grasp'),
                      Grip(type='gripper', action='open')])
        if req.end_policy != 'hold':
            steps.append(Guard(type='return_home' if req.end_policy == 'home' else req.end_policy))
    return steps


def _rank(robot, data, req, options, cancel):
    """Cheap endpoint pass before the costlier whole-path collision checks."""
    solver = ArmIK(data.model, req.arm, robot.home)
    q = data.qpos[solver.joints]
    valid = []
    poses = {}
    local = bool(options) and hasattr(options[0], 'opening_mm')
    for candidate in options:
        if cancel.is_set():
            raise InterruptedError
        key = (*candidate.xyz, *candidate.rotation.as_quat())
        if local and key in poses:
            continue
        if local and len(poses) >= 48:
            break
        solution = solver.solve(copy(data), candidate.xyz/1000, candidate.rotation, cancel=cancel)
        poses[key] = solution.ok
        if solution.ok:
            margin = np.minimum(solution.q-solver.low, solver.high-solution.q).min()
            candidate.score += 5*min(.5, margin) - 2*np.linalg.norm(solution.q-q)
            valid.append(candidate)
        if len(valid) >= 6:
            break
    ranked = sorted(valid, key=lambda item: -item.score)
    if local and valid:
        # Try diverse poses first; retain alternate widths for approach collisions.
        ids = {id(c) for c in valid}
        for candidate in options:
            if id(candidate) not in ids and poses.get((*candidate.xyz, *candidate.rotation.as_quat())):
                ranked.append(candidate)
                if len(ranked) >= 12:
                    break
    return ranked


def _reposition(robot, d, arm, xyz, angles, name, cancel, protect):
    """Plan an empty-arm move, then advance the offline start for both arms."""
    joints = arm_slice(d.model, arm)
    q0 = d.qpos[joints].copy()
    # Both endpoints of an empty-arm yield are already above the workpiece
    # envelope. Avoid an extra up/down excursion, but still check every knot.
    points = [Waypoint(xyz_mm=xyz, rpy_deg=angles)]
    plan = trajectory_planner.plan(d, arm, points, robot.home, robot.allowed, cancel,
                                   arc=True, cruise=True, guard=robot.guard(arm))
    if not plan.report.ok:
        return None, plan.report
    step = Stage(arm, name, q0, plan, protect=protect)
    d.qpos[joints] = plan.controls[-1]
    mj.mj_fwdPosition(d.model, d)
    return step, None


def _tidy_plan(robot, initial, req, candidates, drop, cancel, *, result, protect=False):
    """Search only offline. A live failure must never start another attempt."""
    arms = ['left', 'right'] if req.arm == 'auto' else [req.arm]
    # Bias towards a short approach; use the return distance to break close calls.
    def cost(arm):
        start = pose(initial, arm)[0]*1000
        return np.linalg.norm(start-candidates[0].xyz) + .5*np.linalg.norm(start-drop)
    arms.sort(key=cost)
    if robot.loaded:
        return None, None, None, None, reject('夹爪已有负载，禁止整理', 'BUSY')
    failure = reject('没有可达的候选夹持姿态', 'IK_UNREACHABLE')
    failed = failed_arm = failed_stage = None
    for arm in arms:
        other = 'right' if arm == 'left' else 'left'
        partner, rot = pose(initial, other)
        options = _rank(robot, initial, req.model_copy(update={'arm': arm}),
                        [copy(g) for g in candidates], cancel)
        # First try without touching the partner. Only automatic arm selection
        # grants permission to move an empty, elevated partner out of the way.
        # Keep alternate starts lazy and reusable across grasp candidates. A safe
        # parking move alone says nothing about the transfer or restoration.
        slots = standby_candidates(initial, other, robot.world, corridor_mm=(candidates[0].xyz, drop))
        parking = []
        angles = rot.as_euler('xyz', degrees=True)
        for g in options:
            actions = _actions(req, g, drop)
            stages, idx, error = _prepare(robot, initial, arm, actions, cancel, g.width, tidy=True, protect=protect)
            if stages:
                return arm, g, stages, None, None
            failure, failed = error, idx
            failed_arm, failed_stage = arm, getattr(actions[idx], 'action', actions[idx].type)
            if req.arm != 'auto' or error.code != 'SELF_COLLISION' or partner[2] < .14:
                continue
            for slot in range(3):
                if slot == len(parking):
                    for xyz in slots:
                        d = copy(initial)
                        parked, obstacle = _reposition(robot, d, other, xyz, angles, 'park', cancel, protect)
                        if parked:
                            parking.append((d, parked))
                            break
                        if not parking:
                            failure, failed, failed_arm, failed_stage = obstacle, 0, other, 'park'
                    else:
                        break
                d, parked = parking[slot]
                stages, idx, error = _prepare(robot, d, arm, actions, cancel, g.width, tidy=True, protect=protect)
                if error:
                    failure, failed = error, idx+1
                    failed_arm, failed_stage = arm, getattr(actions[idx], 'action', actions[idx].type)
                    if error.code != 'SELF_COLLISION':
                        break
                    continue
                stages.insert(0, parked)
                if req.end_policy == 'home':
                    final = copy(d)
                    joints = arm_slice(final.model, arm)
                    final.qpos[joints] = stages[-1].command.controls[-1]
                    final.qpos[joints.stop:joints.stop+2] = [.05, -.05]
                    mj.mj_fwdPosition(final.model, final)
                    restore, error = _reposition(robot, final, other, partner*1000, angles, 'restore', cancel, protect)
                    if error:
                        failure, failed = error, len(stages)
                        failed_arm, failed_stage = other, 'restore'
                        continue
                    stages.append(restore)
                return arm, g, stages, None, None
    result.failed_arm, result.failed_stage = failed_arm, failed_stage
    return None, None, None, failed, failure


def _visual_plan(req, views, fused=None):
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
    obj = fused.segment if fused else perception.segment(head, target, side=side)
    ring = grasp_planner.ring_profile(obj.points, obj.support_mm)
    if named:
        legacy_targets.validate(req.target, obj, ring)
    if ring and ring.loaded:
        if not req.keep_upright or head[target[1], target[0], 2] > ring.height+5:
            raise perception.VisionError('检测到突出物，请选容器外壁并保持直立', 'SEGMENTATION_FAILED')
    if fused:
        from .local_grasps import propose
        options = propose(obj, fused.points, req.grasp_part, req.strategy, keep_upright=req.keep_upright)
    else:
        options = grasp_planner.candidates(obj.points, req.grasp_part, req.strategy, segment=obj, ring=ring)
        if (req.grasp_part != 'handle' and not (ring and ring.loaded) and
                grasp_planner.closing_risk(obj.points, options[0])):
            # Preserve the requested part and strategy, and check the whole
            # silhouette and neighbouring obstacles at the new height too.
            try:
                upper = grasp_planner.candidates(obj.points, 'body', req.strategy, segment=obj,
                                                 ring=ring, upper_band=True)
            except perception.VisionError as exc:
                if exc.code != 'GRIPPER_CLEARANCE':
                    raise
            else:
                # An upper grip is another geometric alternative, not an
                # unconditional override of other clear contact regions.
                options.extend(g for g in upper if not grasp_planner.closing_risk(obj.points, g))
                options.sort(key=lambda g: (bool(grasp_planner.closing_risk(obj.points, g)),
                                            grasp_planner._rank_key(g)))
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


def _clearance_variants(grasp, views, placement, req):
    """Try either side of the pad centre without changing yaw, part or closing width."""
    yield grasp
    if grasp is None:
        return
    cloud = perception.grasp_cloud(views)
    for dx in (1., -1., 2., -2.):
        adjusted = copy(grasp)
        adjusted.xyz = grasp.xyz + grasp.rotation.apply([dx, 0., 0.])
        try:
            perception.evaluate_grasp(views, adjusted.xyz, grasp.rotation, min(100., grasp.width+22), grasp.width,
                                      cloud=cloud)
        except perception.VisionError:
            continue
        if placement is not None:
            adjusted.release_min = placement.release_height(adjusted, req.keep_upright)
        yield adjusted


def _plan_once(robot, req, cancel, views, *, fused=None, result=None):
    if result is None:
        result = SkillResult()
    arm = req.arm
    if not isinstance(req, SequenceRequest) and not views:
        return None, _failure(result, reject('照片已被替换或复位，请重新拍照', 'STALE_FRAME'))
    if fused is not None:
        # Include all validated wrist returns, not just the target segment,
        # when checking obstacles along a shortcut's entire transport path.
        depth, params = views[0]
        views = [(depth, dict(params, wrist_points_mm=fused.wrist_points)), *views[1:]]
    context = Kinematics(robot, views)
    initial = context.initial
    drop = None
    if cancel.is_set():
        raise InterruptedError
    if isinstance(req, SequenceRequest):
        options = [None]
    else:
        if arm != 'auto' and _holding(robot, arm):
            return None, _failure(result, reject('夹爪已有负载，禁止自动张爪', 'BUSY'))
        options, target, placement = _visual_plan(req, views, fused)
        if fused:
            result.inspection['candidates'] = len(options)
        drop = placement.xyz if placement else None
        if isinstance(req, TidyRequest):
            arm, grasp, prepared, index, error = _tidy_plan(
                context, initial, req, options, drop, cancel, result=result, protect=True)
            if error:
                return None, _failure(result, error, len(result.steps)+index if index is not None else None,
                                      arm=result.failed_arm, stage=result.failed_stage)
            duration = sum(s.command.report.duration_s for s in prepared
                           if isinstance(s.command, trajectory_planner.Plan))
            if duration + (result.inspection or {}).get('motion_s', 0) > 110:
                return None, _failure(result, reject('整组运动超过 110 s', 'TRAJECTORY_LIMIT'))
            result.selected_arm = arm
        else:
            options = _rank(context, initial, req, options, cancel)
            if not options:
                return None, _failure(result, reject('没有可达的候选夹持姿态', 'IK_UNREACHABLE'))
    if not isinstance(req, TidyRequest):
        for proposed in options:
            for grasp in _clearance_variants(proposed, views, placement if proposed else None, req):
                actions = _actions(req, grasp, drop) if grasp else req.actions
                prepared, index, error = _prepare(context, initial, arm, actions, cancel, grasp.width if grasp else None,
                                                  protect=grasp is not None)
                # Only the automatic skill may refine a near-edge optical fit.
                if (prepared or error.code != 'OBSTACLE_COLLISION' or not error.collision or
                        error.collision.get('kind') != 'observed' or getattr(actions[index], 'action', None) != 'close'):
                    break
            if prepared:
                break
        else:
            return None, _failure(result, error, index, arm=arm,
                                  stage=getattr(actions[index], 'action', actions[index].type))
    if grasp:
        result.grasp = grasp.describe()
        result.grasp['target_uv'] = target
        if placement:
            result.grasp.update(destination_uv=placement.uv, destination_xyz_mm=placement.xyz.tolist(),
                                destination_shift_mm=round(placement.shift_mm, 2))
    return prepared, result


def _assess(req, views):
    survey = active_perception._survey(req, views, destination=req.destination_uv)
    segment = survey.segment
    if segment is None or req.scan == 'always':
        return survey
    if req.grasp_part == 'handle':
        survey.reason = 'fine_part'
    elif req.scan == 'auto' and not survey.reason:
        # A dense lid can conceal a narrower wall or an overhanging shoulder.
        # Check the preferred pose before spending time on whole-path IK.
        try:
            preferred = grasp_planner.candidates(segment.points, req.grasp_part, req.strategy, segment=segment)[0]
        except perception.VisionError as exc:
            if exc.code not in ('NO_GRASP', 'GRIPPER_CLEARANCE'):
                raise
            survey.reason = exc.code
        else:
            survey.reason = grasp_planner.closing_risk(segment.points, preferred)
    return survey


def _active(robot, live, req, cancel, views, refresh, scan, result, start):
    survey = _assess(req, views)
    if not survey.reason:
        # A simple target should incur no extra motion. Only missing geometric
        # evidence may upgrade a dry run to a survey, never a live failure.
        try:
            prepared, result = _plan_once(robot, req, cancel, views, result=result)
        except perception.VisionError as exc:
            if exc.code not in ('NO_GRASP', 'GRIPPER_CLEARANCE'):
                raise
            survey.reason = exc.code
        else:
            if not result.ok:
                return result
            result.inspection = dict(mode=req.scan, reason='sufficient', views=[])
            active_perception.check_scene(views, refresh(), survey, result.grasp['destination_uv'])
            return _commit(robot, live, req, prepared, cancel, result, start)
    result.inspection = dict(mode=req.scan, reason=survey.reason)
    fused = active_perception.inspect(robot, live, req, survey, views, refresh, scan, cancel, result)
    if fused is None:
        return result
    arm = result.inspection['arm']
    robot.skill_progress = SkillProgress(arm=arm, stage='planning', index=0, count=0)
    prepared, result = _plan_once(robot, req, cancel, views, fused=fused, result=result)
    if not result.ok:
        return result
    active_perception.check_scene(views, refresh(), survey, result.grasp['destination_uv'])
    return _commit(robot, live, req, prepared, cancel, result, start)


def _planning_ms(start, result):
    return round((perf_counter()-start)*1000-sum(s['elapsed_ms'] for s in result.steps), 2)


def _commit(robot, live, req, prepared, cancel, result, start):
    if not robot.consume_frame(req.frame_id):
        raise perception.VisionError('抓取前照片已失效', 'STALE_FRAME')
    result.planning_ms = _planning_ms(start, result)
    return _execute(robot, live, prepared, cancel, result)


def run(robot, req, cancel, views=None, preview=False, refresh=None, scan=None):
    """At most one *offline* replan. Never replay a live action on failure."""
    start = perf_counter()
    result = SkillResult()
    arm = 'left' if req.arm == 'auto' else req.arm
    robot.skill_progress = SkillProgress(arm=arm, stage='planning', index=0, count=0)
    try:
        live = robot.motion_token()
        if not preview and isinstance(req, TidyRequest) and req.scan != 'off':
            if not refresh or not scan:
                raise perception.VisionError('缺少观察回调', 'SENSOR_ERROR')
            try:
                result = _active(robot, live, req, cancel, views, refresh, scan, result, start)
                return result
            except TimeoutError:
                return _failure(result, reject('主动观察采集超时', 'SENSOR_ERROR'))
            finally:
                if result.steps and not result.planning_ms:
                    # Failed after observation but before grasp admission.
                    robot.consume_frame(req.frame_id)
                    result.planning_ms = _planning_ms(start, result)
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
