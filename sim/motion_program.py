"""Shared motion compiler and PD executor. Plan on disposable data; only the PD driver moves."""
from copy import copy
from dataclasses import dataclass
from time import perf_counter

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from shared.schemas import (ActionResult, AnalyzeRegionRequest, Arc, CompareProgramsRequest, Grip, GripperRequest, Linear,
                            EvaluateGraspRequest, EvaluateGraspsRequest, InspectGraspsRequest,
                            ProgramResult, SkillProgress, Spline, Waypoint)
from . import frame_guard, perception, trajectory_planner
from .ik_solver import arm_slice, pose
from .safety import reject


@dataclass
class Approach:
    pre: Arc
    target: Linear
    opening_mm: float
    type = 'approach'


@dataclass
class Stage:
    arm: str
    name: str
    start: np.ndarray
    command: trajectory_planner.Plan | GripperRequest | None
    allowed: np.ndarray | None = None
    expected_width: float | None = None
    holds: tuple = ()
    receive_from: str | None = None


def _prepare(robot, initial, arm, actions, cancel, width=None, *, tidy=False, program=None, views=None, protect=False,
             rollout_payload=None):
    """Dry-run every segment in order, including the predicted jaw envelope."""
    d = copy(initial)
    m = d.model
    joints = arm_slice(m, arm)
    fingers = slice(joints.stop, joints.stop+2)
    other = 'right' if arm == 'left' else 'left'
    home = m.key(robot.scene).qpos
    prepared = []
    duration = 0.
    strict = program is not None
    protect = protect or strict
    carrying = protect and robot._grasp_contact(initial, arm)
    if protect:
        policies = {pads: robot.program_contacts(arm, pads) for pads in (False, True)}
    for i, action in enumerate(actions):
        if cancel.is_set():
            raise InterruptedError
        name = action.action if isinstance(action, Grip) else action.type
        opening = expected = None
        start = d.qpos[joints].copy()
        policy = policies[carrying or name == 'close'] if protect else None
        if isinstance(action, Grip):
            command = GripperRequest(arm=arm, action=action.action, opening_mm=action.opening_mm)
            if protect:
                if carrying and name != 'open':
                    return None, i, reject('已有夹持，必须明确 open 释放', 'BUSY')
                if strict and name == 'close':
                    xyz, rot = pose(d, arm)
                    gap = float((d.qpos[fingers][0]-d.qpos[fingers][1])*1000)
                    width = action.expected_width_mm
                    try:
                        program.grasp = perception.evaluate_grasp(views, xyz*1000, rot, gap, width)
                    except perception.VisionError as exc:
                        program.obstruction = getattr(exc, 'detail', None)
                        return None, i, reject(str(exc), exc.code)
                carrying = name == 'close'
            expected = width if name == 'close' else None
            if expected is not None and policy is None:
                policy = robot.program_contacts(arm, True)
            target = np.array([command.target_mm, -command.target_mm])/2000
            error = robot.sweep_jaws(d, command, d.qpos[fingers].copy(), target, fingers, other, policy,
                                     expected_width=expected)
            if error:
                return None, i, error
        elif action.type == 'assert_grasp':
            if strict and not carrying:
                return None, i, reject('此阶段没有预期夹持', 'GRASP_FAILED')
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
            if arc:
                points = trajectory_planner.arc_waypoints(pose(d, arm)[0], leg.target_xyz_mm,
                                                          leg.target_rpy_deg, leg.clearance_mm)
            elif isinstance(leg, Spline):
                points = leg.waypoints
            else:
                points = [Waypoint(xyz_mm=leg.target_xyz_mm, rpy_deg=leg.target_rpy_deg)]
            if isinstance(action, Approach):
                opening = action.opening_mm
                points.append(Waypoint(xyz_mm=action.target.target_xyz_mm, rpy_deg=action.target.target_rpy_deg))
            fk_policy = policy if protect else robot._allowed
            if rollout_payload is not None and carrying:
                # Static FK cannot move a free body with its gripper. Defer
                # ONLY the held pair to the mandatory physical rollout; keep
                # the original stage policy for every simulated and live tick.
                fk_policy = fk_policy.copy()
                load = np.flatnonzero(m.geom_bodyid == rollout_payload)
                moving = [i for i, b in enumerate(m.geom_bodyid) if m.body(b).name.startswith(arm+'_')]
                fk_policy[np.ix_(moving, load)] = fk_policy[np.ix_(load, moving)] = True
            command = trajectory_planner.plan(
                d, arm, points, home, fk_policy, cancel,
                arc=arc, opening_mm=opening, cruise=tidy or protect,
                duration_s=getattr(leg, 'duration_s', None), max_speed_mps=getattr(leg, 'max_speed_mps', .25))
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
        prepared.append(Stage(arm, name, start, command, policy, expected))
    return prepared, None, None


def _holding(robot, arm):
    with robot._lock:
        return robot._grasp_contact(robot._live, arm)


def _execute(robot, live, prepared, cancel, result, *, on_step=None):
    guarded = set()
    if isinstance(result, ProgramResult):
        guarded = {arm for arm in ('left', 'right') if _holding(robot, arm)}
    previous = None
    offset = len(result.steps)
    for i, item in enumerate(prepared):
        arm, stage, start, command = item.arm, item.name, item.start, item.command
        if cancel.is_set():
            raise InterruptedError
        robot.skill_progress = SkillProgress(arm=arm, stage=stage, index=i, count=len(prepared))
        t = perf_counter()
        timing = dict(arm=arm, stage=stage, gap_ms=round((t-previous)*1000, 3) if previous else 0.)
        if any(robot._contact_body(robot.data, side) != body for side, body in item.holds):
            return _failure(result, reject('协作夹持状态已变化', 'GRASP_LOST'), offset+i,
                            phase='execution', stage=stage, arm=arm)
        if command is None:
            status = ActionResult() if _holding(robot, arm) else reject('未确认双指夹住同一物体', 'GRASP_FAILED')
        elif isinstance(command, GripperRequest):
            feedback = {} if item.expected_width is not None else None
            status = robot.gripper(command, cancel, allowed=item.allowed, expected_width=item.expected_width,
                                   feedback=feedback, required_holds=item.holds)
            if feedback:
                timing['contact'] = feedback
            if status.ok and command.action == 'close' and _holding(robot, arm):
                guarded.add(arm)
            elif status.ok:
                guarded.discard(arm)
            with robot._lock:
                d = robot._live
                gap = d.joint(arm+'_gripper_joint1').qpos[0] - d.joint(arm+'_gripper_joint2').qpos[0]
            timing['jaw_mm'] = round(float(gap)*1000, 2)
            if status.ok and item.expected_width is not None:
                width = item.expected_width
                if arm not in guarded or timing['jaw_mm'] < 1.2:
                    status = reject('未检测到可靠双指夹持，停止搬运', 'GRASP_FAILED')
                elif abs(timing['jaw_mm']-width) > min(12., width*.45):
                    status = reject('夹持宽度与视觉候选不符，停止搬运', 'GRASP_FAILED')
            if status.ok and item.receive_from:
                data = robot.data
                body = robot._contact_body(data, item.receive_from)
                timing['same_load'] = bool(body is not None and body == robot._contact_body(data, arm))
                if not timing['same_load']:
                    status = reject('未确认两臂夹住同一物体，禁止释放', 'GRASP_FAILED')
            if status.ok and command.action == 'open' and _holding(robot, arm):
                status = reject('张爪后仍有夹持接触', 'RELEASE_FAILED')
        elif arm in guarded and not _holding(robot, arm):
            status = reject('搬运前失去夹持', 'GRASP_LOST')
        elif np.max(abs(robot.data.qpos[arm_slice(robot.model, arm)]-start)) > .01:
            status = reject('实际关节与预检起点偏离，请重新观察', 'TRACKING_ERROR')
        else:
            status = robot.submit_plan(command, arm, cancel, live, require_grasp=arm in guarded, allowed=item.allowed,
                                       required_holds=item.holds)
        previous = perf_counter()
        result.steps.append(dict(**timing, code=status.code, elapsed_ms=round((previous-t)*1000, 2)))
        if not status.ok:
            return _failure(result, status, offset+i, phase='execution', stage=stage, arm=arm)
        if on_step:
            on_step(item)
    return result


def _failure(result, error, index=None, *, phase='preflight', stage=None, arm=None):
    result.failed_index = index
    result.failure_phase = phase
    result.failed_stage = stage
    result.failed_arm = arm
    result.failed_waypoint_idx = getattr(error, 'failed_waypoint_idx', None)
    for key in ActionResult.model_fields:
        setattr(result, key, getattr(error, key))
    return result


def _preview(initial, prepared, cancel):
    """Decimate the actual timed joint controls, not a line between TCP endpoints."""
    d = copy(initial)
    segments = []
    for item in prepared:
        plan = item.command
        row = dict(stage=item.name, arm=item.arm)
        if isinstance(plan, trajectory_planner.Plan):
            joints = arm_slice(d.model, item.arm)
            path = []
            for i in np.linspace(0, len(plan.controls)-1, min(33, len(plan.controls)), dtype=int):
                if cancel.is_set():
                    raise InterruptedError
                d.qpos[joints] = plan.controls[i, :6]
                mj.mj_fwdPosition(d.model, d)
                xyz, rot = pose(d, item.arm)
                path.append(dict(t_s=(int(i)+1)*d.model.opt.timestep, xyz_mm=(xyz*1000).round(3).tolist(),
                                 rpy_deg=rot.as_euler('xyz', degrees=True).round(3).tolist()))
            row.update(duration_s=plan.report.duration_s, path=path,
                       max_pos_err_mm=plan.report.max_pos_err_mm, max_rot_err_deg=plan.report.max_rot_err_deg)
        segments.append(row)
    return segments


def _compile(robot, initial, plan, cancel, views, result, *, evidence=None):
    """Use the same contact-aware compiler for comparison, preview and dispatch."""
    arms = [a.arm or plan.arm for a in plan.actions]
    result.selected_arm = arms[0] if len(set(arms)) == 1 else None
    if evidence is not None or result.selected_arm is None or plan.pickup_arm:
        from .serial_program import prepare_serial
        prepared, index, error = prepare_serial(robot, initial, arms, plan.actions, cancel, result, views,
                                                evidence=evidence)
    else:
        prepared, index, error = _prepare(robot, initial, arms[0], plan.actions, cancel, program=result, views=views)
    if error:
        action = plan.actions[index]
        _failure(result, error, index, stage=getattr(action, 'action', action.type), arm=arms[index])
    return prepared


def _compare(robot, req, cancel, views, refresh, result):
    from .serial_program import RolloutEvidence
    from .rollout_cache import PrefixCache, program_key, similar_pickup
    from .retreat_planner import search
    initial = robot.data
    cache, robot._comparison_cache = robot._comparison_cache, None
    if cache is None or not cache.matches(req.frame_id, initial):
        cache = PrefixCache(req.frame_id, initial)
    rows, seen = [], {}
    for index, plan in enumerate(req.programs):
        if cancel.is_set():
            raise InterruptedError
        robot.skill_progress = SkillProgress(arm=plan.actions[0].arm or plan.arm, stage='planning',
                                             index=index, count=len(req.programs))
        key = program_key(plan)
        if key in seen:
            first = seen[key]
            rows.append(dict(rows[first], index=index, duplicate_of=first))
            continue
        seen[key] = index
        # The pickup arm is included even when the shared prefix ends before close.
        # Each candidate has its own mask, contact records and mutable data.
        local = list(views)
        if arm := plan.pickup_arm:
            for i, (depth, params) in enumerate(views[:2]):
                attributes = params.copy()
                attributes.pop('arm_depth_m', None)
                masks = attributes.pop('arm_depth_by_side', {})
                if arm in masks:
                    attributes['arm_depth_m'] = masks[arm]
                local[i] = depth, attributes

        def rehearse(candidate):
            verdict = ProgramResult()
            prefix = tuple((candidate.pickup_arm, part) for part in program_key(candidate))
            evidence = RolloutEvidence(cache=cache, key=prefix)
            _compile(robot, initial, candidate, cancel, local, verdict, evidence=evidence)
            return verdict, evidence

        verdict, evidence = rehearse(plan)
        row = verdict.model_dump(exclude_none=True, exclude={'steps', 'planning_ms'})
        if req.repair_retreat and not verdict.ok:
            repair = search(plan, verdict, evidence, cancel, rehearse)
            if repair is not None:
                row['repair'] = repair
        if plan.pickup_arm:
            row['pickup_arm'] = plan.pickup_arm
            similar = similar_pickup(rows, verdict.grasp, plan.pickup_arm)
            if similar is not None:
                row['similar_pickup_to'] = similar
        rows.append(dict(row, index=index, duration_s=evidence.duration_s, contacts=evidence.contacts,
                         reused_prefix_steps=evidence.reused))
    if cancel.is_set():
        raise InterruptedError
    # No successful rows escape if the frame changed during the comparison.
    frame_guard.validate_program(refresh())
    if cancel.is_set():
        raise InterruptedError
    with robot._lock:
        if robot._frame and robot._frame[0] == req.frame_id:
            robot._comparison_cache = cache
    result.evaluations = rows
    return result


def run(robot, req, cancel, views, *, preview, refresh, scan=None):
    """No semantic policy or program selection. Only observation can choose an authorized arm."""
    start = perf_counter()
    analysis = isinstance(req, AnalyzeRegionRequest)
    result = ProgramResult(selected_arm=None if analysis else getattr(req, 'arm', None))
    try:
        if analysis and views and any(not np.any(np.isfinite(d) & (d > 0)) for d, _ in views[:2]):
            raise perception.VisionError('固定相机无有效深度', 'SENSOR_ERROR')
        frame_guard.validate_program(views)
        if analysis:
            from .active_perception import analyze_region
            return analyze_region(robot, req, views, refresh, scan, cancel, result)
        if isinstance(req, CompareProgramsRequest):
            return _compare(robot, req, cancel, views, refresh, result)
        if isinstance(req, EvaluateGraspsRequest):
            if isinstance(req, InspectGraspsRequest):
                from .active_perception import inspect_candidates
                points = inspect_candidates(robot, req, views, refresh, scan, cancel, result)
                if points is None:
                    return result
                views[0][1]['wrist_points_mm'] = points
            cloud = perception.grasp_cloud(views)
            result.evaluations = []
            for index, candidate in enumerate(req.candidates):
                if cancel.is_set():
                    raise InterruptedError
                rot = Rotation.from_euler('xyz', candidate.rpy_deg, degrees=True)
                try:
                    grasp = perception.evaluate_grasp(views, candidate.xyz_mm, rot, candidate.opening_mm,
                                                      candidate.expected_width_mm, cloud=cloud)
                    row = dict(ok=True, code='OK', grasp=grasp)
                except perception.VisionError as exc:
                    row = dict(ok=False, code=exc.code, message=str(exc), obstruction=getattr(exc, 'detail', None))
                result.evaluations.append(dict(index=index, **row))
            if isinstance(req, InspectGraspsRequest):
                if cancel.is_set():
                    raise InterruptedError
                result.inspection['frame_id'] = robot.bind_inspection(req.frame_id, points)
            return result
        if isinstance(req, EvaluateGraspRequest):
            rot = Rotation.from_euler('xyz', req.rpy_deg, degrees=True)
            result.grasp = perception.evaluate_grasp(views, req.xyz_mm, rot, req.opening_mm, req.expected_width_mm)
            return result
        robot.skill_progress = SkillProgress(arm=req.actions[0].arm or req.arm, stage='planning',
                                             index=0, count=len(req.actions))
        with robot._lock:
            live = robot._live
        initial = robot.data
        prepared = _compile(robot, initial, req, cancel, views, result)
        if not result.ok:
            return result
        if preview:
            result.preview = _preview(initial, prepared, cancel)
            return result
        if cancel.is_set():
            raise InterruptedError
        frame_guard.validate_program(refresh())
        if not robot.consume_frame(req.frame_id):
            return _failure(result, reject('预检期间照片已失效', 'STALE_FRAME'))
        result.planning_ms = round((perf_counter()-start)*1000, 2)
        return _execute(robot, live, prepared, cancel, result)
    except perception.VisionError as exc:
        result.obstruction = getattr(exc, 'detail', None)
        stage = 'evaluate_grasp' if isinstance(req, EvaluateGraspRequest) else None
        if analysis:
            stage = 'inspection' if result.steps else 'analyze_region'
        return _failure(result, reject(str(exc), exc.code), stage=stage, arm=result.selected_arm,
                        phase='inspection' if result.steps else 'preflight')
    except TimeoutError:
        return _failure(result, reject('观察采集超时', 'SENSOR_ERROR'),
                        phase='inspection' if result.steps else 'preflight',
                        stage='inspection' if result.steps else None, arm=(result.inspection or {}).get('arm'))
    except InterruptedError:
        return _failure(result, reject('程序已中断', 'ESTOP_ACTIVE'))
    finally:
        if isinstance(req, (AnalyzeRegionRequest, InspectGraspsRequest)) and result.steps:
            robot.consume_frame(req.frame_id)
        if not result.planning_ms:
            result.planning_ms = round((perf_counter()-start)*1000-sum(s['elapsed_ms'] for s in result.steps), 2)
        robot.skill_progress = None
