"""Shared motion compiler and PD executor. Plan on disposable data; only the PD driver moves."""
from copy import copy
from dataclasses import dataclass
from time import perf_counter

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from shared.feedback import GripperFeedback, Hold
from shared.guarded_contact import ContactLimits, TouchGate
from shared.schemas import (ActionResult, AnalyzeRegionRequest, Arc, CompareProgramsRequest, Grip, GripperRequest, Linear,
                            EvaluateGraspRequest, EvaluateGraspsRequest, InspectGraspsRequest,
                            ProgramResult, SkillProgress, Spline, Waypoint)
from . import frame_guard, perception, trajectory_planner
from .ik_solver import arm_slice, pose
from .kinematics import Kinematics, ObservedWorld, unverified_payload
from .payload import Payload
from .task_finish import END_STAGES, expand, exit_paths, measured_finish
from .contact_motion import stroke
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
    min_opening: float | None = None
    receive_from: str | None = None
    protect: bool = False
    contact: ContactLimits | None = None
    release_to: str | None = None
    payload: Payload | None = None


def _prepare(robot, initial, arm, actions, cancel, width=None, *, tidy=False, program=None, views=None, protect=False,
             predicted_holds=None, evidence=None, trace_leg=None):
    """Use only FK, sensor feedback and observed surfaces outside explicit physics diagnostics."""
    d = copy(initial)
    m = d.model
    prepared = []
    duration = 0.
    strict = program is not None
    protect = protect or strict
    geometry = strict and isinstance(robot, Kinematics)
    if geometry:
        # A proposal may replace its immutable world, never the batch's input.
        robot = copy(robot)
    holds = set(robot.loaded if predicted_holds is None else predicted_holds)
    offset = 0
    if evidence is not None:
        duration, holds = evidence.restore(d, holds, program)
        offset = evidence.reused
        if offset:
            robot.world = evidence.world
    home = robot.home
    default_arm = arm
    for i, action in enumerate(actions[offset:], offset):
        if cancel.is_set():
            raise InterruptedError
        name = action.action if isinstance(action, Grip) else action.type
        arm = getattr(action, 'arm', None) or default_arm
        other = 'right' if arm == 'left' else 'left'
        joints = arm_slice(m, arm)
        fingers = slice(joints.stop, joints.stop+2)
        carrying = arm in holds
        donor = getattr(action, 'receive_from', None)
        receiver = getattr(action, 'release_to', None)
        if receiver and (not carrying or receiver not in holds):
            return None, i, reject('交出前须确认双方仍夹持', 'GRASP_FAILED')
        if geometry and robot.loaded and name == 'close' and not donor and not holds:
            return None, i, reject('释放后拾取新负载须重新观察', 'GRASP_FAILED')
        if strict and name == 'close' and holds and not donor and not carrying:
            return None, i, reject('已有负载，接手须明确 receive_from', 'GRASP_FAILED')
        if donor and (donor not in holds or carrying):
            return None, i, reject('接手要求交出臂仍夹持且接收臂为空', 'GRASP_FAILED')
        if name in END_STAGES and holds:
            return None, i, reject('有负载时不能执行任务回位', 'BUSY')
        if len(holds) == 2 and name not in ('open', 'assert_grasp'):
            return None, i, reject('共同夹持期间禁止拖动另一臂', 'BUSY')
        # A dual opening changes which TCP owns the remaining load, even
        # without a release_to hint. Don't silently drop or transfer an
        # unregistered anchor. A final in-place release is not a transfer.
        changes_load = carrying and name != 'assert_grasp' and (name != 'open' or len(holds) > 1)
        if geometry and robot.loaded and robot.world.payload is None and (donor or changes_load):
            program.obstruction = dict(part='payload', arm=donor or arm, holding=True,
                                       reason='unmatched' if robot.anchor else 'no_anchor')
            return None, i, unverified_payload()
        opening = expected = None
        start = d.qpos[joints].copy()
        pads = carrying or name == 'close'
        contact = None
        surface = getattr(action, 'surface_xyz_mm', None)
        if surface is not None:
            if name not in robot.contact_capabilities:
                return None, i, reject('驱动未授权该接触动作', 'UNSUPPORTED')
            if holds:
                return None, i, reject('有负载时禁止空爪接触运动', 'BUSY')
        policy = robot.policy(arm, pads or surface is not None, protect)
        minimum = getattr(action, 'min_opening_mm', None)
        if protect and carrying and isinstance(action, Grip) and name != 'open':
            return None, i, reject('已有夹持，必须明确 open 释放', 'BUSY')
        if name == 'close':
            expected = getattr(action, 'expected_width_mm', width)
            gap = float((d.qpos[fingers][0]-d.qpos[fingers][1])*1000)
            if protect and gap < max(minimum or 0., expected or 2.)+2:
                return None, i, reject('预张开度不足', 'GRIPPER_CLEARANCE')
            if strict and not donor:
                xyz, rot = pose(d, arm)
                try:
                    program.grasp = perception.evaluate_grasp(views, xyz*1000, rot, gap, expected)
                except perception.VisionError as exc:
                    program.obstruction = getattr(exc, 'detail', None)
                    return None, i, reject(str(exc), exc.code)
                expected = program.grasp['width_mm']
            holds.add(arm)
        elif name == 'open':
            holds.discard(arm)
        # An airborne receiver has no valid target pixels in the pickup frame.
        # Do not exempt other observed surfaces at the handoff point.
        if geometry and robot.world.payload is not None:
            guard = robot.guard(arm, pad_contacts=holds | ({arm} if carrying else set()))
        else:
            guard = robot.guard(arm, d if pads and not donor else None, expected)
        if isinstance(action, Grip):
            command = GripperRequest(arm=arm, action=action.action, opening_mm=action.opening_mm)
            error = robot.sweep(d, command, fingers, other, expected, guard, cancel, minimum,
                                unknown_load=bool(donor and expected is None))
            if error:
                return None, i, error
            if geometry and name == 'close' and not donor:
                detail = {}
                robot.world = robot.world.pickup(d, arm, expected, evidence=detail)
                load = robot.world.payload
                program.grasp['payload'] = dict(mode='tracked' if load else 'static',
                                                samples=load.tree.n if load else 0, **detail)
                if not load and action.require_tracked_payload:
                    reason = detail.get('reason', 'no_anchor')
                    program.obstruction = dict(part='payload', arm=arm, holding=False, reason=reason)
                    return None, i, reject(f'闭爪前未核实要求的负载表面（{reason}），本段未执行',
                                           'PAYLOAD_UNVERIFIED')
            elif geometry and name == 'open':
                robot.world = robot.world.release(d, arm, holds)
        elif action.type == 'assert_grasp':
            if strict and not carrying:
                return None, i, reject('此阶段没有预期夹持', 'GRASP_FAILED')
            command = None
        else:
            leg = action.pre if isinstance(action, Approach) else action
            arc = isinstance(leg, Arc)
            if name in END_STAGES:
                world = getattr(robot, 'world', None)
                if name == 'standby' and world is None:
                    world = ObservedWorld.from_views(views)
                routes = exit_paths(d, arm, name, home, world)
                arc = True
            elif surface is not None:
                world = getattr(robot, 'world', None) or ObservedWorld.from_views(views)
                try:
                    points, guard, contact = stroke(d, arm, action, world)
                except perception.VisionError as exc:
                    return None, i, reject(str(exc), exc.code)
            elif arc:
                points = trajectory_planner.arc_waypoints(pose(d, arm)[0], leg.target_xyz_mm,
                                                          leg.target_rpy_deg, leg.clearance_mm)
            elif isinstance(leg, Spline):
                points = leg.waypoints
            else:
                points = [Waypoint(xyz_mm=leg.target_xyz_mm, rpy_deg=leg.target_rpy_deg)]
            if isinstance(action, Approach):
                opening = action.opening_mm
                points.append(Waypoint(xyz_mm=action.target.target_xyz_mm, rpy_deg=action.target.target_rpy_deg))
            if name not in END_STAGES:
                routes = (points,)
            fk_policy = robot.path_policy(arm, policy)
            command = None
            for route in routes:
                # A rejected candidate must not become the next attempt's start.
                work = copy(d) if name in END_STAGES else d
                command = trajectory_planner.plan(
                    work, arm, route, home, fk_policy, cancel,
                    arc=arc, opening_mm=opening, cruise=tidy or protect, guard=guard,
                    duration_s=getattr(leg, 'duration_s', None), max_speed_mps=getattr(leg, 'max_speed_mps', .25))
                if command.report.ok:
                    break
            if command is None:
                return None, i, reject('无可用待机位置', 'WORKSPACE_LIMIT')
            if not command.report.ok:
                return None, i, command.report
            duration += command.report.duration_s
            if duration > 110:
                return None, i, reject('整组运动超过 110 s，请拆分任务', 'TRAJECTORY_LIMIT')
            if trace_leg is not None:
                trace_leg(i, arm, start, command)
            # The planner's final FK query is a spline midpoint, not its endpoint.
            d.qpos[joints] = command.controls[-1, :6]
            if opening is not None:
                d.qpos[fingers] = command.controls[-1, 6:]
            mj.mj_fwdPosition(m, d)
        prepared.append(Stage(arm, name, start, command, policy, expected, minimum,
                              donor, protect, contact, receiver))
        if evidence is not None:
            evidence.save(i, d, holds, program, duration, prepared[-1], robot.world)
    if geometry and prepared:
        prepared[-1].payload = robot.world.payload
        # A sensor-only assertion (or moving the empty arm) can succeed
        # during occlusion. Don't discard the stationary holder's reference:
        # the next frame must still match it before transport is permitted.
        if robot.world.payload is None and robot.anchor and robot.anchor.arm in holds:
            prepared[-1].payload = robot.anchor
    return prepared, None, None


def _holding(robot: GripperFeedback, arm):
    return robot.read_jaw(arm).supports()


def _recheck_exit(robot, prepared, actions, released, capture, cancel, result):
    """A fresh observation may veto, never replace, the approved suffix."""
    if cancel.is_set():
        raise InterruptedError
    stage, arm, index = 'release_refresh', prepared[released].arm, released
    try:
        scene = Kinematics(robot, capture())
        data = scene.initial
        if not np.isfinite(data.qpos).all():
            raise perception.VisionError('释放后关节反馈无效', 'SENSOR_ERROR')
        for index in range(released+1, len(prepared)):
            if cancel.is_set():
                raise InterruptedError
            item = prepared[index]
            arm, stage, plan = item.arm, item.name, item.command
            joints = arm_slice(data.model, arm)
            guard = scene.guard(arm)
            if item.contact is not None:
                _, guard, _ = stroke(data, arm, actions[index], scene.world)
            if isinstance(plan, GripperRequest):
                other = 'right' if arm == 'left' else 'left'
                fingers = slice(joints.stop, joints.stop+2)
                error = scene.sweep(data, plan, fingers, other, None, guard, cancel)
            elif isinstance(plan, trajectory_planner.Plan):
                error = guard(data)
                for q in plan.guard_samples:
                    if error:
                        break
                    if cancel.is_set():
                        raise InterruptedError
                    data.qpos[joints] = q
                    mj.mj_fwdPosition(data.model, data)
                    error = guard(data)
            else:
                continue
            if error:
                return _failure(result, error, index, phase='execution', stage=stage, arm=arm)
    except InterruptedError:
        return _failure(result, reject('释放后复查已中断', 'ESTOP_ACTIVE'), index,
                        phase='execution', stage=stage, arm=arm)
    except (perception.VisionError, OSError) as exc:
        error = reject('已松爪，释放后复查失败：'+(str(exc) or '深度采集超时'), getattr(exc, 'code', 'SENSOR_ERROR'))
        return _failure(result, error, index, phase='execution', stage=stage, arm=arm)


def _execute(robot, live, prepared, cancel, result, *, on_step=None, on_release=None, guarded=None):
    # Do not silently reinterpret a missing donor as an empty start after planning.
    observed = {arm: Hold(arm, reading.opening_mm) for arm in ('left', 'right')
                if (reading := robot.read_jaw(arm)).supports()}
    if guarded is None:
        guarded = observed
    elif guarded.keys() != observed.keys():
        return _failure(result, reject('预检后夹持状态变化', 'GRASP_LOST'), 0, phase='execution',
                        stage=prepared[0].name, arm=prepared[0].arm)
    previous = None
    offset = len(result.steps)
    for i, item in enumerate(prepared):
        arm, stage, start, command = item.arm, item.name, item.start, item.command
        if cancel.is_set():
            raise InterruptedError
        robot.skill_progress = SkillProgress(arm=arm, stage=stage, index=i, count=len(prepared))
        t = perf_counter()
        timing = dict(arm=arm, stage=stage, gap_ms=round((t-previous)*1000, 3) if previous else 0.)
        required = tuple(h for side, h in guarded.items() if side != arm or stage != 'open')
        if any(not h.valid(robot.read_jaw(h.arm)) for h in guarded.values()):
            return _failure(result, reject('搬运前夹持接触丢失或开度越界', 'GRASP_LOST'), offset+i,
                            phase='execution', stage=stage, arm=arm)
        if ((item.receive_from and (item.receive_from not in guarded or arm in guarded)) or
                (item.release_to and (item.release_to not in guarded or arm not in guarded))):
            return _failure(result, reject('交接前提未满足', 'GRASP_FAILED'), offset+i,
                            phase='execution', stage=stage, arm=arm)
        final_release = stage == 'open' and arm in guarded and len(guarded) == 1
        if final_release:
            other = robot.read_jaw('left' if arm == 'right' else 'right')
            if not other.valid or other.touching or other.bilateral is not False:
                return _failure(result, reject('另一臂接触未确认，禁止松爪', 'GRASP_FAILED'), offset+i,
                                phase='execution', stage=stage, arm=arm)
        if stage == 'open' and arm in guarded and len(guarded) == 2:
            partner = next(side for side in guarded if side != arm)
            if robot.confirm_transfer(arm, partner) is not True:
                return _failure(result, reject('释放前同物夹持证据失效，保持双臂夹持', 'GRASP_FAILED'),
                                offset+i, phase='execution', stage=stage, arm=arm)
        if stage in END_STAGES or item.contact is not None:
            jaws = [robot.read_jaw(a) for a in ('left', 'right')]
            if guarded or any(not j.valid or j.touching or j.bilateral is not False for j in jaws):
                return _failure(result, reject('未确认双爪已释放，停止空载运动', 'RELEASE_FAILED'), offset+i,
                                phase='execution', stage=stage, arm=arm)
        policy = item.allowed
        if policy is None and item.protect:
            policy = robot.live_policy(arm, arm in guarded or stage == 'close' or item.contact is not None,
                                       any(side != arm for side in guarded))
        if command is None:
            status = ActionResult() if _holding(robot, arm) else reject('未确认双指夹持', 'GRASP_FAILED')
        elif isinstance(command, GripperRequest):
            require_load = stage == 'close' and item.protect
            feedback = {} if require_load else None
            if feedback is not None and item.expected_width is not None:
                feedback['expected_mm'] = round(float(item.expected_width), 3)
            status = robot.gripper(command, cancel, allowed=policy, require_load=require_load,
                                   minimum_mm=item.min_opening, feedback=feedback, required_holds=required,
                                   prechecked=item.protect)
            if feedback:
                timing['contact'] = feedback
            reading = robot.read_jaw(arm)
            timing['jaw_mm'] = round(reading.opening_mm, 2)
            if status.ok and command.action == 'close':
                hold = Hold(arm, reading.opening_mm, item.min_opening)
                if item.min_opening is not None:
                    timing['min_opening_mm'] = item.min_opening
                if hold.valid(reading):
                    guarded[arm] = hold
                elif require_load:
                    status = reject('双指接触或夹持开度不符合要求，停止搬运', 'GRASP_FAILED')
            elif status.ok:
                guarded.pop(arm, None)
            if status.ok and item.receive_from:
                timing['same_load'] = robot.confirm_transfer(item.receive_from, arm)
                if timing['same_load'] is not True:
                    status = reject('未确认两臂夹住同一物体，禁止释放', 'GRASP_FAILED')
            if status.ok and command.action == 'open' and _holding(robot, arm):
                status = reject('张爪后仍有夹持接触', 'RELEASE_FAILED')
        elif np.max(abs(robot.joint_angles(arm)-start)) > .01:
            status = reject('实际关节与预检起点偏离，请重新观察', 'TRACKING_ERROR')
        else:
            touch = TouchGate(item.contact) if item.contact else None
            options = {'touch': touch} if touch else {}
            status = robot.submit_plan(command, arm, cancel, live, require_grasp=arm in guarded, allowed=policy,
                                       required_holds=required, **options)
            if touch:
                timing['contact'] = dict(samples=touch.samples, peak_normal_n=round(touch.peak_n, 3),
                                         released=touch.samples >= 2 and not touch.touching,
                                         force_limit_n=touch.limits.force_limit_n)
        previous = perf_counter()
        result.steps.append(dict(**timing, code=status.code, elapsed_ms=round((previous-t)*1000, 2)))
        if not status.ok:
            return _failure(result, status, offset+i, phase='execution', stage=stage, arm=arm)
        if final_release and on_release:
            reading = robot.read_jaw(arm)
            if not reading.valid or reading.touching or reading.bilateral is not False:
                return _failure(result, reject('未确认负载已释放', 'RELEASE_FAILED'), offset+i,
                                phase='execution', stage=stage, arm=arm)
            started = perf_counter()
            on_release(i)
            result.steps[-1]['release_check'] = dict(ok=result.ok, elapsed_ms=round((perf_counter()-started)*1000, 2))
            if not result.ok:
                return result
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


def _compile(robot, initial, plan, cancel, views, result, *, evidence=None, trace=None, candidate=0):
    plan = expand(plan)
    arms = [a.arm or plan.arm for a in plan.actions]
    result.selected_arm = arms[0] if len(set(arms)) == 1 else None
    if result.preflight == 'physics':
        from .serial_program import prepare_serial
        prepared, index, error = prepare_serial(robot, initial, arms, plan.actions, cancel, result, views,
                                                evidence=evidence)
    else:
        prepared, index, error = _prepare(robot, initial, plan.arm, plan.actions, cancel, program=result,
                                          views=views, evidence=evidence,
                                          trace_leg=trace.bind(plan, candidate) if trace is not None else None)
    if error:
        action = plan.actions[index]
        _failure(result, error, index, stage=getattr(action, 'action', action.type), arm=arms[index])
    return prepared


def _compare(robot, req, cancel, views, refresh, result, trace=None):
    from .program_comparison import GeometryEvidence, program_key, similar_pickup
    result.preflight = req.preflight
    physics = req.preflight == 'physics'
    if physics:
        from .serial_program import PhysicsBatch
        diagnostic = PhysicsBatch(robot, req.frame_id)
        initial, context = diagnostic.initial, robot
    else:
        context = Kinematics(robot, views, trace=trace)
        initial, cache = context.initial, {}
    rows, seen = [], {}
    for index, plan in enumerate(req.programs):
        if cancel.is_set():
            raise InterruptedError
        robot.skill_progress = SkillProgress(arm=plan.actions[0].arm or plan.arm, stage='planning',
                                             index=index, count=len(req.programs))
        key = program_key(expand(plan))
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

        # Validate only the submitted path. Alternative poses, routes and arm
        # ordering must arrive as explicit candidates from the caller.
        verdict = ProgramResult(preflight=req.preflight)
        prefix = tuple((plan.pickup_arm, part) for part in key)
        evidence = diagnostic.evidence(prefix) if physics else GeometryEvidence(cache, prefix)
        _compile(context, initial, plan, cancel, local, verdict, evidence=evidence,
                 trace=trace, candidate=index)
        row = verdict.model_dump(exclude_none=True, exclude={'steps', 'planning_ms'})
        if not physics:
            row.update(evidence.metrics)
            checks = []
            for action in plan.actions:
                if getattr(action, 'action', None) == 'close':
                    checks.append('transfer' if action.receive_from else 'grasp')
                elif getattr(action, 'release_to', None):
                    checks.append('release_to')
                elif hasattr(action, 'surface_xyz_mm'):
                    checks.append('contact')
            row['runtime_checks'] = checks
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
    if physics:
        diagnostic.finish()
    result.evaluations = rows
    return result


def run(robot, req, cancel, views, *, preview, refresh, scan=None, release_views=None, trace=None):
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
            return _compare(robot, req, cancel, views, refresh, result, trace)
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
        result.preflight = 'geometry'
        live = None if preview else robot.motion_token()
        context = Kinematics(robot, views, trace=trace)
        initial = context.initial
        prepared = _compile(context, initial, req, cancel, views, result, trace=trace)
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

        def after_release(index):
            _recheck_exit(robot, prepared, expand(req).actions, index, release_views or robot.planning_views,
                          cancel, result)

        guarded = context.holds.copy()
        _execute(robot, live, prepared, cancel, result, on_release=after_release, guarded=guarded)
        if not result.ok:
            return result
        if cancel.is_set():
            raise InterruptedError
        result.arm_finish = measured_finish(robot, context, result.steps)
        for arm, feedback in result.arm_finish.items():
            if feedback['status'] == 'unverified':
                return _failure(result, reject('缺少有效的末端位姿反馈，无法确认终态', 'SENSOR_ERROR'),
                                phase='execution', stage='verify_finish', arm=arm)
            if feedback['status'] == 'home_mismatch':
                error = reject(f'{arm} 末端实测位姿未回到 Home', 'TRACKING_ERROR',
                               pos_err_mm=feedback['home_pos_err_mm'], rot_err_deg=feedback['home_rot_err_deg'])
                return _failure(result, error, phase='execution', stage='verify_finish', arm=arm)
        result.grip_state = robot.finish_segment(live, guarded, prepared[-1].payload)
        if result.grip_state is None:
            return _failure(result, reject('阶段结束时夹持证据已变化', 'GRASP_LOST'),
                            phase='execution', stage='verify_grip')
        return result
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
