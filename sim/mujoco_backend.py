"""Real-time MuJoCo driver. Only the physics thread advances the live scene."""
from copy import copy, deepcopy
from collections import OrderedDict
from dataclasses import dataclass, field
from threading import Event, Lock, Thread
from typing import TYPE_CHECKING
from uuid import uuid4
from time import monotonic, perf_counter, sleep

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from shared.feedback import CONTACT_N, Hold, JawReading
from shared.guarded_contact import TouchGate
from shared.schemas import (CAMERAS, ActionResult, ArcRequest, ArmState, Camera, CheckRequest,
                            GripperRequest, PixelRequest, RobotBackend, RobotState, Scene,
                            StepRequest, TrajectoryProgress, TrajectoryRequest)
from . import perception, trajectory_planner
from .camera_renderer import CameraRenderer, arm_depth_options, camera_views
from .jaw_feedback import JawFeedback
from .ik_solver import ArmIK, arm_slice, pose, within_tolerance
from .safety import (LABEL, MIN_GAP_SQ, arm_geoms, contact_error, contact_policy, finger_depth,
                     reject, separation_error, unsafe, workspace)
from .scene_builder import ARMS, load_scene, scene_variant
from .task_state import make_monitor, task_state

if TYPE_CHECKING:
    from .kinematics import ObservedWorld


@dataclass(frozen=True)
class _Approach:
    arm: str
    local: 'ObservedWorld'
    generation: object


def _arm_state(data, arm):
    xyz, rot = pose(data, arm)
    width = data.joint(arm+'_gripper_joint1').qpos[0] - data.joint(arm+'_gripper_joint2').qpos[0]
    return ArmState(xyz_mm=xyz*1000, rpy_deg=rot.as_euler('xyz', degrees=True),
                    jaw_mm=np.clip(width*1000, 0, 100))


def _stopped():
    return reject('Motion cancelled', 'ESTOP_ACTIVE')


@dataclass
class _Motion:
    joints: slice
    controls: np.ndarray
    cancel: Event
    arm: str
    goal: tuple[np.ndarray, Rotation, bool] | None
    clamped: bool
    trajectory: bool = False
    require_grasp: bool = False
    allowed: np.ndarray | None = None
    closure: JawFeedback | None = None
    touch: TouchGate | None = None
    contact_body: int | None = None
    required_holds: tuple = ()
    load_interlocks: tuple = ()
    missed_contacts: int = 0
    index: int = 0
    done: Event = field(default_factory=Event)
    result: ActionResult | None = None


class MuJoCoBimanualBackend(RobotBackend):
    # Private diagnostic rollouts never publish scores.
    _station = None
    _approach = None

    def __init__(self):
        self.model = None
        self._models = OrderedDict()
        self._arm_views = {}
        self._renderer = None
        self._lock = Lock()
        self._stop = Event()
        self._motion = None
        self._fault = None
        self.skill_progress = None
        self.reset('single_pick_place')
        self._thread = Thread(target=self._run, name='piper-physics', daemon=True)
        self._thread.start()

    def _snapshot(self):
        with self._lock:
            d, scene = copy(self._live), self.scene
        # mj_step integrates after computing contacts and Cartesian poses.
        # Synchronize those with qpos on the copy, outside the physics lock.
        mj.mj_fwdPosition(d.model, d)
        return d, scene

    @property
    def data(self):
        """Independent snapshot for planning, rendering and diagnostics."""
        return self._snapshot()[0]

    def _cache_model(self, variant, model):
        # The options refer to render groups assigned on this exact model.
        self._arm_views[variant] = arm_depth_options(model)
        self._models[variant] = model
        # Keep a small hot set rather than accumulating every scanned mesh
        # and every room texture after a tour of the entire catalogue.
        if len(self._models) > 4:
            evicted, _ = self._models.popitem(last=False)
            del self._arm_views[evicted]

    def reset(self, scene: Scene) -> ActionResult:
        # Compile off-lock. The old scene keeps running until the complete new
        # model, controller and contact map can be swapped in together.
        variant = scene_variant(scene)
        if variant not in self._models:
            self._cache_model(variant, load_scene(scene))
        self._models.move_to_end(variant)
        m = self._models[variant]
        d = mj.MjData(m)
        mj.mj_resetDataKeyframe(m, d, m.key(scene).id)
        mj.mj_forward(m, d)
        changed = self.model is not m
        if changed:
            solvers = {arm: ArmIK(m, arm, d.qpos) for arm in ARMS}
            policy = contact_policy(m)
            from .legacy_contact import legacy_capabilities
            legacy = legacy_capabilities(m, policy.targets - policy.payloads)
        station = make_monitor(scene, m)
        with self._lock:
            if self._motion is not None:
                self._finish(_stopped())
            if changed:
                self.model, self._ik, self._allowed = m, solvers, policy.allowed
                self._pads, self._targets = policy.pads, policy.targets
                self._payloads = policy.payloads
                self.contact_capabilities = legacy | {'move_guarded'}
            self._live, self.scene = d, scene
            self._station = station
            self._generation = object()
            self._carry = None
            self._approach = None
            self._carry_misses = 0
            self._arm_options = self._arm_views.get(variant, {})
            self._frame = None
            self._comparison_cache = None
            for solver in self._ik.values():
                solver.posture.set_target(d.qpos)
                solver.recent = {}
        return ActionResult()

    def state(self) -> RobotState:
        with self._lock:
            d, scene, skill = copy(self._live), self.scene, self.skill_progress
            score = (self._station.progress, self._station.success,
                     getattr(self._station, 'checks', {})) if self._station else None
            motion = self._motion
            progress = None
            if motion and motion.trajectory:
                progress = TrajectoryProgress(arm=motion.arm, progress=min(1., motion.index/len(motion.controls)),
                                              duration_s=len(motion.controls)*self.model.opt.timestep)
        mj.mj_fwdPosition(d.model, d)
        return RobotState(scene=scene, skill=skill, trajectory=progress, **task_state(d, scene, score),
                          camera_views=camera_views(d), **{a: _arm_state(d, a) for a in ARMS})

    @staticmethod
    def new_control_trace():
        from .control_trace import ControlTrace
        return ControlTrace()

    def telemetry(self):
        """Simultaneous arm feedback only. No scorecard or movable body metadata."""
        return self.timed_telemetry()[1]

    def timed_telemetry(self):
        """Recorder clock and both arms from the same physical instant, before FK."""
        with self._lock:
            captured = monotonic()
            d, skill = copy(self._live), self.skill_progress
            readings = {a: self._jaw_reading(self._live, a) for a in ARMS}
            moving = self._motion
            stage = {}
            if skill:
                stage.update(stage=skill.stage, arm=skill.arm, step=skill.index)
            elif moving and moving.trajectory:
                stage.update(stage='trajectory', arm=moving.arm,
                             progress=min(1., moving.index/len(moving.controls)))
        mj.mj_fwdPosition(d.model, d)
        for a, jaw in readings.items():
            state = _arm_state(d, a).model_dump()
            if jaw.valid:
                state.update(pad_normal_n=jaw.pad_normal_n, bilateral=jaw.bilateral)
            stage[a] = state
        return captured, stage

    def check_reachability(self, arm, waypoints, *, cancel=None, views=None, trace=None):
        req = CheckRequest(arm=arm, waypoints=waypoints)
        return self._plan(req, cancel or Event(), views=views, check=True, trace=trace)

    def move_trajectory(self, arm, waypoints, duration_s=None, max_speed_mps=.25, *, cancel=None, views=None, trace=None):
        req = TrajectoryRequest(arm=arm, waypoints=waypoints, duration_s=duration_s,
                                max_speed_mps=max_speed_mps)
        return self._plan(req, cancel or Event(), views=views, trace=trace)

    def move_arc(self, arm, target_xyz_mm, target_rpy_deg=None, clearance_mm=80., duration_s=None, *,
                 cancel=None, views=None, trace=None):
        req = ArcRequest(arm=arm, target_xyz_mm=target_xyz_mm, target_rpy_deg=target_rpy_deg,
                         clearance_mm=clearance_mm, duration_s=duration_s)
        return self._plan(req, cancel or Event(), views=views, trace=trace)

    def _plan(self, req, cancel, *, views, check=False, trace=None):
        from .kinematics import Kinematics
        with self._lock:
            if self._motion is not None:
                return reject('Robot is busy', 'BUSY')
            live = self._generation
        if cancel.is_set():
            return _stopped()
        try:
            # HTTP supplies GL-worker captures. Standalone callers own their GL context.
            context = Kinematics(self, self.planning_views() if views is None else views, trace=trace)
        except perception.VisionError as exc:
            return reject(str(exc), exc.code)
        if len(context.loaded) == 2:
            return reject('共同夹持期间禁止拖动另一臂', 'BUSY')
        data = context.initial
        guard = context.guard(req.arm, data if req.arm in context.loaded else None, pad_contacts=context.loaded)
        arc = isinstance(req, ArcRequest)
        points = (trajectory_planner.arc_waypoints(pose(data, req.arm)[0], req.target_xyz_mm,
                                                   req.target_rpy_deg, req.clearance_mm)
                  if arc else req.waypoints)
        if trace is not None:
            start = data.qpos[arm_slice(data.model, req.arm)].copy()
        try:
            plan = trajectory_planner.plan(data, req.arm, points, context.home, context.allowed, cancel,
                                           arc=arc, guard=guard,
                                           duration_s=getattr(req, 'duration_s', None),
                                           max_speed_mps=getattr(req, 'max_speed_mps', .25))
        except InterruptedError:
            return _stopped()
        if trace is not None and plan.report.ok:
            trace.direct(req.arm, start, plan)
        if check or not plan.report.ok:
            return plan.report
        outcome = self.submit_plan(plan, req.arm, cancel, live, required_holds=tuple(context.holds.values()),
                                   allowed=self.live_policy(req.arm, req.arm in context.loaded,
                                                            bool(context.loaded - {req.arm})))
        if not outcome.ok or cancel.is_set():
            return _stopped() if cancel.is_set() else outcome
        if context.holds:
            # Keep the measured width and local optical anchor across direct
            # moves too. A free-arm move cannot erase the stationary grasp.
            payload = context.world.payload or context.anchor
            if self.finish_segment(live, context.holds, payload) is None:
                return reject('移动结束后无法确认夹持', 'GRASP_LOST')
        else:
            from .kinematics import measured_fk
            actual = measured_fk(self.sample_joints().positions)
            local = context.world.local_reference(actual.site(req.arm+'_tcp').xpos)
            with self._lock:
                if live is self._generation and self._motion is None and not cancel.is_set():
                    self._approach = _Approach(req.arm, local, live)
        return outcome

    def submit_plan(self, plan, arm, cancel, live, require_grasp=False, *, allowed=None, required_holds=(), touch=None):
        joints = arm_slice(self.model, arm)
        if plan.controls.shape[1] == 8:  # synchronized arm + both fingers
            joints = slice(joints.start, joints.stop+2)
        motion = _Motion(joints, plan.controls, cancel, arm, plan.goal,
                         clamped=False, trajectory=True, require_grasp=require_grasp, allowed=allowed,
                         required_holds=required_holds, touch=touch)
        if live is getattr(self, '_generation', None):
            with self._lock:
                if live is not self._generation:
                    return reject('控制代次已改变', 'BUSY')
                live = self._live
        result = self._submit(motion, plan.report.duration_s, expected=live)
        return plan.report if result.ok else result

    def step(self, req: StepRequest, cancel: Event) -> ActionResult:
        if cancel.is_set():
            return _stopped()
        translation = req.mode == 'translate'
        m, arm = self.model, req.arm
        index = 'xyz'.index(req.axis)
        if abs(req.delta) > (100 if translation else 15):
            limit = '100mm' if translation else '15°'
            return reject(f'{LABEL[arm]} {req.axis.upper()} 单步超出 {limit}', 'STEP_LIMIT')
        d = self.data
        xyz, rot = pose(d, arm)
        other = d.site('right_tcp' if arm == 'left' else 'left_tcp').xpos
        warning = None
        if translation:
            delta, warning = workspace(arm, xyz, index, req.delta/1000, finger_depth(m, d, arm, rot))
            if warning and not warning.ok:
                return warning
        else:
            delta = np.deg2rad(req.delta)
        vector = np.eye(3)[index] * delta
        joints = arm_slice(m, arm)
        path = [d.qpos[joints].copy()]
        # Warm-start each <=10 mm / 2 degree knot from the previous solution.
        count = max(1, int(np.ceil(abs(delta) / (.010 if translation else np.deg2rad(2)))))
        for knot in range(1, count+1):
            t = knot/count
            if cancel.is_set():
                return _stopped()
            p = xyz + vector*t if translation else xyz
            r = rot if translation else Rotation.from_rotvec(vector*t) * rot
            if error := unsafe(m, d, arm, p, r, other):
                return error
            try:
                result = self._ik[arm].solve(d, p, r, translate=translation, cancel=cancel, final=knot == count)
            except InterruptedError:
                return _stopped()
            if not result.ok:
                code = 'JOINT_LIMIT' if result.limit_joints else 'IK_UNREACHABLE'
                names = ', '.join(result.limit_joints) or '无'
                return reject(f'{LABEL[arm]} 子步 {knot}/{count}，位置误差 '
                              f'{result.pos_err_mm:.2f}mm，姿态误差 {result.rot_err_deg:.2f}°，触限 {names}',
                              code, pos_err_mm=result.pos_err_mm, rot_err_deg=result.rot_err_deg,
                              limit_joints=result.limit_joints)
            # The relaxed pose, including its finger envelope, must be safe too.
            if error := unsafe(m, d, arm, d.site(arm+'_tcp').xpos, None, other):
                return error
            # FK preflight rejects known obstacles before a motor starts.
            if error := self._contact_error(d):
                return error
            path.append(result.q)
        outcome = self._execute(arm, joints, np.array(path), cancel, goal=(p, r, translation),
                                clamped=warning is not None)
        return warning if outcome.ok and warning else outcome

    def gripper(self, req: GripperRequest, cancel: Event, *, allowed=None, require_load=True,
                minimum_mm=None, feedback=None, required_holds=(), prechecked=False) -> ActionResult:
        if cancel.is_set():
            return _stopped()
        actuator = self.model.actuator(req.arm+'_gripper_joint1').id
        fingers = slice(actuator, actuator+2)
        d = self.data
        start = d.qpos[fingers].copy()
        closing = req.action == 'close'
        gap = (minimum_mm or 0.) if closing else req.target_mm
        target = np.array([gap, -gap])/2000
        if closing and (start[0]-start[1])*1000 <= gap and require_load:
            return reject('预张开度不足', 'GRIPPER_CLEARANCE')
        if closing and allowed is None:
            allowed = self.program_contacts(req.arm, True)
        if error := self._contact_error(d, allowed):
            return error
        if not closing or not prechecked:
            other = 'right' if req.arm == 'left' else 'left'
            if error := self.sweep_jaws(d, req, start, target, fingers, other, allowed):
                return error
        # Program closes have already swept the robot-only geometry. Do not
        # predict contact by pushing through a frozen object in a scene copy.
        closure = JawFeedback(self.model, req.arm, gap, feedback, require_load=require_load) if closing else None
        with self._lock:
            reference = self._approach if closing and not prechecked else None
        result = self._execute(req.arm, fingers, np.array([start, target]), cancel, allowed=allowed,
                               closure=closure, required_holds=required_holds)
        if result.ok and reference and reference.arm == req.arm and not cancel.is_set():
            from .kinematics import measured_fk
            jaw = self.read_jaw(req.arm)
            if jaw.supports():
                actual = measured_fk(self.sample_joints().positions)
                payload = reference.local.pickup(actual, req.arm, jaw.opening_mm).payload
                # Registration against a NEW pair of depth images is still
                # mandatory in Kinematics before a load may move.
                self.finish_segment(reference.generation, {req.arm: Hold(req.arm, jaw.opening_mm)}, payload)
        return result

    def sweep_jaws(self, d, req, start, target, fingers, other, allowed=None):
        # Manual commands have no RGB-D compiler. Sweep the approach only;
        # once the pads meet a load, static FK cannot predict its response.
        closing = req.action == 'close'
        steps = max(10, int(np.ceil(max(abs(target-start))/.0005))) if closing else 10
        for q in np.linspace(start, target, steps+1)[1:]:
            d.qpos[fingers] = q
            mj.mj_fwdPosition(self.model, d)
            if error := self._contact_error(d, allowed):
                return error
            if error := unsafe(self.model, d, req.arm, d.site(req.arm+'_tcp').xpos,
                               None, d.site(other+'_tcp').xpos):
                return error
            if closing and self._grasp_contact(d, req.arm):
                break
        return None

    def _execute(self, arm, joints, path, cancel, goal=None, clamped=False, allowed=None, closure=None, required_holds=()):
        # The service serializes commands. This worker plans controls and sleeps;
        # the physics thread owns time and applies one setpoint per tick.
        speed = 5.8 if goal else (.16 if closure else .53)
        travel = abs(np.diff(path, axis=0)).max() * (len(path)-1)
        duration = max(.11, 1.875*travel/speed)
        if goal and goal[2]:
            # Limit peak speed when carrying a load. A tilted wrist needs a
            # slower transfer because the load rests on a smaller pad area.
            with self._lock:
                if self._grasp_contact(self._live, arm):
                    upright = goal[1].as_matrix()[2, 2] > .94
                    duration = max(duration, (.021 if upright else .032) * (len(path)-1))
        steps = int(np.ceil(duration / self.model.opt.timestep))
        u = np.arange(1, steps+1) / steps
        phase = u**3 * (10 - 15*u + 6*u*u) * (len(path)-1)
        knots = np.arange(len(path))
        controls = np.stack([np.interp(phase, knots, col) for col in path.T], axis=1)
        motion = _Motion(joints, controls, cancel, arm, goal, clamped, allowed=allowed, closure=closure,
                         required_holds=required_holds)
        return self._submit(motion, duration)

    def _submit(self, motion, duration, expected=None):
        with self._lock:
            if expected is not None and self._live is not expected:
                return reject('Scene changed during planning', 'BUSY')
            if self._fault:
                raise RuntimeError('Physics thread failed') from self._fault
            if self._stop.is_set() or motion.cancel.is_set():
                return _stopped()
            if self._motion is not None:
                return reject('Robot is busy', 'BUSY')
            motion.load_interlocks = tuple((h.arm, self._contact_body(self._live, h.arm)) for h in motion.required_holds)
            if any(body is None for _, body in motion.load_interlocks):
                return reject('仿真夹持联锁未通过', 'GRASP_LOST')
            self._motion = motion
        if not motion.done.wait(duration + 1.):
            with self._lock:
                if self._motion is motion:
                    self._finish(reject('伺服等待超时', 'TRACKING_ERROR'))
        return motion.result

    def _finish(self, result):
        motion = self._motion
        # Any dispatched motion ends the old prediction, including manual
        # controls and aborted programs. Only a verified segment can renew it.
        self._carry = None
        self._approach = None
        if not result.ok:
            # Brake at the measured position. Never undo elapsed time, restore
            # object coordinates, or release a grasp on the other actuators.
            self._live.ctrl[motion.joints] = self._live.qpos[motion.joints]
        self._motion = None
        motion.result = result
        motion.done.set()

    def live_policy(self, arm, pads, partner_loaded):
        other = 'right' if arm == 'left' else 'left'
        return self.program_contacts(arm, pads) & self.program_contacts(other, partner_loaded)

    def program_contacts(self, arm, allow_pads):
        """Unlike manual jog, a programmed approach must not push task objects."""
        mask = self._allowed.copy()
        moving = arm_geoms(self.model, arm)
        if allow_pads:
            moving[list(self._pads[arm])] = False
        objects = np.flatnonzero(np.isin(self.model.geom_bodyid, list(self._targets)))
        mask[np.ix_(moving, objects)] = mask[np.ix_(objects, moving)] = False
        return mask

    def _contact_error(self, d, policy=None):
        if d.ncon:
            pairs = d.contact.geom
            matrix = self._allowed if policy is None else policy
            allowed = matrix[pairs[:, 0], pairs[:, 1]]
            if not allowed.all():
                return contact_error(self.model, d, int(allowed.argmin()))
        return None

    def motion_token(self):
        # Opaque generation token. A reset swaps the generation under the lock.
        with self._lock:
            return self._generation

    def sample_joints(self):
        from .kinematics import JointSample
        with self._lock:
            n = self.model.nu
            return JointSample(self._live.qpos[:n].copy(), self.model.key(self.scene).qpos[:n].copy(), self._carry)

    def _grip_state(self, jaws):
        # Caller holds the driver lock. Do not use the FK-only render copy
        # for force measurements or expose simulator contact identities.
        def status(j):
            if not j.valid or j.bilateral is None:
                return 'unknown'
            if j.supports():
                return 'holding'
            return 'contact' if j.touching else 'empty'

        state = {a: status(j) for a, j in jaws.items()}
        state['same_load'] = False
        if all(state[a] == 'holding' for a in ARMS):
            held = self._contact_body(self._live, 'left')
            state['same_load'] = bool(held is not None and held == self._contact_body(self._live, 'right'))
        return state

    def finish_segment(self, generation, holds, payload):
        from .payload import Carry
        with self._lock:
            if generation is not self._generation or self._motion is not None:
                return None
            jaws = {a: self._jaw_reading(self._live, a) for a in ARMS}
            state = self._grip_state(jaws)
            if (set(holds) != {a for a in ARMS if jaws[a].supports()} or
                    any(not h.valid(jaws[a]) for a, h in holds.items()) or
                    (len(holds) == 2 and not state['same_load'])):
                return None
            self._carry = Carry(tuple(holds.values()), payload) if holds else None
            self._carry_misses = 0
            return state

    def joint_angles(self, arm):
        with self._lock:
            return self._live.qpos[arm_slice(self.model, arm)].copy()

    def _jaw_reading(self, d, arm):
        start = arm_slice(self.model, arm).stop
        opening = float((d.qpos[start]-d.qpos[start+1])*1000)
        pads = self._pads[arm]
        forces = dict.fromkeys(sorted(pads), 0.)
        wrench = np.empty(6)
        for i, pair in enumerate(d.contact.geom):
            for g in pair:
                if g in forces:
                    mj.mj_contactForce(self.model, d, i, wrench)
                    forces[g] += float(wrench[0])
        bilateral = min(forces.values()) > CONTACT_N and self._grasp_contact(d, arm)
        return JawReading(opening, bilateral, tuple(forces.values()))

    def read_jaw(self, arm):
        with self._lock:
            return self._jaw_reading(self._live, arm)

    def confirm_transfer(self, donor, receiver):
        # Extra simulator interlock. Hardware must supply independent evidence
        # (e.g. tracked load and force transfer) or refuse the release.
        with self._lock:
            held = self._contact_body(self._live, donor)
            return bool(held is not None and held == self._contact_body(self._live, receiver))

    def _grasp_contact(self, d, arm):
        return self._contact_body(d, arm) is not None

    def _contact_body(self, d, arm):
        # Both jaws must touch the same body, not necessarily the same hull.
        p, q = self._pads[arm]
        touching = {p: set(), q: set()}
        for pair in d.contact.geom:
            for pad, other in (pair, pair[::-1]):
                if pad in touching:
                    touching[pad].add(self.model.geom_bodyid[other])
        shared = self._payloads & touching[p] & touching[q]
        return next(iter(shared)) if len(shared) == 1 else None

    def _sample_contact(self, d, motion):
        """Simulator-specific surface interlock; only measured force reaches the policy."""
        limits = motion.touch.limits
        pads = self._pads[motion.arm]
        force = 0.
        wrench = np.empty(6)
        for i, (a, b) in enumerate(d.contact.geom):
            if a in pads:
                other = b
            elif b in pads:
                other = a
            else:
                continue
            body = int(d.model.geom_bodyid[other])
            if body not in self._targets:
                return reject('接触到非操作表面', 'OBSTACLE_COLLISION')
            if motion.contact_body is None:
                distance = np.linalg.norm(d.contact[i].pos*1000-limits.surface_mm)
                if not np.isfinite(distance) or distance > limits.radius_mm:
                    return reject('首次接触偏离观测区域', 'OBSTACLE_COLLISION')
                motion.contact_body = body
            elif motion.contact_body != body:
                return reject('接触到第二个物体', 'OBSTACLE_COLLISION')
            mj.mj_contactForce(d.model, d, i, wrench)
            force += abs(float(wrench[0]))
        code = motion.touch.update(force, d.model.opt.timestep)
        if code:
            message = ('指垫反馈无效' if code == 'SENSOR_ERROR' else
                       f'指垫法向力 {force:.2f} N 超过 {limits.force_limit_n:g} N，停止接触运动')
            return reject(message, code)

    def _tick(self):
        d, motion = self._live, self._motion
        if motion and motion.cancel.is_set():
            self._finish(_stopped())
            motion = None
        if motion:
            if motion.closure:
                motion.closure.drive(d, motion)
            elif motion.index < len(motion.controls):
                d.ctrl[motion.joints] = motion.controls[motion.index]
            motion.index += 1
        mj.mj_step(self.model, d)
        if self._station is not None:
            self._station.update(d)
        if motion is None:
            if self._carry:
                lost = any(not h.valid(self._jaw_reading(d, h.arm)) for h in self._carry.holds)
                self._carry_misses = self._carry_misses+1 if lost else 0
                if self._carry_misses >= 10:
                    self._carry = self._frame = self._comparison_cache = None
            return
        if motion.cancel.is_set():
            return self._finish(_stopped())
        diff = d.site('left_tcp').xpos - d.site('right_tcp').xpos
        if diff @ diff < MIN_GAP_SQ:
            return self._finish(separation_error(np.linalg.norm(diff)))
        if error := self._contact_error(d, motion.allowed):
            return self._finish(error)
        if motion.touch is not None:
            if error := self._sample_contact(d, motion):
                return self._finish(error)
        if motion.required_holds:
            lost = (any(not hold.valid(self._jaw_reading(d, hold.arm)) for hold in motion.required_holds)
                    or any(self._contact_body(d, side) != body for side, body in motion.load_interlocks))
            motion.missed_contacts = motion.missed_contacts+1 if lost else 0
            if motion.missed_contacts >= 10:
                return self._finish(reject('夹持接触丢失或开度越界', 'GRASP_LOST'))
        elif motion.require_grasp:
            # Allow isolated contact solver flicker; brake after 20 ms without a bilateral grasp.
            motion.missed_contacts = 0 if self._grasp_contact(d, motion.arm) else motion.missed_contacts+1
            if motion.missed_contacts >= 10:
                return self._finish(reject('搬运中失去双指接触', 'GRASP_LOST'))
        if motion.closure:
            return self._close_tick(d, motion)
        settled = (motion.index - len(motion.controls)) * self.model.opt.timestep
        if settled < (.10 if motion.clamped else .03):
            return
        joints = motion.joints
        speed = np.max(abs(d.qvel[joints]))
        delta = np.max(abs(d.qpos[joints] - d.ctrl[joints]))
        if motion.goal:
            ready = speed < .008 and (delta < .0001 or
                                      (motion.controls.shape[1] == 6 and self._grasp_contact(d, motion.arm)))
        else:
            closing = motion.controls[-1, 0] < motion.controls[0, 0]
            ready = ((speed < .0005 and delta < .000004) or
                     (closing and speed < .004 and self._grasp_contact(d, motion.arm)))
        if not ready and settled < .36:
            return
        mj.mj_forward(self.model, d)
        if error := self._contact_error(d, motion.allowed):
            return self._finish(error)
        for arm, other in (('left', 'right'), ('right', 'left')):
            if error := unsafe(self.model, d, arm, d.site(arm+'_tcp').xpos, None,
                               d.site(other+'_tcp').xpos):
                return self._finish(error)
        if motion.touch is not None:
            if code := motion.touch.outcome():
                message = '没有确认指垫接触' if code == 'CONTACT_MISSED' else '指垫仍未脱离'
                return self._finish(reject(message, code))
        if motion.goal:
            arm = motion.arm
            p, r, translation = motion.goal
            actual, rot = pose(d, arm)
            mm = np.linalg.norm(actual-p)*1000
            deg = np.rad2deg((r*rot.inv()).magnitude())
            if not within_tolerance(mm, deg, translation) or not ready:
                return self._finish(reject(f'{LABEL[arm]} 伺服跟踪误差 {mm:.2f}mm / {deg:.2f}°',
                                           'TRACKING_ERROR', pos_err_mm=mm, rot_err_deg=deg))
        elif not ready:
            return self._finish(reject('夹爪未在时限内到位', 'TRACKING_ERROR'))
        self._finish(ActionResult())

    def _close_tick(self, d, motion):
        closure = motion.closure
        reason = closure.update(d, motion, self._contact_body(d, motion.arm))
        if reason is None:
            return
        if reason == 'invalid_feedback':
            return self._finish(reject('夹爪反馈无效', 'SENSOR_ERROR'))
        # Legacy sequence has a separate assert_grasp barrier. Other closes require load.
        empty = reason == 'empty' and not closure.require_load
        if not empty and reason != 'stable_contact':
            message = {'empty': '夹爪已闭合，未夹到物体', 'one_sided': '单侧受阻或两指未夹住同一物体',
                       'minimum_reached': '达到指定最小开度，未夹稳', 'below_minimum': '开度低于指定下限',
                       'overload': '持续受力过大，停止夹紧', 'timeout': '闭爪超时',
                       'unconfirmed': '缺少独立夹持确认'}.get(reason, '未形成连续 20 ms 稳定双指接触')
            return self._finish(reject(message, 'GRASP_FAILED'))
        # mj_step computes contacts before integration. Verify the new pose
        # before admitting any subsequent arm motion, including donor release.
        mj.mj_forward(self.model, d)
        if error := self._contact_error(d, motion.allowed):
            return self._finish(error)
        for arm, other in (('left', 'right'), ('right', 'left')):
            if error := unsafe(self.model, d, arm, d.site(arm+'_tcp').xpos, None, d.site(other+'_tcp').xpos):
                return self._finish(error)
        body = self._contact_body(d, motion.arm)
        reading = closure.sample(d, body, motion.joints)
        if not empty and (body != motion.contact_body or not reading.supports(minimum_mm=closure.control.minimum_mm)):
            return self._finish(reject('闭爪结束时双指接触不稳定', 'GRASP_FAILED'))
        self._finish(ActionResult(message='夹爪已闭合，未夹到物体' if empty else 'OK'))

    def _run(self):
        dt = self.model.opt.timestep
        deadline = perf_counter()
        try:
            while not self._stop.is_set():
                deadline += dt
                delay = deadline - perf_counter()
                if delay > 0:
                    sleep(delay)
                elif delay < -.05:
                    # After system sleep/debugger stops, don't replay an unbounded backlog.
                    deadline = perf_counter()
                with self._lock:
                    if not self._stop.is_set():
                        self._tick()
        except Exception as error:
            with self._lock:
                self._fault = error
                if self._motion:
                    self._finish(reject('物理线程异常', 'TRACKING_ERROR'))
            raise

    def prepare_renderer(self):
        """Allocate GL resources on the owning worker; no exposure or frame token."""
        with self._lock:
            live = self._live
        self._graphics(live)

    def _graphics(self, snapshot):
        if self._renderer is not None and self._renderer.gl.model is not snapshot.model:
            self._renderer.close()
            self._renderer = None
        if self._renderer is None:
            self._renderer = CameraRenderer(snapshot.model)
        return self._renderer

    def observe(self, save_dir, overlay_grid=True):
        frame = self.capture_observation()
        return self.save_observation(frame, save_dir, overlay_grid)

    def capture_observation(self, cameras=CAMERAS):
        # All GL operations, including depth, share the stream worker. Retain
        # just one frozen camera snapshot for delayed pixel queries by ID.
        with self._lock:
            live = self._live
            data = copy(live)
            grip_state = self._grip_state({a: self._jaw_reading(live, a) for a in ARMS})
        mj.mj_fwdPosition(data.model, data)
        gl = self._graphics(data).gl
        images = {cam: perception.capture(gl, data, cam) for cam in cameras}
        frame_id = uuid4().hex
        with self._lock:
            if live is self._live:
                self._frame = (frame_id, data, images.get('head_overview'))
                self._comparison_cache = None
        return images, dict(frame_id=frame_id, time_s=data.time, grip_state=grip_state,
                            **{a: _arm_state(data, a).model_dump() for a in ARMS})

    @staticmethod
    def save_observation(frame, save_dir, overlay_grid, *, grid_camera=None):
        images, metadata = frame
        cameras = perception.save_images(save_dir, images, overlay_grid, grid_camera=grid_camera)
        return dict(**metadata, cameras=cameras)

    def inspection_depth(self, camera):
        """One synchronized depth channel and robot-only FK projection on the GL worker."""
        current = self.data
        gl = self._graphics(current).gl
        opt = self._arm_options.get('both')
        if opt is None:
            raise perception.VisionError('当前模型没有双臂深度掩码', 'SENSOR_ERROR')
        depth, params = perception.capture(gl, current, camera, depth=True)
        params['arm_depth_m'], _ = perception.capture(gl, current, camera, depth=True, scene_option=opt)
        return depth, params

    def planning_views(self):
        return self._depth_views(self.data)

    def _depth_views(self, current, *, holder=True):
        gl = self._graphics(current).gl
        views = [perception.capture(gl, current, camera, depth=True)
                 for camera in ('head_overview', 'table_side')]
        # Both arms are present in the kinematic model, not static obstacles.
        # Leave the per-pickup-arm masks below separate for optical grasp tests.
        opt = self._arm_options.get('both')
        if opt is not None:
            for (_, params), camera in zip(views, ('head_overview', 'table_side')):
                params['robot_depth_m'], _ = perception.capture(gl, current, camera, depth=True, scene_option=opt)
        # Passive, simultaneous verification of a previous grasp. No scan,
        # motion, exposure token or frozen sensor data from the pickup.
        # No unique holder while both grips are active: neither wrist may
        # take precedence. Keep the independent fixed pair and interlocks.
        with self._lock:
            carried = self._carry
        payload = carried.payload if holder and carried and len(carried.holds) == 1 else None
        if payload is not None and opt is not None:
            camera = payload.arm+'_wrist'
            depth, params = perception.capture(gl, current, camera, depth=True)
            params['robot_depth_m'], _ = perception.capture(gl, current, camera, depth=True, scene_option=opt)
            views[0][1]['holder_view'] = payload.arm, (depth, params)
        return views

    def verification_views(self, frame_id=None, reference=None):
        """Refresh both live depths and head colour, never reuse old live pixels.

        Registration alone needs neither arm masks nor new renders of the
        original photo. Do not feed these unmasked views back into planning.
        """
        if frame_id is not None:
            frame = self._frame
            if (not frame or frame[0] != frame_id or not reference or
                    frame[2] is not reference[3]):
                return None
        current = self.data
        gl = self._graphics(current).gl
        fresh = [perception.capture(gl, current, cam, depth=True) for cam in ('head_overview', 'table_side')]
        rgb = perception.capture(gl, current, 'head_overview')
        if frame_id is None:
            return [*fresh, rgb]  # post-placement verification
        return [*fresh, *reference[2:4], rgb, *reference[5:]]

    def skill_views(self, frame_id, *, program=False, moving_arm=None, moving_arms=()):
        # Run only on the GL worker. Compare frozen and fresh geometry in
        # the skill worker so a delayed command cannot use a moved target.
        frame = self._frame
        if frame_id is not None and (not frame or frame[0] != frame_id or frame[2] is None):
            return None
        current = self.data
        views = self._depth_views(current, holder=program)
        gl = self._graphics(current).gl
        if frame_id is None:
            views.append(perception.capture(gl, current, 'head_overview'))
        else:
            views.append(self._reference_depth(frame, 'head_overview'))
            views.extend((frame[2], perception.capture(gl, current, 'head_overview')))
            if len(frame) == 4:
                views[0][1]['wrist_points_mm'] = frame[3]
            if program:
                views.append(self._reference_depth(frame, 'table_side'))
                # All proposals use the same RGB-D exposure. Keep masks separate:
                # the stationary arm must remain an obstacle in each proposal.
                for arm in ((moving_arm,) if moving_arm else moving_arms):
                    opt = self._arm_options.get(arm)
                    if opt is None:
                        continue  # Keep the full depth image when a mask is unavailable.
                    for (_, params), camera in zip(views[:2], ('head_overview', 'table_side')):
                        if arm == 'both' and 'robot_depth_m' in params:
                            predicted = params['robot_depth_m']
                        else:
                            predicted, _ = perception.capture(gl, current, camera, depth=True, scene_option=opt)
                        if moving_arm:
                            params['arm_depth_m'] = predicted
                        else:
                            params.setdefault('arm_depth_by_side', {})[arm] = predicted
        return views

    def bind_inspection(self, frame_id, points):
        # Rotate the token while retaining the exact registered reference.
        # Any new photo, reset or successful program drops the extra samples.
        with self._lock:
            if not self._frame or self._frame[0] != frame_id:
                raise perception.VisionError('观察帧已替换', 'STALE_FRAME')
            uid = uuid4().hex
            self._frame = (uid, *self._frame[1:3], points)
            self._comparison_cache = None
            return uid

    def consume_frame(self, frame_id):
        with self._lock:
            if not self._frame or self._frame[0] != frame_id:
                return False
            self._frame = None
            self._comparison_cache = None
            return True

    def frame_current(self, frame_id):
        with self._lock:
            return self._frame is not None and self._frame[0] == frame_id

    def _reference_depth(self, frame, camera):
        """GL worker only: immutable old side of an RGB-D comparison.

        Same-frame measurements and programs share at most four depth images.
        Never supply a live view, arm mask or verification from this cache.
        """
        token, frozen = frame[:2]
        if getattr(self, '_depth_token', None) != token:
            self._depth_token, self._frozen_depth = token, {}
        if camera not in self._frozen_depth:
            depth, params = perception.capture(self._graphics(frozen).gl, frozen, camera, depth=True)
            depth.setflags(write=False)
            self._frozen_depth[camera] = depth, params
        depth, params = self._frozen_depth[camera]
        return depth, deepcopy(params)

    def capture_region_depth(self, req):
        frame = self._frame
        if not frame or frame[0] != req.frame_id:
            return None
        return self._reference_depth(frame, req.cam_id)

    def region(self, req, *, include_points):
        image = self.capture_region_depth(req)
        if image is None:
            return dict(code='STALE_FRAME')
        return perception.region(*image, req, include_points=include_points)

    def pixel_to_3d(self, cam_id, u, v, patch_radius=2, frame_id=None):
        req = PixelRequest(cam_id=cam_id, u=u, v=v, patch_radius=patch_radius, frame_id=frame_id)
        if frame_id is None:
            data = self.data
            image = perception.capture(self._graphics(data).gl, data, cam_id, depth=True)
        else:
            image = self.capture_region_depth(req)
            if image is None:
                return dict(valid=False, code='STALE_FRAME', xyz_mm=None, depth_m=None, height_above_table_mm=None)
        return perception.backproject(*image, u, v, patch_radius)

    def stream_image(self, camera):
        return self.timed_stream_image(camera, adaptive=False)[1]

    def timed_stream_image(self, camera, *, adaptive=True):
        # Keep a reference to this exact generation, even if reset happens
        # while the GL thread is preparing a frame. No solver buffers copied.
        with self._lock:
            captured = monotonic()
            live = self._live
            snapshot = live.time, live.qpos.copy(), live.mocap_pos.copy(), live.mocap_quat.copy()
        return captured, self._graphics(live).stream(snapshot, camera, adaptive=adaptive)

    encode_stream = staticmethod(CameraRenderer.encode)

    def render(self, camera: Camera) -> bytes:
        snapshot = self.data
        renderer = self._graphics(snapshot)
        # Streams paces and shares the latest JPEG. Never hold the physics lock
        # during GL rendering or JPEG encoding, even with four subscribers.
        return renderer.render(snapshot, camera)

    def close(self) -> None:
        self._stop.set()
        with self._lock:
            if self._motion:
                self._finish(_stopped())
        self._thread.join()
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
