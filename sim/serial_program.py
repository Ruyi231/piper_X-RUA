"""Serial, agent-authored arm changes. Predict contacts with private PD rollouts."""
from copy import copy
from dataclasses import dataclass, field
from threading import Lock

import mujoco as mj
import numpy as np

from shared.schemas import ProgramLine, ProgramResult
from .motion_program import _execute, _prepare
from .mujoco_backend import MuJoCoBimanualBackend
from .safety import reject
from .rollout_cache import PrefixCache


class _Rollout(MuJoCoBimanualBackend):
    """Share immutable model/filters only. No live thread, sensors or state writes."""

    def __init__(self, source, initial):
        self.model, self.scene = initial.model, source.scene
        self._allowed, self._targets, self._pads = source._allowed, source._targets, source._pads
        self._payloads, self.contact_capabilities = source._payloads, source.contact_capabilities
        self._live, self._lock, self._motion = copy(initial), Lock(), None
        # A fresh diagnostic may itself start mid-grasp. The FK snapshot
        # provides contact geometry but not the current pad force solution.
        mj.mj_forward(self.model, self._live)

    @property
    def home(self):
        return self.model.key(self.scene).qpos

    @staticmethod
    def guard(arm, source=None, width=None):
        return None

    def policy(self, arm, pads, protect):
        return self.program_contacts(arm, pads)

    def sweep(self, d, command, fingers, other, expected, guard, cancel, minimum=None, *, unknown_load=False):
        # The diagnostic steps one action at a time; only its PD loop can
        # determine where a movable load stops the fingers.
        if command.action == 'close':
            return None
        target = np.array([command.target_mm, -command.target_mm])/2000
        return self.sweep_jaws(d, command, d.qpos[fingers].copy(), target, fingers, other,
                               self.program_contacts(command.arm, command.action == 'open'))

    def path_policy(self, arm, policy):
        # A frozen load cannot follow the gripper in FK. Check it at every PD tick below.
        body = self._contact_body(self._live, arm)
        if body is not None:
            policy = policy.copy()
            load = np.flatnonzero(self.model.geom_bodyid == body)
            moving = [i for i, b in enumerate(self.model.geom_bodyid) if self.model.body(b).name.startswith(arm+'_')]
            policy[np.ix_(moving, load)] = policy[np.ix_(load, moving)] = True
        return policy

    def _submit(self, motion, duration, expected=None):
        self._motion = motion
        for _ in range(len(motion.controls)+501):
            if motion.cancel.is_set():
                raise InterruptedError
            self._tick()
            if motion.done.is_set():
                return motion.result
        return reject('离线伺服预演超时', 'TRACKING_ERROR')


@dataclass
class RolloutEvidence:
    """Only public servo feedback; never leak simulated poses or body IDs."""
    cache: PrefixCache | None = None
    key: tuple = ()
    reused: int = 0
    planned_receive: bool = False
    start_pose: tuple | None = None
    duration_s: float = 0.
    contacts: list[dict] = field(default_factory=list)

    def record(self, elapsed, predicted):
        self.duration_s = round(elapsed, 3)
        for step in predicted.steps:
            if step['stage'] == 'close':
                contact = dict(step.get('contact', {}), arm=step['arm'], jaw_mm=step['jaw_mm'],
                               stable=predicted.ok)
                if 'same_load' in step:
                    contact['same_load'] = step['same_load']
                self.contacts.append(contact)


class PhysicsBatch:
    """Only explicit simulator diagnostics may snapshot or persist physical state."""
    def __init__(self, robot, frame_id):
        self.robot, self.frame_id = robot, frame_id
        self.initial = robot.data
        cache, robot._comparison_cache = robot._comparison_cache, None
        self.cache = (cache if cache is not None and cache.matches(frame_id, self.initial)
                      else PrefixCache(frame_id, self.initial))

    def evidence(self, key):
        return RolloutEvidence(cache=self.cache, key=key)

    def finish(self):
        with self.robot._lock:
            if self.robot._frame and self.robot._frame[0] == self.frame_id:
                self.robot._comparison_cache = self.cache


def prepare_serial(robot, initial, arms, actions, cancel, result, views, *, evidence=None):
    sim = _Rollout(robot, initial)
    prepared = []
    holds = {a: body for a in ('left', 'right') if (body := sim._contact_body(initial, a)) is not None}
    # No executable controls are cached. Only comparison can skip the prefix;
    # preview and dispatch always compile from the latest full robot snapshot.
    cache = evidence.cache if evidence else None
    if cache is not None:
        restored = cache.restore(evidence.key, sim._live, result, evidence)
        if restored is not None:
            holds = restored
    for index, (arm, action) in enumerate(zip(arms, actions)):
        if cache is not None and index < evidence.reused:
            continue
        name = getattr(action, 'action', action.type)
        donor = getattr(action, 'receive_from', None)
        if donor and (donor not in holds or arm in holds):
            return None, index, reject('接手前必须有稳定的交出臂夹持和空接收臂', 'GRASP_FAILED')
        if len(holds) == 2 and len(set(holds.values())) == 1 and name not in ('open', 'assert_grasp'):
            return None, index, reject('共同夹持时先明确释放一臂，不可拖动另一臂', 'BUSY')
        # A payload in flight no longer occupies the photographed pixels. Only
        # an explicit receive can use the donor's physical contact as evidence.
        origin = sim.data
        if evidence is not None and isinstance(action, ProgramLine):
            from .ik_solver import pose
            tcp, rot = pose(origin, arm)
            other = 'right' if arm == 'left' else 'left'
            evidence.start_pose = (tcp*1000, rot, pose(origin, other)[0]*1000)
        steps, _, error = _prepare(sim, origin, arm, [action], cancel, protect=True, views=views,
                                   program=result, predicted_holds=holds)
        if error:
            return None, index, error
        step = steps[0]
        step.receive_from = donor
        # Keep the stationary arm's fingers and shanks protected as well.
        other = 'right' if arm == 'left' else 'left'
        step.allowed = step.allowed & sim.program_contacts(other, other in holds)
        predicted = _execute(sim, sim._live, steps, cancel, ProgramResult(selected_arm=arm))
        if evidence is not None:
            evidence.record(sim._live.time-initial.time, predicted)
        if not predicted.ok:
            return None, index, predicted
        if name == 'close':
            holds[arm] = sim._contact_body(sim._live, arm)
        elif name == 'open':
            holds.pop(arm, None)
        if sim._live.time-initial.time > 110:
            return None, index, reject('整组串行动作超过 110 s', 'TRAJECTORY_LIMIT')
        if cache is not None:
            cache.save(evidence.key[:index+1], sim._live, sim._live.time-initial.time, holds, result, evidence)
        prepared.append(step)
    return prepared, None, None
