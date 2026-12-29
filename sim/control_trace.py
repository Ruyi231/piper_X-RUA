"""A passive, decimated view of geometry plans, independent of execution.

Only completed joint references and bounded samples of observed surface
partitions are copied. FK runs later on a private model. No control authority.
"""
from dataclasses import dataclass
import logging

import mujoco as mj
import numpy as np

from .ik_solver import arm_slice
from .kinematics import robot_model
from .payload import PICKUP_RADIUS, tcp_frame
from .program_comparison import program_key

log = logging.getLogger(__name__)


@dataclass(frozen=True)
class _ProgramTrace:
    trace: 'ControlTrace'
    key: tuple

    def leg(self, i, arm, start, command):
        self.trace._append(self.key[:i+1], arm, start, command)

    def pickup(self, i, arm, data, world):
        try:
            self.trace.pickups[self.key[:i+1]] = self.trace._pickup(arm, data, world)
        except Exception:
            self.trace.incomplete = True
            log.exception('Skipped pre-grasp RGB-D visualization')


def _sample(ids, count):
    if len(ids) > count:
        return ids[np.linspace(0, len(ids)-1, count, dtype=int)]
    return ids


class ControlTrace:
    def __init__(self):
        self.plans = {}
        self.legs = {}
        self.incomplete = False
        self.load_check = None
        self.pickups = {}

    def registration(self, arm, tcp, radius, tree, matched, *, wrist):
        """Snapshot fresh returns, not predicted geometry or old anchor points."""
        try:
            self.load_check = self._registration(arm, tcp, radius, tree, matched, wrist)
        except Exception:
            self.incomplete = True
            log.exception('Skipped RGB-D registration visualization')

    @staticmethod
    def _registration(arm, tcp, radius, tree, matched, wrist):
        local = np.asarray(tree.query_ball_point(tcp, radius), dtype=int)
        members = matched if matched is not None else np.empty(0, dtype=int)
        mask = np.zeros(tree.n, dtype=bool)
        mask[members] = True
        static = local[~mask[local]]
        # Never let a dense wrist image subsample away the only obstacle.
        # Bound the queued copy independently of frame and scene complexity.
        limit = min(len(members), max(6000, 12000-len(static)))

        report = dict(arm=arm, wrist=wrist, tcp_mm=(tcp*1000).round(2).tolist(),
                      radius_mm=round(radius*1000, 2), matched=matched is not None,
                      matched_points=len(members), static_points=len(static), shown_matched=limit)
        return report, np.vstack((tree.data[_sample(members, limit)], tree.data[_sample(static, 12000-limit)]))

    @staticmethod
    def _pickup(arm, data, world):
        """Only at the original close: undo the basis change, never predict transport."""
        origin, axes = tcp_frame(data, arm)
        load = world.payload
        static = np.asarray(world.tree.query_ball_point(origin, PICKUP_RADIUS), dtype=int)
        count = load.tree.n if load else 0
        # Four candidate prefixes together stay within 12k displayed points.
        limit = min(count, max(1500, 3000-len(static)))
        nearby = world.points[_sample(static, 3000-limit)]
        points = np.vstack((_sample(load.tree.data, limit) @ axes.T + origin, nearby)) if load else nearby
        return dict(arm=arm, tcp_mm=(origin*1000).round(2).tolist(), radius_mm=PICKUP_RADIUS*1000,
                    matched=load is not None, matched_points=count, static_points=len(static),
                    shown_matched=limit), points

    def pickup_masks(self):
        for prefix, (info, xyz) in self.pickups.items():
            size = len(prefix)
            shared = [i for i, key in self.plans.items() if key[:size] == prefix]
            yield dict(info, stage=size-1, candidates=shared), xyz

    def bind(self, plan, index):
        """Share only exact, same-mask prefixes, like GeometryEvidence."""
        try:
            key = tuple((plan.pickup_arm, part) for part in program_key(plan))
            self.plans[index] = key
        except Exception:
            self.incomplete = True
            return None

        return _ProgramTrace(self, key)

    def direct(self, arm, start, command):
        self.plans[0] = (arm,)
        self._append((arm,), arm, start, command)

    def _append(self, key, arm, start, command):
        try:
            q = command.controls
            samples = np.linspace(0, len(q)-1, min(33, len(q)), dtype=int)
            self.legs[key] = arm, np.vstack((start, q[samples, :6]))
        except Exception:
            self.incomplete = True
            log.exception('Could not sample a plan for visualization')

    def materialize(self):
        """Worker-only. Never re-solve a path or extrapolate past a failed leg."""
        if not self.legs:
            return {}
        model, _ = robot_model()
        d = mj.MjData(model)
        converted = {}
        for key, (arm, q) in self.legs.items():
            joints = arm_slice(model, arm)
            site = d.site(arm+'_tcp')
            points = []
            for row in q:
                d.qpos[joints] = row
                mj.mj_fwdPosition(model, d)
                points.append((site.xpos * 1000).round(2).tolist())
            converted[key] = arm, points
        result = {}
        for index, key in self.plans.items():
            routes = result[index] = {}
            for n in range(1, len(key)+1):
                if key[:n] in converted:
                    arm, segment = converted[key[:n]]
                    routes.setdefault(arm, []).extend(segment)
        return result
