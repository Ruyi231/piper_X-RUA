"""A passive, decimated view of geometry plans, independent of execution.

Only joint references for completed legs are copied. FK runs later on a private
robot-only model. This trace is not a safety check, a policy or a replay command.
"""
import logging

import mujoco as mj
import numpy as np

from .ik_solver import arm_slice
from .kinematics import robot_model
from .program_comparison import program_key

log = logging.getLogger(__name__)


class ControlTrace:
    def __init__(self):
        self.plans = {}
        self.legs = {}
        self.incomplete = False

    def bind(self, plan, index):
        """Share only exact, same-mask prefixes, like GeometryEvidence."""
        try:
            key = tuple((plan.pickup_arm, part) for part in program_key(plan))
            self.plans[index] = key
        except Exception:
            self.incomplete = True
            return None

        def sample(i, arm, start, command):
            self._append(key[:i+1], arm, start, command)

        return sample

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
