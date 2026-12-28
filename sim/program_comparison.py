"""Private to a single comparison: no physical state, controls or cross-request reuse."""
from copy import deepcopy
from dataclasses import dataclass, field

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .ik_solver import arm_slice
from .kinematics import ObservedWorld


def program_key(plan):
    # Resolve arm inheritance before comparing otherwise identical JSON.
    return tuple(a.model_copy(update={'arm': a.arm or plan.arm}).model_dump_json() for a in plan.actions)


def similar_pickup(rows, grasp, arm):
    """Flag redundant starting poses, without banning different downstream routes."""
    if not grasp or not arm:
        return None
    for row in rows:
        prior = row.get('grasp')
        if not prior or row.get('pickup_arm') != arm:
            continue
        rotation = Rotation.from_euler('xyz', [prior['rpy_deg'], grasp['rpy_deg']], degrees=True)
        if (np.linalg.norm(np.subtract(prior['xyz_mm'], grasp['xyz_mm'])) <= 4 and
                (rotation[0].inv()*rotation[1]).magnitude() <= np.deg2rad(5) and
                abs(prior['width_mm']-grasp['width_mm']) <= 3):
            return row['index']
    return None


@dataclass(frozen=True)
class _Prefix:
    joints: np.ndarray
    predicted_holds: frozenset
    grasp: dict | None
    duration: float
    planned_receive: bool
    travel: float
    margin: float | None
    world: ObservedWorld


@dataclass
class GeometryEvidence:
    cache: dict
    key: tuple
    reused: int = 0
    planned_receive: bool = False
    start_pose: tuple | None = None
    duration_s: float = 0.
    contacts: list = field(default_factory=list)  # Deliberately empty; no contact forecasts.
    travel: float = 0.
    margin: float | None = None
    world: ObservedWorld | None = None

    @property
    def metrics(self):
        return dict(joint_travel_rad=round(self.travel, 4),
                    min_joint_margin_deg=None if self.margin is None else round(self.margin, 3))

    def restore(self, d, holds, result):
        for size in range(len(self.key), 0, -1):
            hit = self.cache.get(self.key[:size])
            if hit is None:
                continue
            d.qpos[:] = hit.joints
            mj.mj_fwdPosition(d.model, d)
            self.world = hit.world
            result.grasp = deepcopy(hit.grasp)
            self.reused, self.planned_receive = size, hit.planned_receive
            self.duration_s = round(hit.duration, 3)
            self.travel, self.margin = hit.travel, hit.margin
            return hit.duration, set(hit.predicted_holds)
        return 0., holds

    def save(self, index, d, holds, result, elapsed, stage, world):
        if hasattr(stage.command, 'controls'):
            path = np.vstack((stage.start, stage.command.controls[:, :6]))
            self.travel += float(np.abs(np.diff(path, axis=0)).sum())
            low, high = d.model.jnt_range[arm_slice(d.model, stage.arm)].T
            value = float(np.rad2deg(np.minimum(path-low, high-path).min()))
            self.margin = value if self.margin is None else min(self.margin, value)
        self.duration_s = round(elapsed, 3)
        self.planned_receive |= stage.receive_from is not None
        self.cache[self.key[:index+1]] = _Prefix(d.qpos.copy(), frozenset(holds), deepcopy(result.grasp),
                                               elapsed, self.planned_receive, self.travel, self.margin, world)
