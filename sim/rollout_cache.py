"""Small, frame-scoped checkpoints for offline comparisons only."""
from collections import OrderedDict
from copy import deepcopy
from dataclasses import dataclass

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation


_STATE = mj.mjtState.mjSTATE_INTEGRATION


def _state(data):
    # A full MjData also reserves the contact arena (~15 MB on GSO).
    values = np.empty(mj.mj_stateSize(data.model, _STATE))
    mj.mj_getState(data.model, data, values, _STATE)
    return values


def program_key(plan):
    # Resolve arm inheritance before comparing otherwise identical JSON.
    return tuple(a.model_copy(update={'arm': a.arm or plan.arm}).model_dump_json() for a in plan.actions)


@dataclass
class Checkpoint:
    state: np.ndarray
    elapsed: float
    holds: dict
    contacts: list
    grasp: dict | None


class PrefixCache:
    def __init__(self, frame_id, initial):
        self.frame_id = frame_id
        self.initial = _state(initial)
        self.entries = OrderedDict()

    def matches(self, frame_id, initial):
        if frame_id != self.frame_id:
            return False
        # Time alone advances continuously at rest. Reject changes in controls,
        # positions, velocities, warm starts, external forces or other inputs.
        current = _state(initial)
        return (current.shape == self.initial.shape and
                np.allclose(current[1:], self.initial[1:], rtol=0, atol=1e-8))

    def restore(self, key, data, result, evidence):
        for size in range(len(key), 0, -1):
            prefix = key[:size]
            if prefix not in self.entries:
                continue
            hit = self.entries[prefix]
            self.entries.move_to_end(prefix)
            now = data.time
            mj.mj_setState(data.model, data, hit.state, _STATE)
            data.time = now + hit.elapsed
            mj.mj_fwdPosition(data.model, data)
            result.grasp = deepcopy(hit.grasp)
            evidence.contacts = deepcopy(hit.contacts)
            evidence.duration_s = round(hit.elapsed, 3)
            evidence.reused = size
            return hit.holds.copy()
        return None

    def save(self, prefix, data, elapsed, holds, result, evidence):
        self.entries[prefix] = Checkpoint(_state(data), elapsed, holds.copy(),
                                          deepcopy(evidence.contacts), deepcopy(result.grasp))
        self.entries.move_to_end(prefix)
        while len(self.entries) > 64:
            self.entries.popitem(last=False)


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
