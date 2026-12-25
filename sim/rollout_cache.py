"""Small, frame-scoped checkpoints for offline comparisons only."""
from collections import OrderedDict
from copy import deepcopy
from dataclasses import dataclass

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation


_STATE = mj.mjtState.mjSTATE_INTEGRATION
# Time advances and the solver's acceleration guess jitters even at rest.
# Save both for replay, but compare actual physical state and all inputs.
_IDENTITY = int(_STATE) & ~int(mj.mjtState.mjSTATE_TIME) & ~int(mj.mjtState.mjSTATE_WARMSTART)


def _state(data, spec=_STATE):
    # A full MjData also reserves the contact arena (~15 MB on GSO).
    values = np.empty(mj.mj_stateSize(data.model, spec))
    mj.mj_getState(data.model, data, values, spec)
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
        self.initial = _state(initial, _IDENTITY)
        self.pairs = initial.contact.geom.copy()
        self.entries = OrderedDict()

    def matches(self, frame_id, initial):
        if frame_id != self.frame_id:
            return False
        current = _state(initial, _IDENTITY)
        return (current.shape == self.initial.shape and
                np.array_equal(initial.contact.geom, self.pairs) and
                np.allclose(current, self.initial, rtol=0, atol=1e-7))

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
