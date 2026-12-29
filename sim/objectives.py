"""Read-only simulator scorecard. Only the panel and episode log see these checks."""
from dataclasses import dataclass
from math import hypot

from shared.objects import WORK_ITEMS


@dataclass(frozen=True)
class Seat:
    """Require upright, released, actual support; a pose above a mark is not enough."""
    label: str
    item: str
    support: str  # named support geom, or another workpiece body
    tolerance_mm: float


GOALS = {
    'kitchen_breakfast': (Seat('杯子上垫', 'blue_mug', 'coaster', 18),
                          Seat('礼盒上盘', 'chocolates', 'plate', 22)),
    'kitchen_canister': (Seat('茶罐归位', 'tea_tin', 'trivet', 15),
                         Seat('罐盖对中', 'tea_lid', 'tea_tin', 7)),
}


class WorksiteMonitor:
    """Never mutates physics. Contacts use the normal from geom 0 to geom 1."""

    def __init__(self, scene, model):
        self.goals = GOALS[scene]
        self._robot = {i for i in range(model.nbody)
                       if model.body(i).name.startswith(('left_', 'right_'))}
        self._ids = {}
        for seat in self.goals:
            item = model.body(seat.item).id
            part = seat.support in WORK_ITEMS[scene]
            base = model.body(seat.support).id if part else model.geom(seat.support).id
            self._ids[seat] = (item, model.body_dofadr[item], part, base)
        self._reset()

    def _reset(self):
        self._since = {}
        self._time = -1.
        self.checks = {s.label: False for s in self.goals}
        self.success, self.progress = False, 0.

    def _seated(self, d, seat, touching, supported):
        body, v, part, base = self._ids[seat]
        if body in touching or (body, part, base) not in supported:
            return False
        if d.xmat[body, 8] < .978 or hypot(*d.qvel[v:v+3]) > .006 or hypot(*d.qvel[v+3:v+6]) > .15:
            return False
        centre = d.xpos[base] if part else d.geom_xpos[base]
        return hypot(*(d.xpos[body, :2] - centre[:2])) <= seat.tolerance_mm*.001

    def update(self, data):
        if data.time < self._time:
            self._reset()
        if data.time-self._time < .009:  # sample at 100 Hz, not every solver substep
            return
        self._time = data.time
        touching, supported = set(), set()
        bodies = data.model.geom_bodyid
        for (a, b), nz in zip(data.contact.geom, data.contact.frame[:, 2]):
            u, v = bodies[a], bodies[b]
            if u in self._robot or v in self._robot:
                touching.update((u, v))
            if abs(nz) < .8:
                continue
            obj, base = (v, a) if nz > 0 else (u, b)
            supported.add((obj, True, bodies[base]))
            supported.add((obj, False, base))
        checks = {}
        for seat in self.goals:
            if not self._seated(data, seat, touching, supported):
                self._since.pop(seat, None)
            else:
                self._since.setdefault(seat, data.time)
            checks[seat.label] = data.time - self._since.get(seat, data.time) >= .18
        # Replace rather than mutate the snapshot shared with HTTP readers.
        self.checks = checks
        self.progress = sum(checks.values()) / len(checks)
        self.success = all(checks.values())
