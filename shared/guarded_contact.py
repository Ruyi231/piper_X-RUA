"""Sensor-side contact policy. No scene, object identity, FK or simulation API."""
from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class ContactLimits:
    surface_mm: tuple[float, float, float]
    radius_mm: float
    force_limit_n: float
    debounce_s: float = 0.


@dataclass
class TouchGate:
    limits: ContactLimits
    peak_n: float = 0.
    samples: int = 0
    overload_s: float = 0.
    touching: bool = False

    def update(self, normal_n: float, dt: float):
        if not isfinite(normal_n) or normal_n < 0 or not isfinite(dt) or dt <= 0:
            return 'SENSOR_ERROR'
        self.touching = normal_n > .05
        self.samples += int(self.touching)
        self.peak_n = max(self.peak_n, normal_n)
        if normal_n > self.limits.force_limit_n:
            self.overload_s += dt
            if self.overload_s >= self.limits.debounce_s:
                return 'OBSTACLE_COLLISION'
        else:
            self.overload_s = 0.
        return None

    def outcome(self):
        if self.samples < 2:
            return 'CONTACT_MISSED'
        if self.touching:
            return 'RELEASE_FAILED'
        return None
