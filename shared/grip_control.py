"""One force-limited close, driven only by encoder and gripper feedback."""
from dataclasses import dataclass
from math import isfinite

from .feedback import EMPTY_MM, JawReading


@dataclass
class AdaptiveClose:
    # Calibrated by the driver. These are actuator requests, not measured pad peaks.
    align_n: float
    hold_n: float
    minimum_mm: float = 0.
    phase: str = 'closing'
    effort_n: float = 0.
    stable_s: float = 0.
    contact_s: float = 0.
    aligned: bool = False
    overload_s: float = 0.

    def update(self, reading: JawReading, speed_mm_s: float, dt: float, *, at_stop=False):
        """Return a terminal reason or None. No predicted width, timing sleeps or arm commands."""
        if not reading.valid or not isfinite(speed_mm_s):
            return 'invalid_feedback'
        # Ignore brief impact peaks, not a sustained overload. Drivers must
        # independently cap actuator effort even with delayed sensor samples.
        peak = max(reading.force_n or 0., *(reading.pad_normal_n or (0.,)))
        self.overload_s = self.overload_s + dt if peak > 1.6*self.hold_n else 0.
        if self.overload_s >= .010:
            return 'overload'
        if reading.opening_mm < self.minimum_mm - .1:
            return 'below_minimum'
        if reading.touching or self.contact_s:
            self.contact_s += dt
            if reading.supports(minimum_mm=self.minimum_mm):
                self.phase = 'squeeze'
                self.effort_n = min(self.hold_n, self.effort_n + self.hold_n*dt/.04)
                settled = self.effort_n >= self.hold_n and abs(speed_mm_s) < 4.
                self.stable_s = self.stable_s + dt if settled else 0.
                if self.stable_s >= .020:
                    return 'stable_contact'
            else:
                # Symmetric, passive centering. Do not drag the wrist or replay
                # the free-space curve if a finger slips or meets a blocked load.
                self.phase = 'align'
                self.aligned = True
                self.stable_s = 0.
                self.effort_n = min(self.align_n, self.effort_n + self.align_n*dt/.06)
            if self.contact_s >= .32:
                if reading.bilateral is None:
                    return 'unconfirmed'
                return 'one_sided' if reading.touching and not reading.bilateral else 'unstable'
        if at_stop and not reading.supports(minimum_mm=self.minimum_mm):
            return 'empty' if reading.opening_mm < EMPTY_MM else 'minimum_reached'
        return None
