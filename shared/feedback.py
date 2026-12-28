"""Sensor-side program boundary. No simulation coordinates, contacts or object IDs."""
from dataclasses import dataclass
from math import isfinite
from typing import Protocol


CONTACT_N = .25
EMPTY_MM = 1.2


@dataclass(frozen=True)
class JawReading:
    opening_mm: float
    bilateral: bool | None  # None: no independent confirmation of a two-sided grasp
    pad_normal_n: tuple[float, float] | None = None
    force_n: float | None = None  # Optional calibrated whole-gripper effort, not per-pad force.

    @property
    def valid(self):
        return (isfinite(self.opening_mm) and -.1 <= self.opening_mm <= 100.1 and
                (self.force_n is None or isfinite(self.force_n) and self.force_n >= 0) and
                (self.pad_normal_n is None or len(self.pad_normal_n) == 2 and
                 all(isfinite(f) and f >= 0 for f in self.pad_normal_n)))

    @property
    def touching(self):
        return bool(self.bilateral or (self.force_n or 0.) > CONTACT_N or
                    (self.pad_normal_n and max(self.pad_normal_n) > CONTACT_N))

    def supports(self, reference_mm=None, minimum_mm=None):
        if not self.valid or not self.bilateral or not EMPTY_MM <= self.opening_mm <= 100:
            return False
        if minimum_mm is not None and self.opening_mm < minimum_mm:
            return False
        if reference_mm is not None and abs(self.opening_mm-reference_mm) > min(12., reference_mm*.45):
            return False
        if self.force_n is not None and self.force_n <= CONTACT_N:
            return False
        return self.pad_normal_n is None or min(self.pad_normal_n) > CONTACT_N


@dataclass(frozen=True)
class Hold:
    arm: str
    # Anchor drift checks to an actual confirmed encoder sample, never a visual guess.
    reference_mm: float | None = None
    minimum_mm: float | None = None

    def valid(self, reading: JawReading):
        return reading.supports(self.reference_mm, self.minimum_mm)


class GripperFeedback(Protocol):
    def read_jaw(self, arm: str) -> JawReading: ...
    def confirm_transfer(self, donor: str, receiver: str) -> bool | None:
        """Return None if independent transfer evidence is unavailable. Never infer from gap alone."""
        ...
