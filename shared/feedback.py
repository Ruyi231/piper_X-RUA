"""Sensor-side program boundary. No simulation coordinates, contacts or object IDs."""
from dataclasses import dataclass
from math import isfinite
from typing import Protocol


@dataclass(frozen=True)
class JawReading:
    opening_mm: float
    bilateral: bool
    pad_normal_n: tuple[float, float] | None = None

    def supports(self, expected_mm=None, minimum_mm=None):
        if not self.bilateral or not isfinite(self.opening_mm) or not 1.2 <= self.opening_mm <= 100:
            return False
        if minimum_mm is not None and self.opening_mm < minimum_mm:
            return False
        if expected_mm is not None and abs(self.opening_mm-expected_mm) > min(12., expected_mm*.45):
            return False
        return self.pad_normal_n is None or (len(self.pad_normal_n) == 2 and
                                             all(isfinite(f) and f > .25 for f in self.pad_normal_n))


@dataclass(frozen=True)
class Hold:
    arm: str
    expected_mm: float | None = None
    minimum_mm: float | None = None

    def valid(self, reading: JawReading):
        return reading.supports(self.expected_mm, self.minimum_mm)


class GripperFeedback(Protocol):
    def read_jaw(self, arm: str) -> JawReading: ...
    def confirm_transfer(self, donor: str, receiver: str) -> bool | None:
        """Return None if independent transfer evidence is unavailable. Never infer from gap alone."""
        ...
