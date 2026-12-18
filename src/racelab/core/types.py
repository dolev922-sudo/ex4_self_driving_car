"""Shared value types (D-003: normalized command interface)."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Command:
    """Normalized actuator request.

    steering: [-1, 1], positive = right. throttle: [0, 1], 0 = stop (no reverse).
    Raw protocol bytes exist only inside ``racelab.hardware`` (via a calibration profile).
    """

    steering: float
    throttle: float

    def is_finite(self) -> bool:
        return math.isfinite(self.steering) and math.isfinite(self.throttle)

    @staticmethod
    def stop() -> "Command":
        return Command(0.0, 0.0)


@dataclass(frozen=True)
class ApprovedCommand:
    """A command released by the safety supervisor, timestamped with the host clock."""

    command: Command
    t_approved: float
    seq: int
    reason: str = ""


@dataclass(frozen=True)
class Frame:
    image: np.ndarray        # BGR uint8
    index: int               # frame number since the source was opened
    t_receive: float         # host monotonic time when the decoded frame was available
    pts: float | None = None  # stream presentation timestamp (s), if known
