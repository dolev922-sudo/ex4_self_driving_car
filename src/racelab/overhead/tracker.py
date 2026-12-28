"""Car pose from the roof marker, and the filter that decides which poses to believe."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from racelab.overhead.floor import FloorMap
from racelab.overhead.markers import MarkerLayout, detect, detector


@dataclass(frozen=True)
class PoseMeasurement:
    """Rear axle centre and heading on the floor at the capture time."""

    t: float
    x: float
    y: float
    yaw: float


class MarkerTracker:
    def __init__(self, floor: FloorMap, layout: MarkerLayout, window_px: int = 90) -> None:
        self.floor, self.layout, self.window = floor, layout, window_px
        self.det = detector()
        self._last: np.ndarray | None = None

    def track(self, gray: np.ndarray, t_capture: float) -> PoseMeasurement | None:
        c = None
        if self._last is not None:
            x, y = self._last
            w = self.window
            c = detect(self.det, gray, (int(x) - w, int(y) - w, int(x) + w, int(y) + w), scale=2).get(self.layout.car_id)
        if c is None:
            c = detect(self.det, gray).get(self.layout.car_id)      # whole image: about 5 ms
        if c is None:
            return None
        self._last = c.mean(0)
        p = self.floor.to_floor(c, self.layout.card_height_m)
        ahead = (p[1] + p[2]) - (p[0] + p[3])                       # rear edge -> front edge
        yaw = math.atan2(ahead[1], ahead[0])
        m, a = p.mean(0), self.layout.card_ahead_m
        return PoseMeasurement(t_capture, float(m[0] - a * math.cos(yaw)), float(m[1] - a * math.sin(yaw)), yaw)


@dataclass(frozen=True)
class FilterParams:
    """All ASSUMPTION."""

    v_max_mps: float = 0.6
    yaw_rate_max: float = 5.0
    pos_tol_m: float = 0.015
    yaw_tol_deg: float = 12.0
    jump_frames: int = 3
    speed_samples: int = 8


class PoseTrack:
    """Accepts poses the car can really have reached. Several impossible ones in a row = ``jumped``."""

    def __init__(self, params: FilterParams | None = None) -> None:
        self.p = params or FilterParams()
        self.reset()

    def reset(self) -> None:
        self.hist: deque[PoseMeasurement] = deque(maxlen=self.p.speed_samples)
        self.t_arrival: float | None = None
        self.rejects = 0

    @property
    def last(self) -> PoseMeasurement | None:
        return self.hist[-1] if self.hist else None

    def _possible(self, m: PoseMeasurement) -> bool:
        a, p = self.last, self.p
        if a is None:
            return True
        dt = m.t - a.t
        turn = abs(math.atan2(math.sin(m.yaw - a.yaw), math.cos(m.yaw - a.yaw)))
        return (dt > 0 and math.hypot(m.x - a.x, m.y - a.y) <= p.pos_tol_m + p.v_max_mps * dt
                and turn <= math.radians(p.yaw_tol_deg) + p.yaw_rate_max * dt)

    def add(self, m: PoseMeasurement, t_arrival: float) -> str:
        """'ok', 'rejected', or 'jumped' (the car is somewhere else now; the track starts anew)."""
        if self._possible(m):
            self.hist.append(m)
            self.t_arrival, self.rejects = t_arrival, 0
            return "ok"
        self.rejects += 1
        if self.rejects < self.p.jump_frames:
            return "rejected"
        self.reset()
        self.hist.append(m)
        self.t_arrival = t_arrival
        return "jumped"

    def speed(self) -> float:
        if len(self.hist) < 4:
            return 0.0
        a, b = self.hist[0], self.hist[-1]
        return math.hypot(b.x - a.x, b.y - a.y) / max(1e-6, b.t - a.t)

    def rest_pose(self) -> PoseMeasurement | None:
        """Mean of the recent poses, for a standing car."""
        if not self.hist:
            return None
        h = list(self.hist)
        yaw = math.atan2(np.mean([math.sin(m.yaw) for m in h]), np.mean([math.cos(m.yaw) for m in h]))
        return PoseMeasurement(h[-1].t, float(np.mean([m.x for m in h])), float(np.mean([m.y for m in h])), yaw)
