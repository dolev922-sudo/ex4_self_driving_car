"""Open path of the rear axle centre on the floor.

Floor frame: metres, origin at a corner of the drive area, x along the long edge, y to the left
of x, yaw counter-clockwise. Curvature is positive to the LEFT (as in ``simulation.track``).
``Track`` / ``TrackSpec`` are closed loops by design; drawn paths need this open counterpart.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

DS = 0.005                  # m, sample spacing
STROKE_SIGMA_M = 0.015      # hand jitter removed from a drawn stroke (ASSUMPTION)


@dataclass(frozen=True)
class Pose:
    """Rear axle centre and heading."""

    x: float
    y: float
    yaw: float

    def is_finite(self) -> bool:
        return math.isfinite(self.x) and math.isfinite(self.y) and math.isfinite(self.yaw)


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def resample(pts: np.ndarray, ds: float = DS) -> np.ndarray:
    """Uniform spacing close to ``ds``; both ends are kept."""
    p = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
    seg = np.hypot(*np.diff(p, axis=0).T)
    keep = np.concatenate([[True], seg > 1e-9])
    p = p[keep]
    if len(p) < 2:
        return p
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    n = max(2, int(round(s[-1] / ds)) + 1)
    q = np.linspace(0.0, s[-1], n)
    return np.stack([np.interp(q, s, p[:, 0]), np.interp(q, s, p[:, 1])], axis=1)


def smooth(pts: np.ndarray, sigma_m: float, ds: float = DS) -> np.ndarray:
    """Gaussian smoothing that keeps both end points (odd reflection at the ends)."""
    p = np.asarray(pts, dtype=np.float64)
    sig = sigma_m / ds
    if sig < 0.3 or len(p) < 3:
        return p
    r = min(int(math.ceil(3 * sig)), len(p) - 1)
    k = np.exp(-0.5 * (np.arange(-r, r + 1) / sig) ** 2)
    k /= k.sum()
    ext = np.vstack([2 * p[0] - p[r:0:-1], p, 2 * p[-1] - p[-2:-r - 2:-1]])
    return np.stack([np.convolve(ext[:, i], k, "valid") for i in (0, 1)], axis=1)


@dataclass
class PathPlan:
    xy: np.ndarray                          # (N,2), uniform spacing
    s: np.ndarray = field(init=False)
    heading: np.ndarray = field(init=False)
    curvature: np.ndarray = field(init=False)   # + = left

    def __post_init__(self) -> None:
        p = np.asarray(self.xy, dtype=np.float64).reshape(-1, 2)
        if len(p) < 2 or not np.isfinite(p).all():
            raise ValueError("a path needs at least two different finite points")
        self.xy = p
        d = np.diff(p, axis=0)
        seg = np.hypot(d[:, 0], d[:, 1])
        self.s = np.concatenate([[0.0], np.cumsum(seg)])
        h = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
        # heading at the points: mean of the two neighbouring segments, extrapolated at the ends
        mid = 0.5 * (h[1:] + h[:-1])
        self.heading = (np.concatenate([[1.5 * h[0] - 0.5 * h[1]], mid, [1.5 * h[-1] - 0.5 * h[-2]]])
                        if len(h) > 1 else np.array([h[0], h[0]]))
        k = np.zeros(len(p))
        if len(h) > 1:
            k[1:-1] = np.diff(h) / (0.5 * (seg[1:] + seg[:-1]))
            k[0], k[-1] = k[1], k[-2]
            if len(k) >= 5:                 # 3-sample mean: removes the sampling noise only
                k[1:-1] = (k[:-2] + k[1:-1] + k[2:]) / 3.0
        self.curvature = k

    @classmethod
    def from_points(cls, pts, sigma_m: float = 0.0) -> "PathPlan":
        p = resample(pts)
        if len(p) < 2:
            raise ValueError("a path needs at least two different points")
        if sigma_m > 0:
            p = resample(smooth(p, sigma_m))
        return cls(p)

    @property
    def length(self) -> float:
        return float(self.s[-1])

    def pose_at(self, s: float) -> Pose:
        return Pose(float(np.interp(s, self.s, self.xy[:, 0])), float(np.interp(s, self.s, self.xy[:, 1])),
                    float(np.interp(s, self.s, self.heading)))


def distance_to(points: np.ndarray, line: np.ndarray) -> np.ndarray:
    """Distance of every point to the nearest vertex of a densely sampled line."""
    a, b = np.asarray(points, float), np.asarray(line, float)
    return np.sqrt(((a[:, None, :] - b[None, :, :]) ** 2).sum(-1).min(axis=1))


def largest_shift(a: np.ndarray, b: np.ndarray) -> float:
    """Largest distance between two paths, both ways."""
    return float(max(distance_to(a, b).max(), distance_to(b, a).max()))
