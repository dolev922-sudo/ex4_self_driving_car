"""Pure Pursuit steering + curvature/confidence speed planner.

Inputs are only what the real car has (a lane estimate in ground coordinates); no
simulator ground truth. Output is the normalized Command (D-003).
All physical parameters are config values with an explicit status, not constants.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from racelab.core.types import Command


@dataclass
class PurePursuitParams:
    wheelbase_m: float = 0.0416          # VERIFIED-USER
    lookahead_m: float = 0.18            # tuning value
    min_lookahead_m: float = 0.08
    steer_full_scale_deg: float = 25.0   # PROVISIONAL: |delta| that maps to |steering| = 1
    v_max_mps: float = 0.83              # MANUFACTURER (~3 km/h); throttle 1 <-> v_max
    a_lat_max: float = 1.5               # ASSUMPTION (m/s²), to be calibrated
    min_confidence: float = 0.25         # below -> recommend stop
    steer_rate_per_s: float = 6.0        # max change of normalized steering per second
    throttle_rate_per_s: float = 2.0


@dataclass(frozen=True)
class PursuitResult:
    command: Command
    target_xz: tuple[float, float] | None   # target point in rear-axle frame (m)
    curvature: float                        # 1/m, signed (+ = right)
    delta_rad: float


class PurePursuit:
    def __init__(self, params: PurePursuitParams | None = None,
                 camera_ahead_of_rear_axle_m: float = 0.0) -> None:
        self.p = params or PurePursuitParams()
        self.cam_offset = camera_ahead_of_rear_axle_m
        self._last = Command.stop()
        self._t_last: float | None = None

    def reset(self) -> None:
        self._last = Command.stop()
        self._t_last = None

    def target_point(self, x: np.ndarray, z: np.ndarray) -> tuple[float, float] | None:
        """Point on the centreline at the lookahead distance (rear-axle frame)."""
        ok = np.isfinite(x) & np.isfinite(z)
        x, z = x[ok], z[ok] + self.cam_offset
        if x.size < 2:
            return None
        d = np.hypot(x, z)
        order = np.argsort(d)
        x, z, d = x[order], z[order], d[order]
        L = self.p.lookahead_m
        if d[-1] < self.p.min_lookahead_m:
            return None
        if d[-1] <= L:
            return float(x[-1]), float(z[-1])
        i = int(np.searchsorted(d, L))
        if i == 0:
            return float(x[0]), float(z[0])
        t = (L - d[i - 1]) / max(1e-9, d[i] - d[i - 1])
        return float(x[i - 1] + t * (x[i] - x[i - 1])), float(z[i - 1] + t * (z[i] - z[i - 1]))

    def step(self, x: np.ndarray, z: np.ndarray, confidence: float, t: float) -> PursuitResult:
        p = self.p
        tgt = self.target_point(np.asarray(x, float), np.asarray(z, float)) if confidence >= p.min_confidence else None
        if tgt is None:
            raw = Command(self._last.steering, 0.0)  # hold steering, stop
            kappa, delta = 0.0, 0.0
        else:
            tx, tz = tgt
            ld2 = tx * tx + tz * tz
            kappa = 2.0 * tx / ld2                     # standard PP: κ = 2 x / Ld²
            delta = math.atan(p.wheelbase_m * kappa)
            s = max(-1.0, min(1.0, math.degrees(delta) / p.steer_full_scale_deg))
            v = p.v_max_mps if abs(kappa) < 1e-6 else min(p.v_max_mps, math.sqrt(p.a_lat_max / abs(kappa)))
            thr = (v / p.v_max_mps) * min(1.0, confidence / 0.6)
            raw = Command(s, thr)
        cmd = self._rate_limit(raw, t)
        return PursuitResult(cmd, tgt, kappa, delta)

    def _rate_limit(self, cmd: Command, t: float) -> Command:
        if self._t_last is None:
            self._t_last, self._last = t, cmd
            return cmd
        dt = max(0.0, t - self._t_last)
        ds = self.p.steer_rate_per_s * dt
        dthr = self.p.throttle_rate_per_s * dt
        s = self._last.steering + max(-ds, min(ds, cmd.steering - self._last.steering))
        # throttle may always drop immediately (safety), rises are rate-limited
        thr = cmd.throttle if cmd.throttle < self._last.throttle else min(cmd.throttle, self._last.throttle + dthr)
        self._last, self._t_last = Command(s, thr), t
        return self._last


def wheel_percent(cmd: Command) -> float:
    """D-003 display: Wheel % = 50 + 50 * steering (0 = full left, 100 = full right)."""
    return 50.0 + 50.0 * cmd.steering


def speed_percent(cmd: Command) -> float:
    return 100.0 * cmd.throttle
