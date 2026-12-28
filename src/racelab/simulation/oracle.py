"""ORACLE driving - evaluation only, never scored, never on the live path (recovery R1, P4).

Drives the simulated car with privileged ground truth (pose, track geometry), no camera and no
perception, to answer one question: can THIS vehicle model physically complete THIS track?
If the oracle fails, no perception or controller work can fix it (wrong vehicle assumption, too
little steering lock, too high speed). If the oracle succeeds and the camera pipeline fails, the
fault is in perception / control.

Two lines:
  centre - follow the road centre line;
  best   - a minimum-curvature line inside the corridor that keeps the WHOLE footprint on the road
           (|d| <= W/2 - half car width - margin), i.e. outside-inside-outside through corners.

The oracle uses the vehicle's own command mapping (asymmetric lock, lock dead zone, understeer).
It is imported only by ``scripts/oracle_check.py`` and its tests
(``tests/test_no_privileged_access.py`` keeps it out of controllers, perception and live code).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from racelab.core.types import Command
from racelab.simulation.track import Track
from racelab.simulation.vehicle import VehicleParams

ORACLE_LABEL = "ORACLE (privileged ground truth; evaluation only, never scored)"


def min_curvature_line(track: Track, half_car_m: float, margin_m: float = 0.003,
                       iters: int = 3000, step: float = 0.25) -> np.ndarray:
    """Lateral offsets d[i] (+ right) of a smoothed line inside the footprint-safe corridor."""
    c, nr = track.centre, track.normal_right
    lim = max(0.0, track.width / 2 - half_car_m - margin_m)
    d = np.zeros(len(c))
    for _ in range(iters):
        p = c + nr * d[:, None]
        lap = 0.5 * (np.roll(p, 1, axis=0) + np.roll(p, -1, axis=0)) - p   # pull towards straightness
        d = np.clip(d + step * np.einsum("ij,ij->i", lap, nr), -lim, lim)
    return d


@dataclass
class OracleDriver:
    track: Track
    vehicle: VehicleParams
    speed_mps: float = 0.15
    line: str = "centre"                  # centre | best
    lookahead_m: float = 0.06
    margin_m: float = 0.003
    _d: np.ndarray = field(init=False, repr=False)

    def __post_init__(self) -> None:
        half = self.vehicle.width / 2
        self._d = (min_curvature_line(self.track, half, self.margin_m) if self.line == "best"
                   else np.zeros(len(self.track.centre)))
        self._pts = self.track.centre + self.track.normal_right * self._d[:, None]
        self._hint: int | None = None

    def offsets(self) -> np.ndarray:
        return self._d.copy()

    def command(self, x: float, y: float, yaw: float, v: float) -> Command:
        tr, vp = self.track, self.vehicle
        i = tr.nearest_index(np.array([x, y]), self._hint)
        self._hint = i
        # target: first line point at least lookahead ahead of the rear axle
        n = len(self._pts)
        s_step = tr.length / n
        k = i
        for _ in range(n):
            k = (k + 1) % n
            if math.hypot(self._pts[k, 0] - x, self._pts[k, 1] - y) >= self.lookahead_m:
                break
            if (k - i) % n * s_step > 4 * self.lookahead_m:
                break
        dx, dy = self._pts[k, 0] - x, self._pts[k, 1] - y
        # vehicle frame: forward = yaw, right = yaw - 90 deg
        fwd = dx * math.cos(yaw) + dy * math.sin(yaw)
        right = dx * math.sin(yaw) - dy * math.cos(yaw)
        L2 = max(fwd * fwd + right * right, 1e-9)
        kappa = 2.0 * right / L2                                  # + = right turn
        delta = math.atan(vp.wheelbase * kappa) * (1.0 + vp.understeer * v * v)
        side = vp.steer_full_right_deg if delta > 0 else vp.steer_full_left_deg
        steering = max(-1.0, min(1.0, math.degrees(delta) / side))
        dz = vp.throttle_dead_zone
        if vp.throttle_dead_zone_lock is not None:
            dz += (vp.throttle_dead_zone_lock - dz) * abs(steering)
        thr = min(1.0, dz + 0.01 + (1 - vp.throttle_dead_zone) * self.speed_mps / vp.v_max)
        return Command(steering, thr)


def run_oracle(env, driver: OracleDriver, max_time: float = 60.0, laps: int = 1) -> dict:
    """Closed loop on the simulator's true pose. ``env`` should be built with ``render=False``."""
    env.reset(0.0, lateral=float(driver.offsets()[0]), heading=0.0)
    cmd = Command.stop()
    sat = n = 0
    max_off = 0.0
    while env.t < max_time and env.laps.laps < laps:
        st = env.vehicle.state
        cmd = driver.command(st.x, st.y, st.yaw, st.v)
        sat += abs(cmd.steering) >= 0.999
        n += 1
        env.step(cmd)
        max_off = max(max_off, env.ground_truth().max_corner_offset)
    lc = env.laps
    return {"label": ORACLE_LABEL, "laps": lc.laps, "lap_times": list(lc.lap_times),
            "departures": lc.departures, "valid": bool(lc.valid and lc.laps >= laps),
            "max_footprint_offset_m": round(max_off, 4), "half_width_m": round(env.track.width / 2, 4),
            "steer_saturated_frac": round(sat / max(n, 1), 3), "time_s": round(env.t, 2)}
