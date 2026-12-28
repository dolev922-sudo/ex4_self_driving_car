"""'Fix it': a nearby path that the car can follow (design 5.7).

A virtual car with 1.2 x wider turns than the real one, and the real steering lag, traces the
drawing with several look-ahead distances. Whatever it drives obeys the turning rules by
construction; the candidate closest to the drawing that also stays on the area wins. The result
is a nearby path, not proven to be the closest one.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from racelab.drawdrive.check import GREEN, RED, PathReport, check_path
from racelab.drawdrive.limits import CarLimits
from racelab.drawdrive.path import DS, PathPlan, Pose, largest_shift, resample, smooth
from racelab.drawdrive.preview import simulate

SPARE = 1.03                                  # keeps the result clear of the green limit
LOOKAHEADS = (0.03, 0.05, 0.07, 0.10, 0.14, 0.19)
PRE_SMOOTH = (0.0, 0.03, 0.06, 0.10)
INSETS = (0.0, 0.015, 0.03, 0.05)             # drawing pushed this much further inside the area
YELLOW_COST = 0.05                            # a yellow path must be this much closer to beat a green one
TRY_DRIVES = 4                                # best candidates tried in the simulated drive
MAX_USEFUL_SHIFT = 0.15                       # further than this is no longer "the same" path (ASSUMPTION)


@dataclass
class FixResult:
    report: PathReport | None
    shift_m: float | None        # largest distance to the drawing
    message: str


def _trace(ref: np.ndarray, start: Pose, car: CarLimits, ld: float) -> np.ndarray | None:
    v = car.params.v_min_mps
    m = car.params.radius_margin * SPARE
    kl, kr = car.max_curvature(True, v) / m, car.max_curvature(False, v) / m
    # carry on straight past the end so the tracer does not stop short
    e = ref[-1] - ref[-2]
    e = e / max(1e-9, math.hypot(*e))
    ext = np.vstack([ref, ref[-1] + e * (DS * np.arange(1, int((ld + 0.05) / DS) + 1))[:, None]])
    xs, ys = ext[:, 0].tolist(), ext[:, 1].tolist()
    n_end, n = len(ref) - 1, len(ext)
    x, y, yaw, k, i = start.x, start.y, start.yaw, 0.0, 0
    lag = max(car.lag_s * v, 1e-6)
    out = [(x, y)]
    win, ahead = int(0.06 / DS), max(1, int(ld / DS))
    for _ in range(int(2.5 * n) + 200):
        best, bd = i, float("inf")
        for j in range(i, min(n, i + win)):
            d = (xs[j] - x) ** 2 + (ys[j] - y) ** 2
            if d < bd:
                best, bd = j, d
        i = best
        if i >= n_end:
            break
        j = min(n - 1, i + ahead)
        dx, dy = xs[j] - x, ys[j] - y
        left = -dx * math.sin(yaw) + dy * math.cos(yaw)
        fwd = dx * math.cos(yaw) + dy * math.sin(yaw)
        want = 2 * left / max(dx * dx + dy * dy, 1e-6)
        if fwd < 0:                                         # target behind: turn towards it fully
            want = math.copysign(1e3, left if left else 1.0)
        want = max(-kr, min(kl, want))
        k += (want - k) * min(1.0, DS / lag)
        x += DS * math.cos(yaw + 0.5 * k * DS)
        y += DS * math.sin(yaw + 0.5 * k * DS)
        yaw += k * DS
        out.append((x, y))
    else:
        return None
    return np.asarray(out) if len(out) > 5 else None


def fix_path(drawing: PathPlan, car: CarLimits, start: Pose, area: tuple[float, float],
             v_cap: float | None = None) -> FixResult:
    """``drawing``: the path to stay close to (already joined to the car when that was possible)."""
    inset = car.vehicle.width / 2 + car.params.body_margin_m
    cands: list[tuple[int, float, PathReport]] = []
    for extra in INSETS:
        lo = np.array([inset + extra, inset + extra])
        hi = np.array([area[0] - inset - extra, area[1] - inset - extra])
        for sig in PRE_SMOOTH:
            ref = resample(smooth(np.clip(drawing.xy, lo, hi), sig))
            if len(ref) < 5:
                continue
            for ld in LOOKAHEADS:
                pts = _trace(ref, start, car, ld)
                if pts is None:
                    continue
                rep = check_path(PathPlan(pts), car, start, area, v_cap)
                if rep.verdict_level >= RED:
                    continue
                cands.append((rep.verdict_level, largest_shift(pts, drawing.xy), rep))
        if any(c[0] == GREEN and c[1] <= 0.06 for c in cands):
            break
    if not cands:
        return FixResult(None, None, "No drivable path close to this drawing was found: "
                                     "there is not enough room for the turns the car can make")
    cands.sort(key=lambda c: c[1] + (0.0 if c[0] == GREEN else YELLOW_COST))
    if cands[0][1] > MAX_USEFUL_SHIFT:
        return FixResult(None, cands[0][1], f"The nearest drivable path is up to {100 * cands[0][1]:.0f} cm away from the "
                                            "drawing. Draw wider turns or leave more room")
    for _, shift, rep in cands[:TRY_DRIVES]:
        if shift <= MAX_USEFUL_SHIFT and simulate(rep, car, start, area).ok(car):
            return FixResult(rep, shift, f"Moved by up to {100 * shift:.1f} cm")
    return FixResult(None, None, "Nearby paths exist but the car does not manage them in the simulated drive. "
                                 "Leave more room at the edge")
