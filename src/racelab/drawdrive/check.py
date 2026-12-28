"""Quick feasibility check and speed plan for an open path (design section 5).

Uses the report format of ``track_studio.feasibility`` but not its radius rule, which ignores
understeer (D-067). Levels: 0 green, 1 yellow (possible, no margin), 2 red (not possible).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from racelab.drawdrive.limits import CarLimits
from racelab.drawdrive.path import PathPlan, Pose, wrap
from racelab.track_studio.feasibility import Check

GREEN, YELLOW, RED = 0, 1, 2
VERDICTS = ("green", "yellow", "red")


@dataclass
class PathReport:
    plan: PathPlan
    level: np.ndarray           # per path point
    speed: np.ndarray           # m/s per path point
    time_s: float
    checks: list[Check]         # problems first, worst first
    extra_level: int = GREEN    # raised by the simulated drive

    @property
    def verdict_level(self) -> int:
        lv = max((RED if c.severity == "error" else YELLOW) for c in self.checks if not c.ok) \
            if any(not c.ok for c in self.checks) else GREEN
        return max(lv, self.extra_level)

    @property
    def verdict(self) -> str:
        return VERDICTS[self.verdict_level]

    def problems(self) -> list[Check]:
        return [c for c in self.checks if not c.ok]


def _cm(v: float) -> str:
    return f"{100 * v:.0f} cm"


def _worst_stretch(bad: np.ndarray, amount: np.ndarray, s: np.ndarray) -> tuple[int, list[float]]:
    """Index of the worst sample and the [from, to] arc length of its contiguous stretch."""
    i = int(np.argmax(np.where(bad, amount, -np.inf)))
    a = b = i
    while a > 0 and bad[a - 1]:
        a -= 1
    while b + 1 < len(bad) and bad[b + 1]:
        b += 1
    return i, [float(s[a]), float(s[b])]


def needed_curvature(plan: PathPlan, v, lag_s: float) -> np.ndarray:
    """Curvature the steering command must ask for so that the lagging wheels stay on the path:
    kappa + tau * v * dkappa/ds."""
    if len(plan.s) < 3:
        return plan.curvature.copy()
    return plan.curvature + lag_s * np.asarray(v) * np.gradient(plan.curvature, plan.s)


def speed_plan(plan: PathPlan, car: CarLimits, v_cap: float) -> tuple[np.ndarray, float]:
    """Speed per point and the total time, from standstill to standstill."""
    p = car.params
    v_cap = max(p.v_min_mps, v_cap)
    v = np.clip(car.curve_speed(plan.curvature, p.radius_margin), p.v_min_mps, v_cap)
    if v_cap > p.v_min_mps:             # slow down where the steering could not follow at speed
        need = needed_curvature(plan, v, car.lag_s)
        kl = np.array([car.max_curvature(True, x) for x in v])
        kr = np.array([car.max_curvature(False, x) for x in v])
        v = np.where((need > kl) | (need < -kr), p.v_min_mps, v)
    ds = np.diff(plan.s)
    v2 = v * v
    v2[0] = v2[-1] = 0.0
    for i in range(len(ds)):
        v2[i + 1] = min(v2[i + 1], v2[i] + 2 * p.accel_mps2 * ds[i])
    for i in range(len(ds) - 1, -1, -1):
        v2[i] = min(v2[i], v2[i + 1] + 2 * p.brake_mps2 * ds[i])
    v = np.sqrt(v2)
    t = float(np.sum(2 * ds / np.maximum(v[1:] + v[:-1], 1e-6)))
    return v, t


def check_path(plan: PathPlan, car: CarLimits, start: Pose | None = None,
               area: tuple[float, float] | None = None, v_cap: float | None = None) -> PathReport:
    p = car.params
    area = p.area_m if area is None else area
    n = len(plan.s)
    level = np.zeros(n, int)
    checks: list[Check] = []
    k = plan.curvature

    # 1. turning radius per side, at the slowest speed the car can hold
    for side, left in (("Left", True), ("Right", False)):
        kmax = car.max_curvature(left, p.v_min_mps)
        ks = np.clip(k if left else -k, 0, None)
        red, yel = ks > kmax * (1 + 1e-6), ks > kmax / p.radius_margin * (1 + 1e-6)
        level = np.maximum(level, np.where(red, RED, np.where(yel, YELLOW, GREEN)))
        r_min, r_green = 1 / kmax, p.radius_margin / kmax
        if yel.any():
            bad = red if red.any() else yel
            i, where = _worst_stretch(bad, ks, plan.s)
            r = 1 / ks[i]
            msg = (f"{side} turn too tight: radius {_cm(r)}, the car needs at least {_cm(r_min)} "
                   f"({_cm(r_green)} for green)" if red.any() else
                   f"{side} turn is at the limit: radius {_cm(r)}, green needs {_cm(r_green)}")
            checks.append(Check(f"turn_{side.lower()}", False, "error" if red.any() else "warn", r, r_min, msg, where))
        else:
            r = 1 / ks.max() if ks.max() > 1e-6 else None
            checks.append(Check(f"turn_{side.lower()}", True, "error", r, r_min,
                                f"{side} turns fit (tightest {_cm(r)})" if r is not None and r < 5 else f"No {side.lower()} turns"))

    # 2. the steering needs time: change of curvature, both sides at once
    need = needed_curvature(plan, p.v_min_mps, car.lag_s)
    kl, kr = car.max_curvature(True, p.v_min_mps), car.max_curvature(False, p.v_min_mps)
    over = np.maximum(need / kl, -need / kr)
    late = (over > 1 + 1e-6) & (level < RED)            # a too tight turn is reported once, above
    if late.any():
        level = np.where(late, RED, level)
        i, where = _worst_stretch(late, over, plan.s)
        checks.append(Check("steering_change", False, "error", float(over[i]), 1.0,
                            "The turn changes too suddenly: the wheels need more road to swing over", where))
    else:
        checks.append(Check("steering_change", True, "error", float(over.max()), 1.0, "The steering can keep up"))

    # 3. the whole body stays on the drive area
    room = car.room(plan.xy[:, 0], plan.xy[:, 1], plan.heading, area)
    out, near = room < 0, room < p.body_margin_m
    level = np.maximum(level, np.where(out, RED, np.where(near, YELLOW, GREEN)))
    if near.any():
        i, where = _worst_stretch(out if out.any() else near, -room, plan.s)
        msg = (f"The car's body leaves the drive area by {100 * -room[i]:.1f} cm" if out.any() else
               f"Close to the edge: {100 * room[i]:.1f} cm left, green needs {100 * p.body_margin_m:.0f} cm")
        checks.append(Check("body_room", False, "error" if out.any() else "warn", float(room[i]), p.body_margin_m, msg, where))
    else:
        checks.append(Check("body_room", True, "error", float(room.min()), p.body_margin_m, "The whole car stays on the drive area"))

    # 4. length and start
    long_enough = plan.length >= p.min_length_m
    checks.append(Check("length", long_enough, "error", plan.length, p.min_length_m,
                        f"Path length {plan.length:.2f} m" if long_enough else
                        f"Path too short: {_cm(plan.length)}, at least {_cm(p.min_length_m)}", [] if long_enough else [0.0, plan.length]))
    if not long_enough:
        level[:] = RED
    if start is not None:
        d = math.hypot(plan.xy[0, 0] - start.x, plan.xy[0, 1] - start.y)
        dh = abs(math.degrees(float(wrap(plan.heading[0] - start.yaw))))
        ok = d <= p.start_pos_tol_m + 1e-9 and dh <= p.start_heading_tol_deg + 1e-9
        checks.append(Check("start", ok, "error", d, p.start_pos_tol_m,
                            "The path starts at the car" if ok else
                            f"The path does not start at the car ({_cm(d)} and {dh:.0f}° off)", [] if ok else [0.0, 0.0]))
        if not ok:
            level[0] = RED

    checks.sort(key=lambda c: (c.ok, c.severity != "error"))
    v, t = speed_plan(plan, car, p.v_cap_mps if v_cap is None else v_cap)
    return PathReport(plan, level, v, t, checks)
