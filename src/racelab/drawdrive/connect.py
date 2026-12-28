"""Shortest forward-only connections between poses, with a different radius per side
(Dubins paths generalised to the asymmetric steering).

A turn of direction d (+1 left, -1 right) and radius r around centre c passes, with heading phi,
through c + d*r*(sin phi, -cos phi). All words follow from that one relation.
"""

from __future__ import annotations

import math

import numpy as np

from racelab.drawdrive.check import RED, PathReport, check_path
from racelab.drawdrive.limits import CarLimits
from racelab.drawdrive.path import DS, PathPlan, Pose, resample, smooth

TAU = 2 * math.pi
JOIN_SIGMA_M = 0.025       # rounds the jumps in curvature so that the lagging steering can follow
RADIUS_SPARE = 1.04        # the rounding tightens arcs slightly
LEAD_IN_M = (0.0, 0.15, 0.30, 0.50)   # driving straight first can make room for a turn


def _centre(p: Pose, d: int, r: float) -> tuple[float, float]:
    return p.x - d * r * math.sin(p.yaw), p.y + d * r * math.cos(p.yaw)


def _angle(d: int, a: float, b: float) -> float:
    """Angle turned from heading a to heading b in direction d, in [0, 2 pi)."""
    t = (d * (b - a)) % TAU
    return 0.0 if TAU - t < 1e-9 else t


def dubins(a: Pose, b: Pose, r_left: float, r_right: float) -> list[tuple[float, list[tuple[int, float]]]]:
    """All words from a to b: [(length, [(direction, length), ...])], shortest first.
    Direction 0 is straight."""
    rad = {1: r_left, -1: r_right}
    out = []
    for d1 in (1, -1):
        for d2 in (1, -1):
            c1, c2 = _centre(a, d1, rad[d1]), _centre(b, d2, rad[d2])
            dx, dy = c2[0] - c1[0], c2[1] - c1[1]
            k = d1 * rad[d1] - d2 * rad[d2]
            q = dx * dx + dy * dy - k * k
            if q < 0:
                continue
            ln = math.sqrt(q)
            phi = math.atan2(dy, dx) + math.atan2(k, ln)
            segs = [(d1, rad[d1] * _angle(d1, a.yaw, phi)), (0, ln), (d2, rad[d2] * _angle(d2, phi, b.yaw))]
            out.append((sum(x[1] for x in segs), segs))
        # three turns: d1, the other side, d1
        r, rm = rad[d1], rad[-d1]
        c1, c2 = _centre(a, d1, r), _centre(b, d1, r)
        dist = math.hypot(c2[0] - c1[0], c2[1] - c1[1])
        if 1e-9 < dist <= 2 * (r + rm):
            th, beta = math.atan2(c2[1] - c1[1], c2[0] - c1[0]), math.acos(dist / (2 * (r + rm)))
            for sg in (1, -1):
                al1 = th + sg * beta
                cm = (c1[0] + (r + rm) * math.cos(al1), c1[1] + (r + rm) * math.sin(al1))
                al2 = math.atan2(cm[1] - c2[1], cm[0] - c2[0])
                p1, p2 = al1 + d1 * math.pi / 2, al2 + d1 * math.pi / 2
                segs = [(d1, r * _angle(d1, a.yaw, p1)), (-d1, rm * _angle(-d1, p1, p2)),
                        (d1, r * _angle(d1, p2, b.yaw))]
                out.append((sum(x[1] for x in segs), segs))
    out.sort(key=lambda w: w[0])
    return out


def trace(a: Pose, segs: list[tuple[int, float]], r_left: float, r_right: float, ds: float = DS) -> np.ndarray:
    """Points along a word."""
    pts = [np.array([[a.x, a.y]])]
    p = a
    for d, ln in segs:
        if ln < 1e-9:
            continue
        u = np.linspace(0, ln, max(2, int(math.ceil(ln / ds)) + 1))[1:]
        if d == 0:
            q = np.stack([p.x + u * math.cos(p.yaw), p.y + u * math.sin(p.yaw)], axis=1)
            p = Pose(float(q[-1, 0]), float(q[-1, 1]), p.yaw)
        else:
            r = r_left if d > 0 else r_right
            cx, cy = _centre(p, d, r)
            h = p.yaw + d * u / r
            q = np.stack([cx + d * r * np.sin(h), cy - d * r * np.cos(h)], axis=1)
            p = Pose(float(q[-1, 0]), float(q[-1, 1]), float(h[-1]))
        pts.append(q)
    return np.vstack(pts)


def _ahead(p: Pose, d: float) -> Pose:
    return Pose(p.x + d * math.cos(p.yaw), p.y + d * math.sin(p.yaw), p.yaw)


def _words(start: Pose, goal: Pose, rl: float, rr: float, per_lead: int | None = None):
    """Words to the goal, each also with a straight lead-in."""
    out = []
    for d in LEAD_IN_M:
        for ln, segs in dubins(_ahead(start, d), goal, rl, rr)[:per_lead]:
            out.append((ln + d, [(0, d)] + segs))
    return out


def _radii(car: CarLimits) -> tuple[float, float]:
    m = car.params.radius_margin * RADIUS_SPARE
    return m * car.min_radius(True), m * car.min_radius(False)


def _stays_in(pts: np.ndarray, area: tuple[float, float], inset: float) -> bool:
    return bool((pts[:, 0] >= inset).all() and (pts[:, 0] <= area[0] - inset).all()
                and (pts[:, 1] >= inset).all() and (pts[:, 1] <= area[1] - inset).all())


def connect_to_target(start: Pose, x: float, y: float, car: CarLimits, area: tuple[float, float],
                      v_cap: float | None = None, headings: int = 48, tries: int = 60) -> PathReport | None:
    """Quickest drivable path from the car to a point; the final heading is free.
    None when nothing but red paths exist."""
    rl, rr = _radii(car)
    words = []
    for i in range(headings):
        goal = Pose(x, y, TAU * i / headings)
        words += _words(start, goal, rl, rr)
    direct = math.atan2(y - start.y, x - start.x)      # the plain "drive straight there" case
    words += dubins(start, Pose(x, y, direct), rl, rr)
    words.sort(key=lambda w: w[0])
    best, n = None, 0
    for _, segs in words:
        pts = trace(start, segs, rl, rr)
        if len(pts) < 3 or not _stays_in(pts, area, car.vehicle.width / 2):
            continue
        n += 1
        rep = check_path(PathPlan.from_points(pts, JOIN_SIGMA_M), car, start, area, v_cap)
        if rep.verdict_level < RED and (best is None or rep.verdict_level < best.verdict_level):
            best = rep
            if best.verdict_level == 0:
                break
        if n >= tries:
            break
    return best


def join_to_path(start: Pose, stroke: PathPlan, car: CarLimits, area: tuple[float, float]) -> tuple[PathPlan, float] | None:
    """Lead the car from its pose onto a drawn path.

    Returns the combined path and the length of the added connection; None when no connection is
    drivable. The connection may join a little after the beginning of the drawing: people start
    drawing at the car's nose, and the car cannot move sideways."""
    rl, rr = _radii(car)
    cands = []
    for sj in np.arange(0.0, min(0.45, 0.6 * stroke.length) + 1e-9, 0.03):
        goal = stroke.pose_at(float(sj))
        for ln, segs in _words(start, goal, rl, rr, 3):
            cands.append((ln + 0.5 * sj, ln, float(sj), segs))
    cands.sort(key=lambda c: c[0])
    for _, ln, sj, segs in cands[:80]:
        head = trace(start, segs, rl, rr)
        if len(head) < 3 or not _stays_in(head, area, car.vehicle.width / 2):
            continue
        rest = stroke.xy[stroke.s > sj + 1e-9]
        joined = resample(np.vstack([head, rest]) if len(rest) else head)
        rounded = smooth(joined, JOIN_SIGMA_M)
        # round the connection and a little of the drawing after the join, not the whole drawing
        s = DS * np.arange(len(joined))
        w = np.clip((ln + 0.06 - s) / 0.04, 0.0, 1.0)[:, None]
        plan = PathPlan(resample(w * rounded + (1 - w) * joined))
        rep = check_path(plan, car, start, area)
        if (rep.level[plan.s <= ln + 0.05] < RED).all():
            return plan, ln
    return None
