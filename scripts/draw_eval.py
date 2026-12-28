"""Draw-and-Drive stage E1 acceptance batch (simulator only; PROJECT_PLAN, stage E1).

    python scripts/draw_eval.py [--n 200] [--seed 9000] [--json out.json]

1. Random paths: verdicts, and every path shown green is driven again by an independent check
   (2x finer physics step, other noise). Also reports what the geometric check alone would miss.
2. 'Fix it' on moderately infeasible drawings (worst turn 0.4-1.0 x the minimum radius, body at
   most 5 cm outside).
3. Timing of the quick check, the simulated check and 'Fix it'.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from collections import Counter
from multiprocessing import Pool

import _bootstrap  # noqa: F401
import numpy as np

from racelab.drawdrive.check import RED, check_path
from racelab.drawdrive.connect import join_to_path
from racelab.drawdrive.fix import fix_path
from racelab.drawdrive.limits import CarLimits
from racelab.drawdrive.path import STROKE_SIGMA_M, PathPlan, Pose
from racelab.drawdrive.preview import Variation, preview, simulate


def random_drawing(rng: np.random.Generator, area: tuple[float, float]) -> tuple[Pose, np.ndarray]:
    """A car somewhere on the area and a hand-like stroke that begins at its nose."""
    w, h = area
    start = Pose(rng.uniform(0.1, w - 0.1), rng.uniform(0.1, h - 0.1), 0.0)
    to_mid = math.atan2(h / 2 - start.y, w / 2 - start.x)
    start = Pose(start.x, start.y, to_mid + rng.normal(0, 0.6))
    p = np.array([start.x + 0.05 * math.cos(start.yaw), start.y + 0.05 * math.sin(start.yaw)])
    a, pts = start.yaw, [p]
    for _ in range(int(rng.integers(2, 7))):
        a += rng.normal(0, 0.8)
        q = pts[-1] + rng.uniform(0.12, 0.35) * np.array([math.cos(a), math.sin(a)])
        q = np.clip(q, 0.02, [w - 0.02, h - 0.02])
        if np.hypot(*(q - pts[-1])) < 0.04:
            a += 1.5
            continue
        a = math.atan2(*(q - pts[-1])[::-1])
        pts.append(q)
    if len(pts) < 2:
        pts.append(p + 0.2 * np.array([math.cos(start.yaw), math.sin(start.yaw)]))
    line = PathPlan.from_points(np.array(pts), rng.uniform(0.02, 0.09)).xy
    return start, line + rng.normal(0, 0.0006, line.shape)       # mouse jitter


def _shape_ok(plan: PathPlan, car: CarLimits, area) -> bool:
    """Moderately infeasible (see the module text)."""
    v = car.params.v_min_mps
    k = max(plan.curvature.max() / car.max_curvature(True, v), -plan.curvature.min() / car.max_curvature(False, v))
    return k <= 2.5 and car.room(plan.xy[:, 0], plan.xy[:, 1], plan.heading, area).min() >= -0.05


def _prepare(start, pts, car, area):
    stroke = PathPlan.from_points(pts, STROKE_SIGMA_M)
    j = join_to_path(start, stroke, car, area)
    plan = j[0] if j else stroke
    return plan, check_path(plan, car, start, area)


def work(job: tuple[int, int]) -> dict:
    """One worker: its own seed, n random paths and n moderately infeasible drawings."""
    seed, n = job
    car = CarLimits.load()
    area, rng = car.params.area_m, np.random.default_rng(seed)
    r = {"verdicts": Counter(), "geo_green": 0, "geo_green_fails": 0, "green_fails": 0, "fixed_green": 0, "fixed_green_fails": 0, "fix": Counter(), "why": Counter(), "shifts": []}
    n_done = n_mod = 0
    for _ in range(40 * n):
        if n_done >= n and n_mod >= n:
            break
        start, pts = random_drawing(rng, area)
        plan, rep = _prepare(start, pts, car, area)
        geometric = rep.verdict_level
        if n_done < n:
            n_done += 1
            if geometric < RED:
                pv = preview(rep, car, start, area)
                if geometric == 0:
                    r["geo_green"] += 1
                    r["geo_green_fails"] += not pv.nominal.ok(car)
            r["verdicts"][rep.verdict] += 1
            if rep.verdict == "green":
                r["green_fails"] += not simulate(rep, car, start, area, Variation(), seed=10_000 + n_done, dt=0.0025).ok(car)
        if geometric == RED and n_mod < n and _shape_ok(plan, car, area):
            n_mod += 1
            f = fix_path(plan, car, start, area)
            if f.report is None:
                r["fix"]["none"] += 1
                r["why"][f.message.split(".")[0][:70]] += 1
                continue
            preview(f.report, car, start, area)
            r["fix"][f.report.verdict] += 1
            if f.report.verdict == "green":
                r["fixed_green"] += 1
                r["fixed_green_fails"] += not simulate(f.report, car, start, area, Variation(), seed=20_000 + n_mod, dt=0.0025).ok(car)
            r["shifts"].append(f.shift_m)
    r["fix_n"] = n_mod
    return r


def timing(seed: int, n: int = 40) -> dict:
    """Measured alone, in one process, as the web page uses it."""
    car = CarLimits.load()
    area, rng = car.params.area_m, np.random.default_rng(seed)
    t = {"quick_check": [], "simulated_check": [], "fix": []}

    def timed(key, fn):
        t0 = time.perf_counter()
        out = fn()
        t[key].append(1000 * (time.perf_counter() - t0))
        return out
    while min(len(t["simulated_check"]), len(t["fix"])) < n:
        start, pts = random_drawing(rng, area)
        plan, rep = timed("quick_check", lambda: _prepare(start, pts, car, area))
        if rep.verdict_level == RED:
            if len(t["fix"]) >= n or not _shape_ok(plan, car, area):
                continue
            rep = timed("fix", lambda: fix_path(plan, car, start, area)).report
        if rep is not None:
            timed("simulated_check", lambda: preview(rep, car, start, area))
    return {k: {"median": round(float(np.median(v)), 1), "p95": round(float(np.percentile(v, 95)), 1),
                "max": round(max(v), 1), "n": len(v)} for k, v in t.items()}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--n", type=int, default=200)
    ap.add_argument("--seed", type=int, default=9000)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--json", default=None)
    a = ap.parse_args()
    jobs = [(a.seed + i, a.n // a.workers + (i < a.n % a.workers)) for i in range(a.workers)]
    with Pool(a.workers) as pool:
        res = pool.map(work, jobs)
    tot = {k: sum((r[k] for r in res), type(res[0][k])()) for k in res[0]}
    n_fix, sh = tot["fix_n"], tot["shifts"]
    out = {"seed": a.seed, "paths": sum(tot["verdicts"].values()), "verdicts": dict(tot["verdicts"]),
           "green_failing_independent_drive": f"{tot['green_fails']}/{tot['verdicts']['green']}",
           "fixed_green_failing_independent_drive": f"{tot['fixed_green_fails']}/{tot['fixed_green']}",
           "geometric_green_failing_nominal_drive": f"{tot['geo_green_fails']}/{tot['geo_green']}",
           "fix": {"drawings": n_fix, **tot["fix"], "success_pct": round(100 * (n_fix - tot["fix"]["none"]) / max(1, n_fix), 1),
                   "shift_cm_median_p95": [round(100 * float(np.percentile(sh, q)), 1) for q in (50, 95)] if sh else None,
                   "failures": dict(tot["why"])},
           "ms": timing(a.seed + 500)}
    print(json.dumps(out, indent=1))
    if a.json:
        with open(a.json, "w", encoding="utf-8") as fh:
            json.dump(out, fh, indent=1)


if __name__ == "__main__":
    main()
