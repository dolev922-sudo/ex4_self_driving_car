"""Draw-and-Drive stage E3 acceptance batch (simulator only; PROJECT_PLAN, stage E3).

    python scripts/drive_eval.py [--n 50] [--seed 7000] [--workers 12] [--json out.json]

Random paths that the page would show green are driven through the whole chain: synthetic overhead
picture -> marker tracking -> prediction -> follower -> stop rules -> simulated car. Each drive has
its own camera latency (0.15-0.35 s, known to the session within +-0.03 s), its own car (steering
lock +-7 %, understeer +-10 %, speed +-15 %) and its own noise. The error is measured against the
simulated car's true position, which the session never sees.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from collections import Counter
from dataclasses import replace
from multiprocessing import Pool

import _bootstrap  # noqa: F401
import cv2
import numpy as np
from draw_eval import random_drawing

from racelab.drawdrive.check import RED, check_path
from racelab.drawdrive.connect import join_to_path
from racelab.drawdrive.fix import fix_path
from racelab.drawdrive.limits import CarLimits
from racelab.drawdrive.path import STROKE_SIGMA_M, PathPlan
from racelab.drawdrive.preview import preview
from racelab.live.draw_plants import DrawSimPlant
from racelab.live.draw_session import DrawSession, DrawSessionConfig, DriveRefused
from racelab.perception.camera import CameraModel
from racelab.simulation.overhead import OverheadConfig


def green_path(rng, car, area):
    """A random drawing, fixed when needed, that ends green after the simulated preview."""
    while True:
        start, pts = random_drawing(rng, area)
        stroke = PathPlan.from_points(pts, STROKE_SIGMA_M)
        j = join_to_path(start, stroke, car, area)
        plan = j[0] if j else stroke
        rep = check_path(plan, car, start, area)
        if rep.verdict_level == RED:
            rep = fix_path(plan, car, start, area).report
        if rep is None or rep.verdict_level > 0:
            continue
        preview(rep, car, start, area)
        if rep.verdict_level == 0:
            return start, rep


def drive(session: DrawSession, plan: PathPlan, car: CarLimits, area) -> dict:
    """Runs until the car stands; returns the true error along the path and the smallest room."""
    world, err, i, room, xy = session.plant.world, 0.0, 0, math.inf, plan.xy
    win = max(4, int(0.08 / (plan.length / (len(xy) - 1))))
    while session.supervisor.state.value == "ARMED" or world.vehicle.state.v > 0.004:
        session.cycle()
        st = world.vehicle.state
        lo = max(0, i - 4)
        d = np.hypot(*(xy[lo:i + win] - (st.x, st.y)).T)
        i = max(i, lo + int(np.argmin(d)))
        err = max(err, float(d.min()))
        room = min(room, float(car.room(st.x, st.y, st.yaw, area)[0]))
    end = math.hypot(world.vehicle.state.x - xy[-1, 0], world.vehicle.state.y - xy[-1, 1])
    return {**session.last_drive, "true_max_error_mm": 1000 * err, "true_end_error_mm": 1000 * end, "true_room_mm": 1000 * room}


def work(job: tuple[int, int]) -> list[dict]:
    cv2.setNumThreads(1)                                    # the workers already fill the processor
    seed, n = job
    rng = np.random.default_rng(seed)
    base = CarLimits.load()
    camera = CameraModel.load("configs/camera/xk6401_provisional.json")
    out = []
    for k in range(n):
        lat = rng.uniform(0.15, 0.35)
        believed = lat + rng.uniform(-0.03, 0.03)
        car = replace(base, params=replace(base.params, overhead_latency_s=believed))
        area, v = car.params.area_m, car.vehicle
        lock = rng.uniform(0.93, 1.07)
        real = replace(v, steer_full_left_deg=v.steer_full_left_deg * lock, steer_full_right_deg=v.steer_full_right_deg * lock,
                       understeer=v.understeer * rng.uniform(0.9, 1.1), v_max=v.v_max * rng.uniform(0.85, 1.15))
        start, rep = green_path(rng, car, area)
        plant = DrawSimPlant(car, camera, OverheadConfig(latency_s=lat), vehicle=real, seed=int(rng.integers(1 << 30)))
        plant.place(start.x, start.y, start.yaw)
        s = DrawSession(plant, car, DrawSessionConfig(latency_s=believed, require_page=False, record=False))
        for _ in range(30):
            s.cycle()
        info = {"seed": seed, "k": k, "latency_s": round(lat, 3), "length_m": round(rep.plan.length, 2)}
        try:
            s.go(rep.plan.xy)
        except DriveRefused as e:
            out.append({**info, "finished": False, "refused": str(e)})
            continue
        out.append({**info, **drive(s, rep.plan, car, area)})
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--n", type=int, default=50)
    ap.add_argument("--seed", type=int, default=7000)
    ap.add_argument("--workers", type=int, default=12)
    ap.add_argument("--json", default=None)
    a = ap.parse_args()
    t0 = time.perf_counter()
    jobs = [(a.seed + i, a.n // a.workers + (i < a.n % a.workers)) for i in range(a.workers)]
    with Pool(a.workers) as pool:
        runs = [r for rs in pool.map(work, jobs) for r in rs]
    drv = [r for r in runs if "refused" not in r]
    fin = [r for r in runs if r["finished"]]

    def q(key, rows):
        v = [r[key] for r in rows]
        return {"median": round(float(np.median(v)), 1), "max": round(max(v), 1)} if v else None
    out = {"seed": a.seed, "paths": len(runs), "finished": len(fin), "finished_pct": round(100 * len(fin) / len(runs), 1),
           "refused_at_go": Counter(r["refused"] for r in runs if "refused" in r),
           "stopped": Counter(r["fault_reason"] or r["end_state"] for r in drv if not r["finished"]),
           "path_error_mm": q("true_max_error_mm", drv), "end_error_mm": q("true_end_error_mm", fin),
           "smallest_room_mm": round(min(r["true_room_mm"] for r in drv), 1),
           "body_off_area": sum(r["true_room_mm"] < 0 for r in drv), "seconds": round(time.perf_counter() - t0, 1)}
    print(json.dumps(out, indent=1))
    if a.json:
        with open(a.json, "w", encoding="utf-8") as fh:
            json.dump({**out, "runs": runs}, fh, indent=1)


if __name__ == "__main__":
    main()
