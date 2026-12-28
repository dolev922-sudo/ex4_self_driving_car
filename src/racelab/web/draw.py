"""Draw & Drive page and planning API (extension stage E1: simulation only, no car, no camera).

    GET  /draw                 page
    GET  /api/draw/meta        drive area, car size, turning limits, default start
    POST /api/draw/stroke      {points, start, ...} -> joined to the car, checked
    POST /api/draw/target      {x, y, start, ...}   -> quickest drivable path to a point
    POST /api/draw/fix         {path, start, ...}   -> nearby path the car can follow
    POST /api/draw/simulate    {path, start, ...}   -> check + nine simulated drives

Common optional fields: ``area`` [w, h] in metres and ``v_cap`` in m/s. Coordinates are metres on
the drive area (x right, y up). Handlers are plain functions, so FastAPI runs them in worker
threads; a lock keeps planning to one request at a time.
"""

from __future__ import annotations

import math
import threading
from pathlib import Path
from typing import Callable

import numpy as np
from fastapi import APIRouter, Body, HTTPException
from fastapi.responses import FileResponse

from racelab.drawdrive.check import RED, PathReport, check_path
from racelab.drawdrive.connect import connect_to_target, join_to_path
from racelab.drawdrive.fix import fix_path
from racelab.drawdrive.limits import CarLimits
from racelab.drawdrive.path import STROKE_SIGMA_M, PathPlan, Pose
from racelab.drawdrive.preview import Preview, preview

STATIC = Path(__file__).resolve().parent / "static"
MAX_POINTS = 6000
MAX_LENGTH_M = 12.0
AREA_RANGE = (0.4, 5.0)
SPEEDS = (0.12, 0.15, 0.20)


def num(v, name: str) -> float:
    try:
        f = float(v)
    except (TypeError, ValueError) as e:
        raise HTTPException(400, f"{name} must be a number") from e
    if not math.isfinite(f):
        raise HTTPException(400, f"{name} must be finite")
    return f


def points(body: dict, key: str) -> np.ndarray:
    raw = body.get(key)
    if not isinstance(raw, list) or not 2 <= len(raw) <= MAX_POINTS:
        raise HTTPException(400, f"{key} must be a list of 2 to {MAX_POINTS} points")
    try:
        p = np.asarray(raw, dtype=np.float64)
    except (TypeError, ValueError) as e:
        raise HTTPException(400, f"{key} must contain [x, y] pairs") from e
    if p.ndim != 2 or p.shape[1] != 2 or not np.isfinite(p).all() or np.abs(p).max() > 2 * AREA_RANGE[1]:
        raise HTTPException(400, f"{key} must contain finite [x, y] pairs in metres")
    if np.hypot(*np.diff(p, axis=0).T).sum() > MAX_LENGTH_M:
        raise HTTPException(400, f"path longer than {MAX_LENGTH_M:.0f} m")
    return p


def _json(rep: PathReport, pv: Preview | None = None, **extra) -> dict:
    out = {
        "path": rep.plan.xy.round(6).tolist(), "level": rep.level.tolist(), "verdict": rep.verdict,
        "length_m": round(rep.plan.length, 3), "time_s": round(rep.time_s, 1),
        "checks": [{"name": c.name, "ok": c.ok, "severity": c.severity, "message": c.message, "where": c.where}
                   for c in rep.checks],
        "simulated": pv is not None, **extra}
    if pv is not None:
        out["time_range_s"] = [round(t, 1) for t in pv.time_range_s]
        out["drive"] = {"nominal": pv.nominal.poses.round(4).tolist(),
                        "varied": [d.poses[::2, 1:3].round(4).tolist() for d in pv.varied],
                        "succeeded": sum(d.ok_flag for d in [pv.nominal] + pv.varied), "runs": 1 + len(pv.varied)}
    return out


def create_draw_router(busy: Callable[[], bool] = lambda: False, car: CarLimits | None = None) -> APIRouter:
    r = APIRouter()
    car = car or CarLimits.load()
    lock = threading.Lock()

    def common(body: dict) -> tuple[Pose, tuple[float, float], float]:
        if busy():
            raise HTTPException(409, "planning is paused while the car drives")
        area = car.params.area_m
        if body.get("area") is not None:
            a = body["area"]
            if not isinstance(a, list) or len(a) != 2:
                raise HTTPException(400, "area must be [width, height]")
            area = (num(a[0], "area"), num(a[1], "area"))
            if not all(AREA_RANGE[0] <= v <= AREA_RANGE[1] for v in area):
                raise HTTPException(400, f"area sides must be {AREA_RANGE[0]} to {AREA_RANGE[1]} m")
        st = body.get("start")
        if st is None:
            start = car.start_pose(area)
        elif isinstance(st, dict):
            start = Pose(*(num(st.get(k), f"start.{k}") for k in ("x", "y", "yaw")))
            if max(abs(start.x), abs(start.y)) > 2 * AREA_RANGE[1]:
                raise HTTPException(400, "start is too far from the drive area")
        else:
            raise HTTPException(400, "start must be {x, y, yaw}")
        v = car.params.v_cap_mps if body.get("v_cap") is None else num(body["v_cap"], "v_cap")
        if not car.params.v_min_mps <= v <= max(SPEEDS):
            raise HTTPException(400, f"v_cap must be {car.params.v_min_mps} to {max(SPEEDS)} m/s")
        return start, area, v

    def path_of(body: dict) -> PathPlan:
        try:
            return PathPlan(points(body, "path"))      # already sampled by this server
        except ValueError as e:
            raise HTTPException(400, str(e)) from e

    @r.get("/draw")
    def page():
        return FileResponse(STATIC / "draw.html")

    @r.get("/api/draw/meta")
    def meta():
        p, v, st = car.params, car.vehicle, car.start_pose(car.params.area_m)
        return {"area": list(p.area_m), "start": {"x": st.x, "y": st.y, "yaw": st.yaw},
                "car": {"length": v.length, "width": v.width, "rear_overhang": v.rear_overhang},
                "speeds": list(SPEEDS), "v_cap": p.v_cap_mps,
                "min_radius": {"left": round(car.min_radius(True), 3), "right": round(car.min_radius(False), 3)},
                "green_radius": {"left": round(p.radius_margin * car.min_radius(True), 3),
                                 "right": round(p.radius_margin * car.min_radius(False), 3)}}

    @r.post("/api/draw/stroke")
    def stroke(body: dict = Body(...)):
        start, area, v = common(body)
        pts = points(body, "points")
        try:
            drawn = PathPlan.from_points(pts, STROKE_SIGMA_M)
        except ValueError as e:
            raise HTTPException(400, str(e)) from e
        with lock:
            j = join_to_path(start, drawn, car, area)
            rep = check_path(j[0] if j else drawn, car, start, area, v)
        for c in rep.checks:
            if c.name == "start" and not c.ok:
                c.message = "The car cannot get onto this path from where it stands"
        return _json(rep, connection_m=round(j[1], 3) if j else None)

    @r.post("/api/draw/target")
    def target(body: dict = Body(...)):
        start, area, v = common(body)
        x, y = num(body.get("x"), "x"), num(body.get("y"), "y")
        if not (0 <= x <= area[0] and 0 <= y <= area[1]):
            raise HTTPException(400, "the target is outside the drive area")
        with lock:
            rep = connect_to_target(start, x, y, car, area, v)
        if rep is None:
            raise HTTPException(422, "The car cannot reach this point from where it stands: not enough room to turn")
        return _json(rep)

    @r.post("/api/draw/fix")
    def fix(body: dict = Body(...)):
        start, area, v = common(body)
        plan = path_of(body)
        with lock:
            f = fix_path(plan, car, start, area, v)
        if f.report is None:
            raise HTTPException(422, f.message)
        return _json(f.report, shift_m=round(f.shift_m, 4), message=f.message)

    @r.post("/api/draw/simulate")
    def simulate_(body: dict = Body(...)):
        start, area, v = common(body)
        plan = path_of(body)
        with lock:
            rep = check_path(plan, car, start, area, v)
            if rep.verdict_level >= RED:                # nothing to drive
                return _json(rep)
            pv = preview(rep, car, start, area)
        for d in [pv.nominal] + pv.varied:
            d.ok_flag = d.ok(car)
        return _json(rep, pv)

    return r
