"""Simulated drive along a path: the real follower on the measured vehicle model (design 5.6).

One nominal run and eight varied runs. The result can only make a verdict stricter: necessary,
not sufficient (the simulator did not reproduce the real failures on the U track, D-059).
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, replace

import numpy as np

from racelab.controllers.base import NominalModel
from racelab.controllers.path_follower import FollowerParams, PathFollower
from racelab.drawdrive.check import RED, YELLOW, PathReport
from racelab.drawdrive.limits import CarLimits
from racelab.drawdrive.path import Pose
from racelab.simulation.vehicle import Vehicle
from racelab.track_studio.feasibility import Check

DT = 0.005              # physics step (s)
CONTROL_STEPS = 7       # one pose every 35 ms (~29 Hz)


@dataclass(frozen=True)
class Variation:
    """How a run differs from the nominal car (all ASSUMPTION)."""

    name: str = "nominal"
    lock_left: float = 1.0
    lock_right: float = 1.0
    understeer: float = 1.0
    speed: float = 1.0
    latency_s: float | None = None
    dx: float = 0.0          # start offset to the left (m)
    dyaw_deg: float = 0.0
    noise: float = 1.0


VARIATIONS = (
    Variation("weaker steering", lock_left=0.93, lock_right=0.93, understeer=1.1),
    Variation("stronger steering", lock_left=1.08, lock_right=1.08),
    Variation("weak battery", speed=0.8),
    Variation("fresh battery", speed=1.2),
    Variation("slow camera", latency_s=0.25),
    Variation("start left", dx=0.006, dyaw_deg=4.0),
    Variation("start right", dx=-0.006, dyaw_deg=-4.0),
    Variation("weak battery, weaker steering", lock_left=0.95, lock_right=0.95, speed=0.8, noise=2.0),
)


@dataclass
class Drive:
    name: str
    poses: np.ndarray        # (N,4): t, x, y, yaw at ~29 Hz
    finished: bool
    max_error_m: float
    end_error_m: float
    min_room_m: float
    time_s: float
    ok_flag: bool = False

    def ok(self, car: CarLimits) -> bool:
        return self.finished and self.min_room_m >= 0 and self.max_error_m <= car.params.max_path_error_m


def simulate(rep: PathReport, car: CarLimits, start: Pose, area: tuple[float, float],
             var: Variation = Variation(), seed: int = 0, dt: float = DT) -> Drive:
    plan, vp = rep.plan, car.vehicle
    real = replace(vp, steer_full_left_deg=vp.steer_full_left_deg * var.lock_left,
                   steer_full_right_deg=vp.steer_full_right_deg * var.lock_right,
                   understeer=vp.understeer * var.understeer, v_max=vp.v_max * var.speed)
    veh = Vehicle(real)
    c, s = math.cos(start.yaw), math.sin(start.yaw)
    veh.reset(start.x - var.dx * s, start.y + var.dx * c, start.yaw + math.radians(var.dyaw_deg))
    model = NominalModel.from_vehicle(vp, 0.0)
    fol = PathFollower(plan.xy, plan.s, plan.heading, plan.curvature, rep.speed, model,
                       FollowerParams(steer_lag_s=vp.steer_tau, actuator_latency_s=vp.actuator_latency),
                       v_start=car.params.v_min_mps)
    latency = car.params.overhead_latency_s if var.latency_s is None else var.latency_s
    believed = car.params.overhead_latency_s         # the follower only knows the measured value
    rng = np.random.default_rng(seed)
    t_max = 2.5 * rep.time_s + 4.0
    seen: deque = deque()                             # measured poses not delivered yet
    hist: deque = deque(maxlen=8)                     # delivered (t_capture, x, y) for the speed
    out, t, done_t, k = [], 0.0, None, 0
    last = None
    noise = rng.normal(0, 1, (int(t_max / (DT * CONTROL_STEPS)) + 5, 3)) * var.noise
    while t < t_max:
        st = veh.state
        out.append((t, st.x, st.y, st.yaw))
        nx, ny, na = noise[k]
        k += 1
        seen.append((t, st.x + 0.0015 * nx, st.y + 0.0015 * ny, st.yaw + math.radians(1.0) * na))
        while seen and seen[0][0] + latency <= t + 1e-9:
            last = seen.popleft()
            hist.append(last)
        if last is not None:
            v = 0.0
            if len(hist) >= 4:
                a, b = hist[0], hist[-1]
                v = math.hypot(b[1] - a[1], b[2] - a[2]) / max(1e-6, b[0] - a[0])
            f = fol.step(last[1], last[2], last[3], v, last[0] + (latency - believed), t)
            veh.command(f.command)
            fol.note_applied(t, f.command)
            if f.done and done_t is None:
                done_t = t
        for _ in range(int(round(CONTROL_STEPS * DT / dt))):
            veh.step(dt)
        t += DT * CONTROL_STEPS
        if done_t is not None and (veh.state.v < 0.004 or t - done_t > 2.0):
            break
    st = veh.state
    out.append((t, st.x, st.y, st.yaw))
    p = np.asarray(out)
    # path error in driving order (the path may cross itself): nearest point near the progress
    err, i = 0.0, 0
    xy, n = plan.xy, len(plan.xy)
    win = max(4, int(0.08 / (plan.length / (n - 1))))
    for q in p[:, 1:3]:
        seg = xy[max(0, i - 4):i + win]
        d2 = ((seg - q) ** 2).sum(1)
        j = int(np.argmin(d2))
        i = max(i, max(0, i - 4) + j)
        err = max(err, float(math.sqrt(d2[j])))
    end = float(np.hypot(*(p[-1, 1:3] - xy[-1])))
    room = float(car.room(p[:, 1], p[:, 2], p[:, 3], area).min())
    return Drive(var.name, p, done_t is not None, err, end, room, float(p[-1, 0]))


@dataclass
class Preview:
    nominal: Drive
    varied: list[Drive]
    level: int
    time_range_s: tuple[float, float]


def _why(d: Drive, car: CarLimits) -> str:
    if d.min_room_m < 0:
        return f"leaves the drive area by {-100 * d.min_room_m:.1f} cm"
    if not d.finished:
        return "does not reach the end"
    return f"drifts {100 * d.max_error_m:.1f} cm off the path"


def preview(rep: PathReport, car: CarLimits, start: Pose, area: tuple[float, float]) -> Preview:
    """Drive the path nine times; adds one check to the report and may raise its verdict."""
    nom = simulate(rep, car, start, area)
    varied = [simulate(rep, car, start, area, v, seed=i + 1) for i, v in enumerate(VARIATIONS)]
    bad = [d for d in varied if not d.ok(car)]
    if not nom.ok(car):
        level, chk = RED, Check("simulated_drive", False, "error", nom.max_error_m, car.params.max_path_error_m,
                                f"In the simulated drive the car {_why(nom, car)}")
    elif bad:
        level, chk = YELLOW, Check("simulated_drive", False, "warn", float(len(bad)), 0.0,
                                   f"{len(varied) + 1 - len(bad)} of {len(varied) + 1} simulated drives succeed; "
                                   f"with {bad[0].name} the car {_why(bad[0], car)}")
    else:
        level, chk = 0, Check("simulated_drive", True, "error", nom.max_error_m, car.params.max_path_error_m,
                              f"All {len(varied) + 1} simulated drives stay within "
                              f"{100 * max(d.max_error_m for d in [nom] + varied):.1f} cm of the path")
    rep.checks = [c for c in rep.checks if c.name != "simulated_drive"] + [chk]
    rep.checks.sort(key=lambda c: (c.ok, c.severity != "error"))
    rep.extra_level = max(rep.extra_level, level)
    times = [d.time_s for d in [nom] + varied if d.finished] or [nom.time_s]
    return Preview(nom, varied, level, (min(times), max(times)))
