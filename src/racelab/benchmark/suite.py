"""Deterministic scenario suites and the controller ranking policy.

Suites (seeds never overlap):
  * ``tuning``  - seeds 0..N-1, the only scenarios a tuner may see;
  * ``heldout`` - seeds 10_000.., used once for the reported benchmark.

Each scenario randomises what we do not know about the real car and track (all ranges
ASSUMPTION, chosen to bracket the PROVISIONAL values): track shape/width/colours, video
and actuator latency, error of the latency *estimate* given to the controller, steering
full-scale (asymmetric), trim offset, top speed, throttle dead-zone, motor lag,
understeer, frame drops and the start position. Controllers keep their nominal model.

A *race* is 60 s from a standing start (assignment: >= 1 valid lap < 60 s). It ends early
on a lane departure or a safety fault. A race is *clean* if it has >= 1 lap, no
departure and no safety fault.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass

import numpy as np

from racelab.perception.camera import CameraModel
from racelab.simulation.env import SimConfig, SimEnv
from racelab.simulation.render import CameraArtifacts
from racelab.simulation.track import GeneratorParams, TrackStyle, generate
from racelab.simulation.vehicle import VehicleParams

RACE_S = 60.0
SUITE_OFFSETS = {"tuning": 0, "heldout": 10_000}


@dataclass(frozen=True)
class Scenario:
    suite: str
    seed: int
    track_width: float
    random_style: bool
    video_latency: float
    actuator_latency: float
    latency_estimate_factor: float
    steer_left_deg: float
    steer_right_deg: float
    steer_offset_deg: float
    v_max: float
    dead_zone: float
    speed_tau_up: float
    understeer: float
    frame_drop: float
    s0_frac: float
    track_file: str | None = None   # fixed Track Studio track; None = procedural track per seed

    def build(self, camera: CameraModel, cv_threads: int = 1) -> tuple[SimEnv, float]:
        """Returns the env and the latency estimate the controller is told (s)."""
        rng = np.random.default_rng(self.seed + 7)
        style = TrackStyle.random(rng) if self.random_style else TrackStyle()
        if self.track_file:
            from racelab.track_studio.spec import TrackSpec
            spec = TrackSpec.load(self.track_file)
            if self.random_style:
                spec.style = style
            track = spec.to_track()     # its own width (track_width is ignored)
        else:
            track = generate(self.seed, GeneratorParams(width=self.track_width), style=style)
        vp = VehicleParams(steer_full_left_deg=self.steer_left_deg, steer_full_right_deg=self.steer_right_deg,
                           steer_offset_deg=self.steer_offset_deg, v_max=self.v_max,
                           throttle_dead_zone=self.dead_zone, speed_tau_up=self.speed_tau_up,
                           understeer=self.understeer, actuator_latency=self.actuator_latency)
        cfg = SimConfig(video_latency=self.video_latency, frame_drop_prob=self.frame_drop,
                        cv_threads=cv_threads)
        env = SimEnv(track, camera, vehicle=vp, config=cfg, artifacts=CameraArtifacts(), seed=self.seed)
        return env, self.video_latency * self.latency_estimate_factor

    def to_dict(self) -> dict:
        return asdict(self)


def make_suite(name: str, n: int, track_file: str | None = None) -> list[Scenario]:
    """``track_file``: keep one Track Studio track and randomise everything else (car,
    latency, colours, start position) - e.g. the class mat."""
    base = SUITE_OFFSETS[name]
    out = []
    for i in range(n):
        seed = base + i
        r = np.random.default_rng(seed)
        out.append(Scenario(
            suite=name, seed=seed,
            track_width=float(r.uniform(0.12, 0.16)),   # measured 0.12-0.16 m
            random_style=bool(r.random() < 0.5),
            video_latency=float(r.uniform(0.08, 0.30)),
            actuator_latency=float(r.uniform(0.02, 0.06)),
            latency_estimate_factor=float(r.uniform(0.8, 1.2)),
            steer_left_deg=float(r.uniform(20, 30)),
            steer_right_deg=float(r.uniform(20, 30)),
            steer_offset_deg=float(r.uniform(-2, 2)),
            v_max=float(0.83 * r.uniform(0.85, 1.15)),
            dead_zone=float(r.uniform(0.05, 0.12)),
            speed_tau_up=float(r.uniform(0.15, 0.35)),
            understeer=float(r.uniform(0.2, 0.8)),
            frame_drop=float(r.uniform(0.0, 0.05)),
            s0_frac=float(r.uniform(0, 1)),
            track_file=None if track_file is None else str(track_file),
        ))
    return out


# ---------------------------------------------------------------------- metrics
@dataclass
class ControllerScore:
    controller: str
    episodes: int
    safety_violations: int        # safety faults (stale frame, NaN, deadline) - must be 0
    lane_retention: float         # fraction of races without a departure
    clean_rate: float             # >= 1 lap, no departure, no fault
    first_lap_success: float      # first lap completed (valid) within 60 s
    valid_laps_per_60s: float     # mean
    best_lap_s: float             # mean of per-race best laps (races with a lap)
    deadline_miss_rate: float     # perception + control > budget
    complexity: int

    def key(self) -> tuple:
        """Lexicographic ranking key (smaller is better) - PROJECT_PLAN policy."""
        return (self.safety_violations, -round(self.lane_retention, 4), -round(self.first_lap_success, 4),
                -round(self.valid_laps_per_60s, 3), round(self.best_lap_s, 2) if math.isfinite(self.best_lap_s) else 1e9,
                round(self.deadline_miss_rate, 4), self.complexity)


def score(controller: str, complexity: int, results: list[dict], budget_ms: float = 50.0) -> ControllerScore:
    n = len(results)
    viol = sum(r["extra"]["safety_faults"] for r in results)
    retained = sum(1 for r in results if r["departures"] == 0)
    clean = sum(1 for r in results if r["laps"] >= 1 and r["departures"] == 0 and r["extra"]["safety_faults"] == 0)
    first = sum(1 for r in results if r["laps"] >= 1 and r["lap_times"][0] <= RACE_S)
    laps = [r["laps"] for r in results]
    best = [min(r["lap_times"]) for r in results if r["lap_times"]]
    miss = sum(r["extra"].get("deadline_misses", 0) for r in results)
    frames = sum(max(1, r["extra"].get("control_cycles", 1)) for r in results)
    return ControllerScore(controller, n, viol, retained / n, clean / n, first / n,
                           float(np.mean(laps)) if laps else 0.0,
                           float(np.mean(best)) if best else float("inf"), miss / frames, complexity)


def rank(scores: list[ControllerScore]) -> list[ControllerScore]:
    return sorted(scores, key=lambda s: s.key())
