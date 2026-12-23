"""Parallel benchmark evaluation and random-search tuning (stand-in for Optuna, which is
not installed; same role: the "training mechanism" for classical controllers).

The tuner only ever evaluates ``tuning`` scenarios; the held-out suite is evaluated once
per final configuration.
"""

from __future__ import annotations

import json
import os
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, field, fields, replace
from pathlib import Path

import numpy as np

from racelab.benchmark.suite import RACE_S, ControllerScore, Scenario, rank, score
from racelab.controllers.base import ControllerParams, NominalModel
from racelab.controllers.classical import CONTROLLERS, MPCGains, PIDGains, PPGains

ROOT = Path(__file__).resolve().parents[3]
CAMERA = ROOT / "configs" / "camera" / "xk6401_provisional.json"
from racelab.controllers.arc import ArcGains  # noqa: E402

GAINS = {"pure_pursuit": PPGains, "pid": PIDGains, "mpc": MPCGains, "arc": ArcGains}


@dataclass
class ControllerSpec:
    name: str
    params: dict = field(default_factory=dict)   # ControllerParams overrides (not model)
    gains: dict = field(default_factory=dict)

    def build(self, latency_estimate: float, camera_ahead: float):
        cp = ControllerParams(**self.params)
        cp = replace(cp, video_latency_s=latency_estimate, model=NominalModel(camera_ahead_m=camera_ahead))
        if self.name == "learned":                 # M7: gains = {"weights": "models/driving/x.npz"}
            from racelab.controllers.learned import LearnedController
            w = Path(self.gains["weights"])
            return LearnedController(cp, w if w.is_absolute() else ROOT / w)
        return CONTROLLERS[self.name](cp, GAINS[self.name](**self.gains))

    @property
    def complexity(self) -> int:
        if self.name == "learned":
            return 4
        return CONTROLLERS[self.name].complexity


def run_one(spec: ControllerSpec, sc: Scenario, race_s: float = RACE_S, video: str | None = None) -> dict:
    import cv2

    from racelab.perception.camera import CameraModel
    from racelab.simulation.runner import run_episode
    cv2.setNumThreads(1)
    cam = CameraModel.load(CAMERA)
    env, lat_est = sc.build(cam)
    ctrl = spec.build(lat_est, cam.camera_ahead_of_rear_axle_m)
    if os.environ.get("RACELAB_CTRL_PARAMS"):          # benchmark --controller-param
        for item in os.environ["RACELAB_CTRL_PARAMS"].split(","):
            k, v = item.split("=")
            cur = getattr(ctrl.p, k)
            setattr(ctrl.p, k, (v in ("1", "true", "True")) if isinstance(cur, bool) else type(cur)(float(v)))
        ctrl.reset()
    dp = None
    if os.environ.get("RACELAB_DET_PARAMS"):           # benchmark --det-param
        from racelab.perception.classical import DetectorParams
        dp = DetectorParams(work_width=env.cfg.width)
        for item in os.environ["RACELAB_DET_PARAMS"].split(","):
            k, v = item.split("=")
            cur = getattr(dp, k)
            setattr(dp, k, (v in ("1", "true", "True")) if isinstance(cur, bool) else type(cur)(float(v)))
    r = run_episode(env, max_time=race_s, stop_on_departure=True, target_laps=None, controller=ctrl, det_params=dp,
                    max_throttle=1.0, s0=sc.s0_frac * env.track.length, assumed_video_latency=lat_est,
                    video_path=video)
    d = asdict(r)
    d["scenario"] = sc.to_dict()
    d["controller"] = spec.name
    return d


def _run_star(args):
    return run_one(*args)


def evaluate(spec: ControllerSpec, scenarios: list[Scenario], workers: int | None = None,
             race_s: float = RACE_S) -> tuple[ControllerScore, list[dict]]:
    workers = workers or max(1, min(len(scenarios), (os.cpu_count() or 4) // 2))
    with ProcessPoolExecutor(workers) as ex:
        results = list(ex.map(_run_star, [(spec, sc, race_s) for sc in scenarios]))
    return score(spec.name, spec.complexity, results), results


# ---------------------------------------------------------------------- tuning
SEARCH_SPACE = {
    "pure_pursuit": {"gains": {"lookahead_m": (0.065, 0.16), "lookahead_per_mps": (0.0, 0.25)}},
    "pid": {"gains": {"preview_m": (0.04, 0.13), "kp": (2.0, 14.0), "kd": (0.0, 0.6),
                      "k_heading": (0.0, 1.2), "ki": (0.0, 20.0)}},
    "mpc": {"gains": {"q_lat": (50.0, 2000.0), "q_head": (0.0, 20.0), "r_rate": (0.1, 5.0),
                      "horizon": (8, 20)}},
}
SHARED_SPACE = {"v_cap_mps": (0.30, 0.70), "a_lat_max": (0.8, 3.0), "latency_speed_k": (0.05, 0.16)}


def tuning_objective(s: ControllerScore) -> float:
    """Scalar version of the ranking policy for the search (higher is better)."""
    return (-1000.0 * s.safety_violations + 100.0 * s.lane_retention + 20.0 * s.first_lap_success
            + s.valid_laps_per_60s)


def sample(name: str, rng: np.random.Generator) -> ControllerSpec:
    def draw(lo, hi):
        return int(rng.integers(lo, hi + 1)) if isinstance(lo, int) and isinstance(hi, int) else float(rng.uniform(lo, hi))
    gains = {k: draw(*v) for k, v in SEARCH_SPACE[name]["gains"].items()}
    params = {k: draw(*v) for k, v in SHARED_SPACE.items()}
    return ControllerSpec(name, params, gains)


def tune(name: str, scenarios: list[Scenario], budget: int, seed: int = 0, race_s: float = 30.0,
         log: Path | None = None) -> tuple[ControllerSpec, list[dict]]:
    """Random search; the default configuration is always candidate 0."""
    rng = np.random.default_rng(seed)
    cands = [ControllerSpec(name)] + [sample(name, rng) for _ in range(budget - 1)]
    jobs = [(c, sc, race_s) for c in cands for sc in scenarios]
    workers = max(1, (os.cpu_count() or 4) // 2)
    with ProcessPoolExecutor(workers) as ex:
        res = list(ex.map(_run_star, jobs))
    history = []
    k = len(scenarios)
    for i, c in enumerate(cands):
        s = score(name, c.complexity, res[i * k:(i + 1) * k])
        history.append({"spec": asdict(c), "score": asdict(s), "objective": tuning_objective(s)})
    best = max(range(len(cands)), key=lambda i: history[i]["objective"])
    if log:
        log.write_text(json.dumps(history, indent=2, default=str))
    return cands[best], history


def scores_table(scores: list[ControllerScore]) -> str:
    rows = ["| rank | controller | safety viol. | lane retention | clean races | first-lap success | valid laps / 60 s | mean best lap (s) | deadline miss |",
            "|---|---|---|---|---|---|---|---|---|"]
    for i, s in enumerate(rank(scores), 1):
        rows.append(f"| {i} | {s.controller} | {s.safety_violations} | {100 * s.lane_retention:.1f} % | "
                    f"{100 * s.clean_rate:.1f} % | {100 * s.first_lap_success:.1f} % | {s.valid_laps_per_60s:.2f} | "
                    f"{s.best_lap_s:.2f} | {100 * s.deadline_miss_rate:.2f} % |")
    return "\n".join(rows)


__all__ = ["ControllerSpec", "evaluate", "tune", "run_one", "scores_table", "fields", "time"]
