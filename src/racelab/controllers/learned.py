"""Learned path-following controller (M7).

A small MLP replaces only the steering law (and scales the planned speed) inside the M4
``PathController`` pipeline, so it gets exactly what the classical controllers get: the
perceived centreline, its confidence and the controller's own clock/command history. The
confidence gate, latency compensation, speed planner limits and rate limits are shared -
the comparison with PID / MPC is about the steering law, not about extra information.

Inference is plain numpy (no torch on the live path). Weights + model card live in
``models/driving/<name>.npz`` (local) and are produced by ``racelab.training.driving``.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from racelab.controllers.base import ControllerParams, PathController, fit_path

Z_FEAT = np.array([0.06, 0.10, 0.14, 0.18, 0.22, 0.27, 0.33, 0.40, 0.48])
N_FEAT = len(Z_FEAT) + 5
DELTA_MAX = math.radians(25.0)          # output scale; the nominal model maps it to steering
SPEED_SCALE = (0.6, 1.4)


def features(x: np.ndarray, z: np.ndarray, v: float, v_max: float, last_steering: float,
             confidence: float) -> np.ndarray:
    """Fixed-size observation from a path in the (latency-compensated) rear-axle frame."""
    a, b, c = fit_path(x, z)
    z_far = float(np.max(z)) if z.size else 0.0
    zq = np.minimum(Z_FEAT, max(z_far, Z_FEAT[0]))     # do not extrapolate the quadratic far
    xq = a + b * zq + c * zq * zq
    return np.concatenate([np.clip(xq / 0.15, -4, 4),
                           [np.clip(math.atan(b), -1.5, 1.5), np.clip(c, -20, 20) / 10.0,
                            v / max(v_max, 1e-3), last_steering, confidence]]
                          ).astype(np.float32)


@dataclass
class MLPWeights:
    layers: list[tuple[np.ndarray, np.ndarray]]   # (W [out,in], b [out]); tanh hidden
    obs_mean: np.ndarray
    obs_std: np.ndarray
    meta: dict

    def __call__(self, obs: np.ndarray) -> np.ndarray:
        h = (obs - self.obs_mean) / self.obs_std
        for i, (W, b) in enumerate(self.layers):
            h = W @ h + b
            if i < len(self.layers) - 1:
                h = np.tanh(h)
        return np.tanh(h)                               # action in [-1, 1]^2

    def save(self, path: str | Path) -> None:
        arrs = {"obs_mean": self.obs_mean, "obs_std": self.obs_std}
        for i, (W, b) in enumerate(self.layers):
            arrs[f"W{i}"], arrs[f"b{i}"] = W, b
        np.savez(path, **arrs, meta=np.array(json.dumps(self.meta)))

    @classmethod
    def load(cls, path: str | Path) -> "MLPWeights":
        d = np.load(path, allow_pickle=False)
        n = sum(1 for k in d.files if k.startswith("W"))
        layers = [(d[f"W{i}"].astype(np.float32), d[f"b{i}"].astype(np.float32)) for i in range(n)]
        return cls(layers, d["obs_mean"].astype(np.float32), d["obs_std"].astype(np.float32),
                   json.loads(str(d["meta"])))


def decode_action(act: np.ndarray) -> tuple[float, float]:
    """[-1,1]^2 -> (delta rad, speed scale)."""
    delta = float(act[0]) * DELTA_MAX
    lo, hi = SPEED_SCALE
    return delta, lo + (hi - lo) * (float(act[1]) + 1) / 2


class LearnedController(PathController):
    name = "learned"
    complexity = 4

    def __init__(self, params: ControllerParams | None = None, weights: MLPWeights | str | Path | None = None) -> None:
        if weights is None:
            raise ValueError("LearnedController needs weights (models/driving/*.npz)")
        self.w = weights if isinstance(weights, MLPWeights) else MLPWeights.load(weights)
        super().__init__(params)

    def _reset_impl(self) -> None:
        self._scale = 1.0
        self._conf = 1.0

    def step(self, x_cam, z_cam, confidence, t, frame_age_s=None, turn_hint=None, road_width=None,
             centre_line=None, road_grid=None):
        self._conf = float(confidence)
        return super().step(x_cam, z_cam, confidence, t, frame_age_s, turn_hint, road_width, centre_line)

    def _steer(self, x, z, v, t):
        obs = features(x, z, v, self.p.model.v_max_mps, self._last.steering, self._conf)
        delta, self._scale = decode_action(self.w(obs))
        kappa = math.tan(delta) / self.p.model.wheelbase_m
        return delta, kappa, None

    def _plan_speed(self, x, z, confidence, status):
        v = super()._plan_speed(x, z, confidence, status) * self._scale
        return min(v, self.p.model.v_max_mps)
