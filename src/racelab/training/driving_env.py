"""Fast, camera-less training environment for the learned driving controller (M7).

No rendering: the "perceived" centreline is made from the track geometry (ground truth,
allowed here because this is a *training* environment, like a reward function) and then
corrupted the way the real perception output is imperfect:

* it is delivered ``video_latency`` late (capture-time pose, 20 FPS camera),
* lateral bias (slow random walk), white noise, a scale error of the distance (camera
  model / pitch error), a random far end (0.25-0.6 m), dropouts in bursts with low
  confidence, random confidence when valid.

The controller under training is driven through the *same* ``PathController.step`` API
the real car uses (confidence gate, latency compensation, rate limits), so a trained
policy can be dropped into the closed loop with real perception unchanged.

Domain randomisation of the car (steering limits and trim, speed, dead zone, lag,
understeer, actuator latency) and of the latency estimate follows ``benchmark.suite``.
Training tracks use seeds from 500 000 on (benchmark: 0.. tuning, 10 000.. held-out) and
never the class mat, so both benchmarks stay unseen.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from racelab.controllers.base import PathController
from racelab.core.types import Command
from racelab.simulation.track import GeneratorParams, Track, generate
from racelab.simulation.vehicle import Vehicle, VehicleParams

TRAIN_SEED0 = 500_000
CAMERA_AHEAD = 0.037


@dataclass
class EnvRanges:
    """Curriculum stage: ranges are (lo, hi) uniform draws."""
    video_latency: tuple[float, float] = (0.08, 0.30)
    actuator_latency: tuple[float, float] = (0.02, 0.06)
    latency_estimate_factor: tuple[float, float] = (0.8, 1.2)
    steer_deg: tuple[float, float] = (20.0, 30.0)
    steer_offset_deg: tuple[float, float] = (-2.0, 2.0)
    v_max_factor: tuple[float, float] = (0.85, 1.15)
    dead_zone: tuple[float, float] = (0.05, 0.12)
    speed_tau_up: tuple[float, float] = (0.15, 0.35)
    understeer: tuple[float, float] = (0.2, 0.8)
    width: tuple[float, float] = (0.24, 0.30)
    noise_m: tuple[float, float] = (0.002, 0.008)
    bias_m: tuple[float, float] = (0.0, 0.015)
    z_scale_err: tuple[float, float] = (-0.1, 0.1)
    dropout_p: tuple[float, float] = (0.0, 0.12)
    z_far: tuple[float, float] = (0.25, 0.6)
    tight_tracks_p: float = 0.5           # share of tracks with tighter turns (class-mat-like)
    episode_s: float = 30.0


EASY = EnvRanges(video_latency=(0.08, 0.15), noise_m=(0.001, 0.004), bias_m=(0.0, 0.005),
                 dropout_p=(0.0, 0.03), z_scale_err=(-0.03, 0.03), tight_tracks_p=0.2, episode_s=20.0)
FULL = EnvRanges()
HARD = EnvRanges(video_latency=(0.10, 0.35), noise_m=(0.004, 0.012), bias_m=(0.005, 0.025),
                 dropout_p=(0.05, 0.2), tight_tracks_p=0.7)
STAGES = {"easy": EASY, "full": FULL, "hard": HARD}


def _u(rng, r):
    return float(rng.uniform(*r))


class TrackPool:
    def __init__(self, n: int = 64, seed0: int = TRAIN_SEED0) -> None:
        self.tracks: list[Track] = []
        rng = np.random.default_rng(seed0)
        i = 0
        while len(self.tracks) < n and i < 20 * n:
            tight = bool(rng.random() < 0.5)
            w = float(rng.uniform(0.24, 0.30))
            gp = GeneratorParams(width=w)
            if tight:   # class-mat-like: smaller turns, larger curvature share
                gp = GeneratorParams(width=w, min_radius=float(rng.uniform(0.10, 0.16)), amplitude=0.5, harmonics=6,
                                     size=(float(rng.uniform(1.2, 1.8)), float(rng.uniform(0.9, 1.3))))
            try:
                tr = generate(seed0 + i, gp)
                tr.tags = {"tight": tight}
                self.tracks.append(tr)
            except Exception:
                pass
            i += 1

    def pick(self, rng: np.random.Generator, tight_p: float) -> Track:
        want = bool(rng.random() < tight_p)
        cand = [t for t in self.tracks if t.tags["tight"] == want] or self.tracks
        return cand[int(rng.integers(len(cand)))]


@dataclass
class EpisodeStats:
    progress_m: float = 0.0
    t: float = 0.0
    offroad: bool = False
    laps: float = 0.0
    sum_abs_lat: float = 0.0
    steps: int = 0
    info: dict = field(default_factory=dict)


class PathEnv:
    """One episode at a time; ``run(controller)`` plays a whole episode."""

    camera_fps = 20.0
    physics_dt = 0.004

    def __init__(self, pool: TrackPool, ranges: EnvRanges, seed: int) -> None:
        self.pool, self.R = pool, ranges
        self.rng = np.random.default_rng(seed)

    def _sample(self):
        R, rng = self.R, self.rng
        self.track = self.pool.pick(rng, R.tight_tracks_p)
        vp = VehicleParams(steer_full_left_deg=_u(rng, R.steer_deg), steer_full_right_deg=_u(rng, R.steer_deg),
                           steer_offset_deg=_u(rng, R.steer_offset_deg), v_max=0.83 * _u(rng, R.v_max_factor),
                           throttle_dead_zone=_u(rng, R.dead_zone), speed_tau_up=_u(rng, R.speed_tau_up),
                           understeer=_u(rng, R.understeer), actuator_latency=_u(rng, R.actuator_latency))
        self.car = Vehicle(vp)
        self.lat = _u(rng, R.video_latency)
        self.lat_est = self.lat * _u(rng, R.latency_estimate_factor)
        self.noise = _u(rng, R.noise_m)
        self.bias_amp = _u(rng, R.bias_m)
        self.z_scale = 1 + _u(rng, R.z_scale_err)
        self.drop_p = _u(rng, R.dropout_p)
        self._bias = 0.0
        self._drop_left = 0

    def _perceived(self, pose) -> tuple[np.ndarray, np.ndarray, float]:
        """Centreline seen from ``pose`` (camera frame x right, z forward) + corruption."""
        rng, tr = self.rng, self.track
        x, y, yaw, s_idx = pose
        if self._drop_left > 0 or rng.random() < self.drop_p:
            if self._drop_left <= 0:
                self._drop_left = int(rng.integers(1, 8))
            self._drop_left -= 1
            return np.zeros(0), np.zeros(0), float(rng.uniform(0.0, 0.2))
        c, s = math.cos(yaw), math.sin(yaw)
        cx, cy = x + CAMERA_AHEAD * c, y + CAMERA_AHEAD * s
        n = len(tr.centre)
        idx = (s_idx + np.arange(-20, 260)) % n          # 5 mm spacing: -10 cm .. +1.3 m
        P = tr.centre[idx]
        dx, dy = P[:, 0] - cx, P[:, 1] - cy
        z = dx * c + dy * s
        xr = dx * s - dy * c                              # right = (s, -c)
        z_far = _u(rng, self.R.z_far)
        keep = (z >= 0.04) & (z <= z_far) & (np.abs(xr) <= 0.4)
        # stop at the first gap (road leaves the view and may come back: another road)
        k = np.flatnonzero(keep)
        if k.size < 5:
            return np.zeros(0), np.zeros(0), float(rng.uniform(0.0, 0.2))
        brk = np.flatnonzero(np.diff(k) > 1)
        k = k[: brk[0] + 1] if brk.size else k
        # like the detector's row scan: x must be a function of z (stop where z turns back
        # in a hairpin) and the centre may move at most 12 mm per 5 mm row
        zk, xk = z[k], xr[k]
        dz, dx = np.diff(zk), np.abs(np.diff(xk))
        bad = np.flatnonzero((dz <= 0) | (dx > 2.4 * np.maximum(dz, 1e-9)))
        n_ok = bad[0] + 1 if bad.size else zk.size
        zk, xk = zk[:n_ok], xk[:n_ok]
        if zk.size < 5 or zk[-1] - zk[0] < 0.06:
            return np.zeros(0), np.zeros(0), float(rng.uniform(0.0, 0.2))
        # the detector reports a ridge-regularised quadratic fit, not raw points
        A = np.stack([np.ones_like(zk), zk, zk * zk], 1)
        coef = np.linalg.solve(A.T @ A + np.diag([0, 0, 0.5 * zk.size * 1e-3]), A.T @ xk)
        zs = np.linspace(zk[0], zk[-1], 30)
        self._bias = 0.95 * self._bias + 0.05 * rng.normal(0, self.bias_amp * 4.5)
        xs = coef[0] + coef[1] * zs + coef[2] * zs * zs + self._bias + rng.normal(0, self.noise, zs.size)
        return xs, zs * self.z_scale, float(rng.uniform(0.5, 1.0))

    def run(self, ctrl: PathController, max_s: float | None = None, s0: float | None = None) -> EpisodeStats:
        self._sample()
        rng, tr, car = self.rng, self.track, self.car
        L = tr.length
        s_start = _u(rng, (0, L)) if s0 is None else s0
        d0 = float(rng.normal(0, 0.01))
        x0, y0, h0 = tr.pose_at(s_start, d0)
        car.reset(x0, y0, h0 + float(rng.normal(0, 0.05)))
        ctrl.reset()
        T = max_s or self.R.episode_s
        period = 1.0 / self.camera_fps
        n_sub = int(round(period / self.physics_dt))
        hint = None
        captures: list[tuple[float, tuple]] = []
        st = EpisodeStats()
        t = 0.0
        s_prev, _, _ = tr.project(np.array([x0, y0]))
        hint = tr.last_index
        half = tr.width / 2
        while t < T:
            # capture at time t; deliver the newest capture older than the latency
            s_now, d_now, _ = tr.project(np.array([car.state.x, car.state.y]), hint)
            hint = tr.last_index
            captures.append((t, (car.state.x, car.state.y, car.state.yaw, hint)))
            ready = [cp for cp in captures if cp[0] + self.lat <= t + 1e-9]
            if ready:
                t_cap, pose = ready[-1]
                captures = [cp for cp in captures if cp[0] >= t_cap]
                xs, zs, conf = self._perceived(pose)
                out = ctrl.step(xs, zs, conf, t, frame_age_s=(t - t_cap) - self.lat + self.lat_est)
                cmd = out.command
            else:
                cmd = Command.stop()
            car.command(cmd)
            for _ in range(n_sub):
                car.step(self.physics_dt)
            t += period
            s_new, d_new, _ = tr.project(np.array([car.state.x, car.state.y]), hint)
            hint = tr.last_index
            ds = (s_new - s_prev + L / 2) % L - L / 2
            s_prev = s_new
            st.progress_m += ds
            st.sum_abs_lat += abs(d_new)
            st.steps += 1
            # off-road: car body (half width ~1.6 cm + overhang) outside the road edge
            if abs(d_new) > half - 0.01:
                corners = np.asarray(car.footprint())
                if float(tr.project_many(corners, hint).max()) > half:
                    st.offroad = True
                    if hasattr(ctrl, "on_step"):
                        ctrl.on_step(ds, d_new, half, True)
                    break
            if hasattr(ctrl, "on_step"):
                ctrl.on_step(ds, d_new, half, False)
        st.t = t
        st.laps = st.progress_m / L
        st.info = {"track": tr.name, "latency": self.lat, "tight": tr.tags["tight"]}
        return st
