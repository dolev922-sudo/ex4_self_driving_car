"""Simulation environment: vehicle + track + FPV camera with realistic timing.

Timing model (all configurable, all ASSUMPTION until measured in M1 stand tests):
  * physics at ``physics_dt`` (2 ms)
  * camera captures at ``camera_fps`` (20 FPS, MANUFACTURER for the live stream)
  * a captured frame becomes visible to the controller after ``video_latency``
  * a command acts on the wheels after ``VehicleParams.actuator_latency``

``step(command)`` advances one camera period and returns the newest *delivered* frame,
exactly what the live pipeline would have. Ground truth is available separately through
``ground_truth()`` (privileged; for evaluation only).
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import cv2
import numpy as np

from racelab.core.types import Command, Frame
from racelab.perception.camera import CameraModel
from racelab.simulation.lap_counter import LapCounter
from racelab.simulation.privileged import GroundTruth
from racelab.simulation.render import CameraArtifacts, FpvRenderer, WorldMap
from racelab.simulation.track import Track
from racelab.simulation.vehicle import Vehicle, VehicleParams


@dataclass
class SimConfig:
    physics_dt: float = 0.002
    camera_fps: float = 20.0
    video_latency: float = 0.10        # ASSUMPTION; the instructor code measured ~1 s (KI-2)
    width: int = 640
    height: int = 360
    frame_drop_prob: float = 0.0
    start_offset_std: float = 0.01     # m
    start_heading_std: float = 0.05    # rad
    cv_threads: int = 4                # measured best for 640x360 on the laptop (M3)


class SimEnv:
    def __init__(self, track: Track, camera: CameraModel, vehicle: VehicleParams | None = None,
                 config: SimConfig | None = None, artifacts: CameraArtifacts | None = None,
                 seed: int = 0, render: bool = True) -> None:
        self.track, self.cam = track, camera
        self.cfg = config or SimConfig()
        cv2.setNumThreads(self.cfg.cv_threads)
        self.rng = np.random.default_rng(seed)
        self.vehicle = Vehicle(vehicle)
        self.world = WorldMap(track, seed=seed) if render else None
        self.renderer = FpvRenderer(self.world, camera, self.cfg.width, self.cfg.height,
                                    artifacts=artifacts, seed=seed) if render else None
        self.laps = LapCounter(track.length)
        self._frames: deque[tuple[float, np.ndarray, int]] = deque(maxlen=64)
        self._frame_idx = 0
        self._yaw_prev = 0.0
        self._gt_hint: int | None = None
        self.t = 0.0

    # ------------------------------------------------------------------ control
    def reset(self, s0: float = 0.0, lateral: float | None = None, heading: float | None = None) -> Frame | None:
        d = self.rng.normal(0, self.cfg.start_offset_std) if lateral is None else lateral
        x, y, h = self.track.pose_at(s0, d)
        dh = self.rng.normal(0, self.cfg.start_heading_std) if heading is None else heading
        self.vehicle.reset(x, y, h + dh)
        self._gt_hint = None
        self.t = 0.0
        self._frames.clear()
        self._frame_idx = 0
        self._yaw_prev = h + dh
        gt = self.ground_truth()
        self.laps.reset(gt.s, 0.0)
        self._capture()
        return self.observe()

    def step(self, cmd: Command) -> Frame | None:
        """Submit ``cmd`` now, advance one camera period, return the newest delivered frame."""
        self.vehicle.command(cmd)
        period = 1.0 / self.cfg.camera_fps
        n = max(1, int(round(period / self.cfg.physics_dt)))
        for i in range(n):
            self.vehicle.step(self.cfg.physics_dt)
            self.t += self.cfg.physics_dt
            if i % 5 == 4 or i == n - 1:   # lap/departure bookkeeping every 10 ms
                gt = self.ground_truth()
                self.laps.update(self.t, gt.s, gt.on_road)
        self._capture()
        return self.observe()

    def _capture(self) -> None:
        if self.renderer is None:
            return
        st = self.vehicle.state
        yaw_rate = (st.yaw - self._yaw_prev) * self.cfg.camera_fps
        self._yaw_prev = st.yaw
        if self.rng.random() < self.cfg.frame_drop_prob:
            return
        img = self.renderer.render(st.x, st.y, st.yaw, yaw_rate)
        self._frames.append((self.t, img, self._frame_idx))
        self._frame_idx += 1

    def observe(self) -> Frame | None:
        """Newest frame whose capture time + video latency has passed (live-path semantics)."""
        ready = [f for f in self._frames if f[0] + self.cfg.video_latency <= self.t + 1e-9]
        if not ready:
            return None
        t_cap, img, idx = ready[-1]
        return Frame(img, idx, t_receive=t_cap + self.cfg.video_latency, pts=t_cap)

    # ------------------------------------------------------------------ privileged
    def ground_truth(self) -> GroundTruth:
        st = self.vehicle.state
        s, d, h = self.track.project(np.array([st.x, st.y]), self._gt_hint)
        self._gt_hint = self.track.last_index
        corners = np.asarray(self.vehicle.footprint())
        off = self.track.project_many(corners, self._gt_hint)
        max_off = float(off.max())
        he = math.atan2(math.sin(st.yaw - h), math.cos(st.yaw - h))
        return GroundTruth(self.t, st.x, st.y, st.yaw, st.v, st.delta, s, d, he,
                           max_off <= self.track.width / 2, max_off)
