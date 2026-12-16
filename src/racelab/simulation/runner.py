"""Closed-loop episodes: camera frame -> perception -> controller -> safety -> sim.

The driving stack sees only rendered frames (same code path as the real car). Ground
truth is used *only* here, by the evaluator, for metrics and the lap counter.
"""

from __future__ import annotations

import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

import cv2
import numpy as np

from racelab.controllers.pure_pursuit import PurePursuit, PurePursuitParams, speed_percent, wheel_percent
from racelab.core.latest import LatestValue
from racelab.core.types import Command
from racelab.perception.classical import ClassicalLaneDetector, DetectorParams
from racelab.recording.overlay import draw_overlay
from racelab.safety.supervisor import SafetyLimits, SafetyState, SafetySupervisor
from racelab.simulation.env import SimEnv
from racelab.simulation.render import draw_topdown


@dataclass
class EpisodeResult:
    track: str
    sim_time: float
    laps: int
    lap_times: list[float]
    departures: int
    valid: bool
    events: list[dict]
    mean_abs_lateral: float
    max_corner_offset: float
    mean_speed: float
    frames: int
    perception_ms_median: float
    wall_s: float
    sim_fps: float
    safety_state: str
    stop_reason: str = ""
    extra: dict = field(default_factory=dict)


def run_episode(env: SimEnv, max_time: float = 60.0, stop_on_departure: bool = True,
                target_laps: int | None = None, pp_params: PurePursuitParams | None = None,
                det_params: DetectorParams | None = None, max_throttle: float = 0.5,
                video_path: str | Path | None = None, s0: float = 0.0) -> EpisodeResult:
    det_params = det_params or DetectorParams(work_width=env.cfg.width)
    det = ClassicalLaneDetector(env.cam, det_params)
    pp = PurePursuit(pp_params, env.cam.camera_ahead_of_rear_axle_m)
    slot: LatestValue = LatestValue()
    sup = SafetySupervisor(slot, SafetyLimits(max_throttle=max_throttle, max_frame_age_s=0.5))
    obs = env.reset(s0)
    sup.arm(authorized=True, reason="simulation")
    writer = None
    trail, lat, speeds, t_perc = [], [], [], []
    last_idx = -1
    cmd = Command.stop()
    stop_reason = "time"
    t_wall = time.perf_counter()
    n = 0
    while env.t < max_time:
        if obs is not None and obs.index != last_idx:
            last_idx = obs.index
            t0 = time.perf_counter()
            est = det.detect(obs.image)
            t_perc.append(time.perf_counter() - t0)
            res = pp.step(est.center_xz[:, 0], est.center_xz[:, 1],
                          est.confidence if est.valid else 0.0, env.t)
            ac = sup.process(res.command, frame_age_s=env.t - obs.pts)
            cmd = ac.command
            if writer is not None or video_path:
                writer = _write_frame(writer, video_path, env, obs, est, cmd, trail)
        elif obs is None:
            cmd = sup.process(Command.stop(), frame_age_s=None).command if sup.state != SafetyState.ARMED else Command.stop()
        obs = env.step(cmd)
        n += 1
        gt = env.ground_truth()
        trail.append((gt.x, gt.y))
        lat.append(abs(gt.lateral))
        speeds.append(gt.v)
        if stop_on_departure and env.laps.departures:
            stop_reason = "departure"
            break
        if target_laps is not None and env.laps.laps >= target_laps:
            stop_reason = "laps"
            break
        if sup.state in (SafetyState.FAULT, SafetyState.ESTOP):
            stop_reason = f"safety: {sup.fault_reason}"
            break
    wall = time.perf_counter() - t_wall
    if writer is not None:
        writer.release()
    gt = env.ground_truth()
    return EpisodeResult(
        track=env.track.name, sim_time=env.t, laps=env.laps.laps, lap_times=list(env.laps.lap_times),
        departures=env.laps.departures, valid=env.laps.valid,
        events=[asdict(e) for e in env.laps.events],
        mean_abs_lateral=float(np.mean(lat)) if lat else 0.0,
        max_corner_offset=float(gt.max_corner_offset),
        mean_speed=float(np.mean(speeds)) if speeds else 0.0, frames=n,
        perception_ms_median=float(1000 * np.median(t_perc)) if t_perc else 0.0,
        wall_s=wall, sim_fps=n / wall if wall > 0 else 0.0, safety_state=sup.state.value,
        stop_reason=stop_reason)


def _write_frame(writer, path, env: SimEnv, obs, est, cmd, trail):
    img = draw_overlay(obs.image, est.center_px, wheel_percent(cmd), speed_percent(cmd),
                       est.confidence, est.valid, est.left_px, est.right_px,
                       info=f"SIM t={env.t:5.2f}s laps={env.laps.laps}")
    gt = env.ground_truth()
    top = draw_topdown(env.world, (gt.x, gt.y, gt.yaw), env.vehicle.footprint(), trail[-400:],
                       size=img.shape[0])
    frame = np.hstack([img, top])
    if writer is None:
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), env.cfg.camera_fps,
                                 (frame.shape[1], frame.shape[0]))
    writer.write(frame)
    return writer
