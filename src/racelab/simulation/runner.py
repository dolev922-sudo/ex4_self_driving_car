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

from racelab.controllers.base import ControllerParams, PathController
from racelab.controllers.classical import PurePursuitController
from racelab.controllers.pure_pursuit import speed_percent, wheel_percent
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
                target_laps: int | None = None, controller: PathController | None = None,
                det_params: DetectorParams | None = None, max_throttle: float = 0.5,
                video_path: str | Path | None = None, s0: float = 0.0,
                assumed_video_latency: float | None = None, deadline_ms: float = 50.0,
                detector=None, step_log: list | None = None, lateral: float | None = None,
                heading: float | None = None) -> EpisodeResult:
    """One closed-loop episode.

    ``assumed_video_latency`` is what the operator measured/configured (default: the sim's
    true value, i.e. a perfect measurement). The controller's frame-age estimate is
    ``now - t_receive + assumed_video_latency``, exactly what the live system can compute.
    ``detector``: any lane detector with ``detect``/``reset`` (e.g. the M6 neural one);
    default is the classical detector.
    """
    det_params = det_params or DetectorParams(work_width=env.cfg.width)
    det = detector if detector is not None else ClassicalLaneDetector(env.cam, det_params)
    det.reset()
    lat_assumed = env.cfg.video_latency if assumed_video_latency is None else assumed_video_latency
    if controller is None:
        cp = ControllerParams(video_latency_s=lat_assumed)
        cp.model.camera_ahead_m = env.cam.camera_ahead_of_rear_axle_m
        controller = PurePursuitController(cp)
    controller.reset()
    slot: LatestValue = LatestValue()
    sup = SafetySupervisor(slot, SafetyLimits(max_throttle=max_throttle, max_frame_age_s=0.5))
    obs = env.reset(s0, lateral, heading)          # lateral / heading: start off the line (tests of recovery)
    sup.arm(authorized=True, reason="simulation")
    writer = None
    trail, lat, speeds, t_perc, t_ctrl = [], [], [], [], []
    excursions, exc = [], None          # body corner past the road edge: start, peak, duration (diagnostic)
    statuses: dict[str, int] = {}
    deadline_misses = 0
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
            t1 = time.perf_counter()
            age = env.t - obs.t_receive + lat_assumed
            out = controller.step(est.center_xz[:, 0], est.center_xz[:, 1],
                                  est.confidence if est.valid else 0.0, env.t, frame_age_s=age,
                                  turn_hint=getattr(est, "turn_hint", None),
                                  centre_line=getattr(est, "centre_line", None),
                                  road_width=getattr(est, "road_width_m", None),
                                  road_grid=getattr(est, "road_grid", None),
                                  **(est.controller_extra() if hasattr(est, "controller_extra") else {}))
            t_ctrl.append(time.perf_counter() - t1)
            t_perc.append(t1 - t0)
            if (time.perf_counter() - t0) * 1000 > deadline_ms:
                deadline_misses += 1
            statuses[out.status] = statuses.get(out.status, 0) + 1
            if step_log is not None:          # diagnostics only (ground truth is never fed back)
                g = env.ground_truth()
                step_log.append({"t": env.t, "x": g.x, "y": g.y, "s": getattr(g, "s", None),
                                 "lat": g.lateral, "status": out.status,
                                 "steer": out.command.steering, "thr": out.command.throttle,
                                 "conf": est.confidence, "valid": est.valid,
                                 "travel": getattr(est, "travel_m", None), "v_ref": getattr(out, "v_ref", None), "hint": getattr(est, "turn_hint", None),
                                 "cl": getattr(est, "centre_line", None),
                                 "dash": est.debug.get("dash_track")})
            ac = sup.process(out.command, frame_age_s=env.t - obs.t_receive)
            cmd = ac.command
            if hasattr(controller, "note_applied"):   # history = executed commands (R1-P3)
                controller.note_applied(env.t, cmd)
            if video_path:
                writer = _write_frame(writer, video_path, env, obs, est, cmd, trail, controller.name)
        elif obs is None:
            cmd = Command.stop()
        obs = env.step(cmd)
        n += 1
        gt = env.ground_truth()
        trail.append((gt.x, gt.y))
        lat.append(abs(gt.lateral))
        speeds.append(gt.v)
        over = gt.max_corner_offset - env.track.width / 2     # > 0: a body corner past the road edge
        if over > 0:
            if exc is None:
                exc = [env.t, over, gt.s]
            exc[1] = max(exc[1], over)
        elif exc is not None:
            excursions.append({"t": round(exc[0], 2), "s": round(exc[2], 3), "peak_mm": round(1000 * exc[1], 1),
                               "dur_s": round(env.t - exc[0], 2)})
            exc = None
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
        stop_reason=stop_reason,
        extra={"controller": controller.name, "status_counts": statuses,
               "progress_m": float(env.laps.best_progress),
               "excursions": excursions + ([{"t": round(exc[0], 2), "s": round(exc[2], 3),
                                             "peak_mm": round(1000 * exc[1], 1), "dur_s": None}] if exc else []),
               "shortcuts": sum(1 for e in env.laps.events if e.kind == "shortcut"),
               "control_ms_median": float(1000 * np.median(t_ctrl)) if t_ctrl else 0.0,
               "control_ms_p95": float(1000 * np.percentile(t_ctrl, 95)) if t_ctrl else 0.0,
               "safety_faults": sum(1 for tr in sup.transitions if tr.dst == SafetyState.FAULT),
               "deadline_misses": deadline_misses, "control_cycles": len(t_ctrl),
               "fault_reason": sup.fault_reason})


def _write_frame(writer, path, env: SimEnv, obs, est, cmd, trail, ctrl_name=""):
    img = draw_overlay(obs.image, est.center_px, wheel_percent(cmd), speed_percent(cmd),
                       est.confidence, est.valid, est.left_px, est.right_px,
                       info=f"SIM {ctrl_name} t={env.t:5.2f}s laps={env.laps.laps}")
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
