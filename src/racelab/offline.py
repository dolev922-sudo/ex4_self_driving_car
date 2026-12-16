"""Offline processing of a recorded FPV video (Milestone 2).

video -> classical perception -> ground projection -> Pure Pursuit recommendation
      -> overlay MP4 + frames.csv (time,frame,wheel,speed) + debug.csv + metadata.json
"""

from __future__ import annotations

import hashlib
import json
import subprocess
import time
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np

from racelab.controllers.pure_pursuit import (
    PurePursuit,
    PurePursuitParams,
    speed_percent,
    wheel_percent,
)
from racelab.perception.camera import CameraModel
from racelab.perception.classical import ClassicalLaneDetector, DetectorParams
from racelab.recording.csv_log import ASSIGNMENT_COLUMNS, FrameCsv
from racelab.recording.overlay import draw_overlay
from racelab.video.file_source import iter_frames, probe

DEBUG_COLUMNS = ["time", "frame", "wheel", "speed", "steering", "throttle", "confidence",
                 "valid", "seed_ok", "n_points", "target_x_m", "target_z_m", "curvature",
                 "t_perception_ms", "t_control_ms", "t_render_ms"]


def _sha256(path: Path, limit: int | None = None) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        while chunk := f.read(1 << 20):
            h.update(chunk)
    return h.hexdigest()


def _git_commit(root: Path) -> str | None:
    try:
        return subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=root,
                              capture_output=True, text=True, timeout=5).stdout.strip() or None
    except Exception:
        return None


def _paste_bev(img: np.ndarray, est) -> np.ndarray:
    """Debug inset: bird's-eye image | road mask, far at the top."""
    bev = np.flipud(est.debug["bev"])
    m = cv2.cvtColor(np.flipud(est.debug["mask"]).astype(np.uint8) * 255, cv2.COLOR_GRAY2BGR)
    tile = np.hstack([bev, m])
    h, w = img.shape[:2]
    th = int(h * 0.38)
    tw = int(tile.shape[1] * th / tile.shape[0])
    tile = cv2.resize(tile, (tw, th), interpolation=cv2.INTER_NEAREST)
    img[h - th - 10:h - 10, w - tw - 10:w - 10] = tile
    return img


def process_video(video: str | Path, out_dir: str | Path, camera: CameraModel,
                  det_params: DetectorParams | None = None,
                  pp_params: PurePursuitParams | None = None,
                  overlay: bool = True, overlay_width: int | None = None,
                  backend: str = "auto", max_frames: int | None = None,
                  debug_mask: bool = False, progress: bool = True) -> dict:
    video = Path(video)
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    det_params = det_params or DetectorParams()
    pp_params = pp_params or PurePursuitParams()
    det = ClassicalLaneDetector(camera, det_params)
    pp = PurePursuit(pp_params, camera.camera_ahead_of_rear_axle_m)
    info = probe(video)
    frames, used_backend = iter_frames(video, backend)

    writer = None
    fps_out = info.avg_fps or 25.0
    csv_main = FrameCsv(out / "frames.csv", ASSIGNMENT_COLUMNS)
    csv_dbg = FrameCsv(out / "debug.csv", DEBUG_COLUMNS)
    pts_list: list[float] = []
    t_perc, t_ctrl, t_rend, t_total = [], [], [], []
    t_start = time.perf_counter()
    n = 0
    try:
        for fr in frames:
            if max_frames is not None and n >= max_frames:
                break
            t0 = time.perf_counter()
            h, w = fr.image.shape[:2]
            est = det.detect(fr.image)
            t1 = time.perf_counter()
            gx, gz = est.center_xz[:, 0], est.center_xz[:, 1]
            res = pp.step(gx, gz, est.confidence if est.valid else 0.0, fr.pts)
            wheel, speed = wheel_percent(res.command), speed_percent(res.command)
            t2 = time.perf_counter()
            target_px = None
            if res.target_xz is not None:
                tx, tz = res.target_xz
                u, v = camera.ground_to_image(np.array([tx]), np.array([tz - camera.camera_ahead_of_rear_axle_m]), w, h)
                target_px = (float(u[0]), float(v[0]))
            if overlay:
                img = draw_overlay(fr.image, est.center_px, wheel, speed, est.confidence, est.valid,
                                   est.left_px, est.right_px, target_px,
                                   info=f"frame {fr.index}  t={fr.pts:6.2f}s  classical+PP")
                if debug_mask and "mask" in est.debug:
                    img = _paste_bev(img, est)
                if overlay_width and overlay_width != w:
                    img = cv2.resize(img, (overlay_width, int(round(h * overlay_width / w))), interpolation=cv2.INTER_AREA)
                if writer is None:
                    oh, ow = img.shape[:2]
                    writer = cv2.VideoWriter(str(out / "overlay.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), fps_out, (ow, oh))
                writer.write(img)
            t3 = time.perf_counter()
            csv_main.write(time=fr.pts, frame=fr.index, wheel=f"{wheel:.1f}", speed=f"{speed:.1f}")
            tgt = res.target_xz or (float("nan"), float("nan"))
            csv_dbg.write(time=fr.pts, frame=fr.index, wheel=round(wheel, 1), speed=round(speed, 1),
                          steering=res.command.steering, throttle=res.command.throttle,
                          confidence=est.confidence, valid=int(est.valid), seed_ok=int(est.seed_ok),
                          n_points=est.debug.get("n_points", 0), target_x_m=tgt[0], target_z_m=tgt[1],
                          curvature=res.curvature, t_perception_ms=1000 * (t1 - t0),
                          t_control_ms=1000 * (t2 - t1), t_render_ms=1000 * (t3 - t2))
            pts_list.append(fr.pts)
            t_perc.append(t1 - t0)
            t_ctrl.append(t2 - t1)
            t_rend.append(t3 - t2)
            t_total.append(t3 - t0)
            n += 1
            if progress and n % 100 == 0:
                print(f"  {n} frames, perception {1000 * np.mean(t_perc[-100:]):.1f} ms/frame")
    finally:
        csv_main.close()
        csv_dbg.close()
        if writer is not None:
            writer.release()
    wall = time.perf_counter() - t_start

    def ms(a, q):
        return float(1000 * np.percentile(a, q)) if a else None

    dts = np.diff(pts_list) if len(pts_list) > 1 else np.array([])
    root = Path(__file__).resolve().parents[2]
    meta = {
        "input": str(video), "input_sha256": _sha256(video), "decode_backend": used_backend,
        "width": info.width, "height": info.height, "frames_processed": n,
        "frame_count_hint": info.frame_count_hint, "avg_fps_container": info.avg_fps,
        "csv_rows": csv_main.rows,
        "pts": {"first": pts_list[0] if pts_list else None, "last": pts_list[-1] if pts_list else None,
                "dt_mean_ms": float(1000 * dts.mean()) if dts.size else None,
                "dt_std_ms": float(1000 * dts.std()) if dts.size else None,
                "dt_min_ms": float(1000 * dts.min()) if dts.size else None,
                "dt_max_ms": float(1000 * dts.max()) if dts.size else None},
        "timing": {"wall_s": wall, "end_to_end_fps": n / wall if wall > 0 else None,
                   "perception_ms_median": ms(t_perc, 50), "perception_ms_p95": ms(t_perc, 95),
                   "control_ms_median": ms(t_ctrl, 50), "render_write_ms_median": ms(t_rend, 50),
                   "processing_fps_median (perception+control)":
                       float(1.0 / np.median(np.add(t_perc, t_ctrl))) if t_perc else None},
        "overlay": {"written": overlay, "fps_tag": fps_out,
                    "note": "overlay MP4 has a constant-rate tag; exact per-frame times are in frames.csv"},
        "confidence_mean": None,
        "config": {"camera": asdict(camera), "detector": asdict(det_params), "pure_pursuit": asdict(pp_params)},
        "git_commit": _git_commit(root),
        "created": time.strftime("%Y-%m-%dT%H:%M:%S"),
    }
    (out / "metadata.json").write_text(json.dumps(meta, indent=2, default=str), encoding="utf-8")
    return meta
