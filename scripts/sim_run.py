"""Headless closed-loop simulation episodes (classical perception + Pure Pursuit).

    python scripts/sim_run.py --track oval --laps 2 --video
    python scripts/sim_run.py --track proc --seeds 0-9 --random-style --latency 0.2
    python scripts/sim_run.py --bench          # FPS benchmark (physics / render / closed loop)

Results (JSON, optional MP4) go to recordings/sim/<timestamp>/ (git-ignored).
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import asdict
from pathlib import Path

import _bootstrap  # noqa: F401
import numpy as np

from racelab.core.types import Command
from racelab.perception.camera import CameraModel
from racelab.simulation.env import SimConfig, SimEnv
from racelab.simulation.render import CameraArtifacts, FpvRenderer, WorldMap
from racelab.simulation.runner import run_episode
from racelab.simulation.track import TrackStyle, generate, oval
from racelab.simulation.vehicle import Vehicle

ROOT = Path(__file__).resolve().parents[1]


def parse_seeds(text: str) -> list[int]:
    if "-" in text:
        a, b = text.split("-")
        return list(range(int(a), int(b) + 1))
    return [int(x) for x in text.split(",")]


def bench(cam: CameraModel) -> dict:
    import cv2
    out = {}
    tr = generate(3)
    v = Vehicle()
    x, y, h = tr.pose_at(0.0)
    v.reset(x, y, h)
    v.command(Command(0.1, 0.5))
    n = 200_000
    t = time.perf_counter()
    for _ in range(n):
        v.step(0.002)
    out["physics_steps_per_s"] = n / (time.perf_counter() - t)
    w = WorldMap(tr)
    for threads in (4, 1):
        cv2.setNumThreads(threads)
        for (W, H) in [(320, 180), (640, 360)]:
            for art_name, art in (("clean", None), ("artifacts", CameraArtifacts())):
                r = FpvRenderer(w, cam, W, H, artifacts=art or CameraArtifacts.off())
                k = 300
                t = time.perf_counter()
                for i in range(k):
                    r.render(x, y, h + 0.001 * i, 0.3, clean=art is None)
                out[f"render_fps_{W}x{H}_{art_name}_threads{threads}"] = k / (time.perf_counter() - t)
    env = SimEnv(tr, cam, config=SimConfig(), seed=0)
    res = run_episode(env, max_time=20.0, stop_on_departure=False)
    out["closed_loop_frames_per_s_640x360"] = res.sim_fps
    out["closed_loop_realtime_factor"] = res.sim_time / res.wall_s
    env = SimEnv(tr, cam, render=False)
    env.reset()
    t = time.perf_counter()
    k = 2000
    for _ in range(k):
        env.step(Command(0.0, 0.3))
    out["headless_no_camera_env_steps_per_s (50 ms each)"] = k / (time.perf_counter() - t)
    return {k2: round(v2, 1) for k2, v2 in out.items()}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--track", choices=["oval", "proc"], default="proc")
    ap.add_argument("--track-file", default=None, help="Track Studio JSON; overrides --track/--seeds")
    ap.add_argument("--controller", default=None,
                    help="pure_pursuit|pid|mpc with tuned gains from configs/controllers/ (default: untuned PP)")
    ap.add_argument("--perception", choices=["classical", "neural", "hybrid"], default="classical",
                    help="lane detector (neural/hybrid need torch + a model in models/road_unet)")
    ap.add_argument("--model", default=None, help="road U-Net checkpoint (default: newest)")
    ap.add_argument("--seeds", default="0")
    ap.add_argument("--laps", type=int, default=2)
    ap.add_argument("--time", type=float, default=60.0)
    ap.add_argument("--latency", type=float, default=None, help="video latency (s)")
    ap.add_argument("--vehicle", choices=["default", "measured"], default="default",
                    help="measured = the real car on the pink mat 2026-12-22 (model units, PROVISIONAL)")
    ap.add_argument("--controller-param", action="append", default=[], metavar="NAME=VALUE",
                    help="override a ControllerParams field (as live_server --param)")
    ap.add_argument("--det-param", action="append", default=[], metavar="NAME=VALUE",
                    help="override a DetectorParams field (as live_server --det-param)")
    ap.add_argument("--plant-param", action="append", default=[], metavar="NAME=VALUE",
                    help="override a VehicleParams field of the SIMULATED car only; the controller keeps the "
                         "profile's model (measured mismatch: speed, actuator lag)")
    ap.add_argument("--max-throttle", type=float, default=None,
                    help="throttle cap (default: 1.0 with --controller, else 0.5); live used 0.5")
    ap.add_argument("--road-width", type=float, default=None, help="detector road width (as live_server)")
    ap.add_argument("--step-log", default=None, help="write a per-frame JSON log (diagnostics)")
    ap.add_argument("--start-s", type=float, default=0.0, help="start this far along the centre line (m)")
    ap.add_argument("--start-lateral", type=float, default=None, help="start this far right of the line (m)")
    ap.add_argument("--start-heading", type=float, default=None, help="start turned left by this (deg)")
    ap.add_argument("--keep-going", action="store_true",
                    help="do not stop at the first departure (the real car keeps going until it stops itself)")
    ap.add_argument("--throttle-dead-zone", type=float, default=None,
                    help="controller model dead zone (as live_server)")
    ap.add_argument("--profile", default=None,
                    help="experiment profile (configs/profiles/*.json), the same file as live_server --profile: "
                         "camera, vehicle (simulator AND controller model), latency, cap, perception, controller")
    ap.add_argument("--live-config", action="store_true",
                    help="shorthand for --profile configs/profiles/pink_v2.json")
    ap.add_argument("--auto-width", action="store_true", help="measure the road width at start (as live)")
    ap.add_argument("--random-style", action="store_true", help="random colours (NFR-08)")
    ap.add_argument("--no-artifacts", action="store_true")
    ap.add_argument("--video", action="store_true")
    ap.add_argument("--bench", action="store_true")
    ap.add_argument("--camera", default=str(ROOT / "configs/camera/xk6401_provisional.json"))
    a = ap.parse_args()
    cam = CameraModel.load(a.camera)
    out_dir = ROOT / "recordings" / "sim" / time.strftime("%Y%m%d_%H%M%S")
    out_dir.mkdir(parents=True, exist_ok=True)
    if a.bench:
        res = bench(cam)
        print(json.dumps(res, indent=2))
        (out_dir / "bench.json").write_text(json.dumps(res, indent=2))
        return
    prof = None
    if a.live_config and not a.profile:
        a.profile = "configs/profiles/pink_v2.json"
    if a.profile:
        from racelab.profile import Profile
        prof = Profile.load(a.profile)
        per = prof.perception()
        cam = prof.camera()
        a.latency = prof.video_latency_s() if a.latency is None else a.latency
        a.max_throttle = prof.max_throttle() if a.max_throttle is None else a.max_throttle
        a.auto_width = a.auto_width or bool(per.get("auto_width"))
        a.road_width = per.get("road_width_m") if a.road_width is None else a.road_width
        a.det_param = [f"{k}={v}" for k, v in per.get("params", {}).items()] + a.det_param
        a.controller = a.controller or prof.controller_name()
        a.controller_param = [f"{k}={v}" for k, v in prof.controller_params().items()] + a.controller_param
        (out_dir / "profile_effective.json").write_text(json.dumps(
            prof.effective(cli={k: v for k, v in vars(a).items()}), indent=2, default=str))
    cfg = SimConfig()
    if a.latency is not None:
        cfg.video_latency = a.latency
    detector = None
    if a.perception != "classical":
        from racelab.perception.classical import DetectorParams
        from racelab.perception.neural import NeuralLaneDetector, RoadSegmenter, load_default_segmenter
        seg = RoadSegmenter(a.model) if a.model else load_default_segmenter()
        if seg is None:
            sys.exit("no road model in models/road_unet - train one (scripts/train_segmentation.py)")
        detector = NeuralLaneDetector(cam, seg, DetectorParams(work_width=cfg.width), mode=a.perception)
        print(f"perception={a.perception} model={seg.info.path} device={seg.device}")
    results = []
    for seed in parse_seeds(a.seeds):
        rng = np.random.default_rng(1000 + seed)
        style = TrackStyle.random(rng) if a.random_style else TrackStyle()
        if a.track_file:
            from racelab.track_studio.spec import TrackSpec
            spec = TrackSpec.load(a.track_file)
            if a.random_style:
                spec.style = style
            tr = spec.to_track()
        else:
            tr = oval(style=style) if a.track == "oval" else generate(seed, style=style)
        ctrl = None
        if a.controller:
            from racelab.benchmark.run import ControllerSpec
            d = json.loads((ROOT / "configs" / "controllers" / f"{a.controller}.json").read_text())
            lat = cfg.video_latency
            gains = dict(d.get("gains", {}))
            if prof is not None and a.controller == prof.controller_name():
                gains.update(prof.controller_gains())
            ctrl = ControllerSpec(a.controller, d.get("params", {}), gains).build(
                lat, cam.camera_ahead_of_rear_axle_m)
            if prof is not None:   # one vehicle model: the controller predicts with the simulated car
                ctrl.p.model = prof.controller_model(cam.camera_ahead_of_rear_axle_m)
            for it in a.controller_param:
                k, _, v = it.partition("=")
                if not hasattr(ctrl.p, k) or k == "model":
                    sys.exit(f"unknown controller parameter: {k}")
                setattr(ctrl.p, k, type(getattr(ctrl.p, k))(float(v)))
            if a.throttle_dead_zone is not None:
                ctrl.p.model.throttle_dead_zone = a.throttle_dead_zone
            ctrl.reset()
        from racelab.perception.classical import DetectorParams as _DP
        w = a.road_width
        dp = _DP(work_width=cfg.width) if w is None else _DP(
            work_width=cfg.width, road_width_init_m=w, road_width_range_m=(0.7 * w, 1.5 * w))
        for it in a.det_param:
            k, _, v = it.partition("=")
            cur = getattr(dp, k, None)
            if not isinstance(cur, (bool, int, float)):
                sys.exit(f"unknown or non-scalar detector parameter: {k}")
            setattr(dp, k, type(cur)(float(v)))
        dp.auto_width = bool(a.auto_width)
        vp = prof.vehicle_params() if prof is not None else None
        if a.vehicle == "measured" and prof is None:
            from racelab.simulation.vehicle import xk6401_measured
            vp = xk6401_measured()
        if a.plant_param:
            from dataclasses import replace
            from racelab.simulation.vehicle import VehicleParams
            vp = replace(vp or VehicleParams(), **{k: float(v) for k, v in (x.split("=", 1) for x in a.plant_param)})
        env = SimEnv(tr, cam, vehicle=vp, config=cfg, seed=seed,
                     artifacts=CameraArtifacts.off() if a.no_artifacts else None)
        slog = [] if a.step_log else None
        mt = a.max_throttle if a.max_throttle is not None else (1.0 if ctrl is not None else 0.5)
        r = run_episode(env, max_time=a.time, target_laps=a.laps, controller=ctrl, det_params=dp,
                        stop_on_departure=not a.keep_going, step_log=slog, s0=a.start_s, lateral=a.start_lateral,
                        heading=None if a.start_heading is None else math.radians(a.start_heading),
                        max_throttle=mt,
                        video_path=out_dir / f"{tr.name}.mp4" if a.video else None, detector=detector)
        d = asdict(r)
        d["seed"] = seed
        results.append(d)
        if slog is not None:
            Path(a.step_log).write_text(json.dumps(slog, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)))
        print(f"{tr.name:10s} laps={r.laps} times={[round(x, 2) for x in r.lap_times]} "
              f"departures={r.departures} valid={r.valid} mean|lat|={1000 * r.mean_abs_lateral:.1f} mm "
              f"stop={r.stop_reason} fps={r.sim_fps:.0f} "
              f"progress={r.extra.get('progress_m', 0):.2f}m shortcuts={r.extra.get('shortcuts', 0)} "
              f"ctrl_ms={r.extra.get('control_ms_median', 0):.2f}/{r.extra.get('control_ms_p95', 0):.2f}")
        ex = r.extra.get("excursions", [])
        if ex:
            print("   excursions (s m, peak mm past the edge, s):",
                  " ".join(f"{e['s']:.2f}/{e['peak_mm']:.0f}/{e['dur_s']}" for e in ex))
    ok = sum(1 for r in results if r["valid"] and r["laps"] >= a.laps)
    summary = {"episodes": len(results), "clean_completed": ok, "args": vars(a)}
    print(json.dumps(summary))
    (out_dir / "results.json").write_text(json.dumps({"summary": summary, "episodes": results}, indent=2, default=str))
    print("saved", out_dir)


if __name__ == "__main__":
    main()
