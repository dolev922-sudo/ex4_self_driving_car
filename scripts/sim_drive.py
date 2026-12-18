"""Interactive simulator (real-time window): FPV view + top-down map.

Keys:  W/S throttle up/down   A/D steer   X centre steering   SPACE stop
       P autopilot on/off (classical + Pure Pursuit)   R reset   N new random track
       C random colours   Q / Esc quit

    python scripts/sim_drive.py [--seed 3] [--oval]
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import _bootstrap  # noqa: F401
import cv2
import numpy as np

from racelab.controllers.pure_pursuit import PurePursuit, speed_percent, wheel_percent
from racelab.core.types import Command
from racelab.perception.camera import CameraModel
from racelab.perception.classical import ClassicalLaneDetector, DetectorParams
from racelab.recording.overlay import draw_overlay
from racelab.simulation.env import SimEnv
from racelab.simulation.render import draw_topdown
from racelab.simulation.track import TrackStyle, generate, oval

ROOT = Path(__file__).resolve().parents[1]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, default=3)
    ap.add_argument("--oval", action="store_true")
    a = ap.parse_args()
    cam = CameraModel.load(ROOT / "configs/camera/xk6401_provisional.json")
    seed, style = a.seed, TrackStyle()

    def build():
        tr = oval(style=style) if a.oval else generate(seed, style=style)
        env = SimEnv(tr, cam, seed=seed)
        return env, ClassicalLaneDetector(cam, DetectorParams(work_width=env.cfg.width)), \
            PurePursuit(camera_ahead_of_rear_axle_m=cam.camera_ahead_of_rear_axle_m)

    env, det, pp = build()
    obs = env.reset()
    steer, thr, auto = 0.0, 0.0, False
    trail: list = []
    period = 1.0 / env.cfg.camera_fps
    win = "racelab sim (P = autopilot, Q = quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    while True:
        t0 = time.perf_counter()
        est = det.detect(obs.image) if obs is not None else None
        if auto and est is not None:
            cmd = pp.step(est.center_xz[:, 0], est.center_xz[:, 1],
                          est.confidence if est.valid else 0.0, env.t).command
            cmd = Command(cmd.steering, min(cmd.throttle, 0.5))
        else:
            cmd = Command(steer, thr)
        obs = env.step(cmd)
        gt = env.ground_truth()
        trail.append((gt.x, gt.y))
        if obs is not None and est is not None:
            view = draw_overlay(obs.image, est.center_px, wheel_percent(cmd), speed_percent(cmd),
                                est.confidence, est.valid, est.left_px, est.right_px,
                                info=f"{'AUTO' if auto else 'MANUAL'} laps={env.laps.laps} "
                                     f"{'OFF ROAD' if not gt.on_road else ''}")
            top = draw_topdown(env.world, (gt.x, gt.y, gt.yaw), env.vehicle.footprint(), trail[-600:],
                               size=view.shape[0])
            cv2.imshow(win, np.hstack([view, top]))
        k = cv2.waitKey(max(1, int(1000 * (period - (time.perf_counter() - t0))))) & 0xFF
        if k in (ord("q"), 27):
            break
        if k == ord("w"):
            thr = min(1.0, thr + 0.05)
        elif k == ord("s"):
            thr = max(0.0, thr - 0.05)
        elif k == ord("a"):
            steer = max(-1.0, steer - 0.1)
        elif k == ord("d"):
            steer = min(1.0, steer + 0.1)
        elif k == ord("x"):
            steer = 0.0
        elif k == ord(" "):
            thr, auto = 0.0, False
        elif k == ord("p"):
            auto = not auto
            pp.reset()
        elif k in (ord("r"), ord("n"), ord("c")):
            if k == ord("n"):
                seed += 1
            if k == ord("c"):
                style = TrackStyle.random(np.random.default_rng(seed + int(time.time())))
            if k != ord("r"):
                env, det, pp = build()
            obs = env.reset()
            trail.clear()
            steer = thr = 0.0
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
