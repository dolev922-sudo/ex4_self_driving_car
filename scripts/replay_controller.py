"""Replay a recorded real-car drive through a controller, open loop (evaluation, D-054).

For every recorded frame: run the profile's detector, step the controller with the recorded
frame time and frame age, then feed it the command the car ACTUALLY received (so its dead
reckoning follows the real motion, R1-P3). Writes a per-frame CSV and prints a summary:

* manual drives: per human full-lock turn - side agreement, onset frame vs the human, wrong-side
  frames;
* any drive: steering of the controller in a frame window (``--window a-b``).

    python scripts/replay_controller.py recordings/races/<id> --profile configs/profiles/pink_v2.json
    python scripts/replay_controller.py <race> --profile P --controller-profile Q --window 160-210

The recorded commands came from another controller (or a human): this shows what the controller
WOULD command on those frames, not what would have happened had it driven.
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from racelab.benchmark.run import ControllerSpec  # noqa: E402
from racelab.core.types import Command  # noqa: E402
from racelab.perception.classical import ClassicalLaneDetector, DetectorParams  # noqa: E402
from racelab.profile import Profile  # noqa: E402


def build(prof: Profile, cprof: Profile, cam):
    name = cprof.controller_name()
    d = json.loads((ROOT / "configs" / "controllers" / f"{name}.json").read_text())
    gains = dict(d.get("gains", {}))
    gains.update(cprof.controller_gains())
    ctrl = ControllerSpec(name, d.get("params", {}), gains).build(prof.video_latency_s(),
                                                                  cam.camera_ahead_of_rear_axle_m)
    ctrl.p.model = prof.controller_model(cam.camera_ahead_of_rear_axle_m)
    for k, v in cprof.controller_params().items():
        if not hasattr(ctrl.p, k):
            sys.exit(f"unknown controller parameter {k}")
        setattr(ctrl.p, k, type(getattr(ctrl.p, k))(v))
    ctrl.reset()
    return ctrl


def detector(prof: Profile, cam, width: int):
    per = prof.perception()
    dp = DetectorParams(work_width=width)
    for k, v in per.get("params", {}).items():
        setattr(dp, k, type(getattr(dp, k))(v))
    if per.get("road_width_m"):
        w = float(per["road_width_m"])
        dp.road_width_init_m, dp.road_width_range_m = w, (0.7 * w, 1.5 * w)
    dp.auto_width = bool(per.get("auto_width"))
    return ClassicalLaneDetector(cam, dp)


def human_turns(st: np.ndarray, min_len: int = 6, gap: int = 2) -> list[tuple[int, int, int]]:
    out, i, n = [], 0, len(st)
    while i < n:
        s = int(np.sign(st[i])) if abs(st[i]) >= 0.99 else 0
        if s == 0:
            i += 1
            continue
        j, miss = i, 0
        while j + 1 < n and miss <= gap:
            j += 1
            miss = 0 if (abs(st[j]) >= 0.99 and np.sign(st[j]) == s) else miss + 1
        end = j - miss
        if end - i + 1 >= min_len:
            out.append((i, end, s))
        i = end + 1
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("race")
    ap.add_argument("--profile", default="configs/profiles/pink_v2.json", help="camera, vehicle, perception")
    ap.add_argument("--controller-profile", default=None, help="profile whose controller section is used")
    ap.add_argument("--window", default=None, help="frame range a-b to print")
    ap.add_argument("--out", default=None)
    ap.add_argument("--rearm-on-lost", action="store_true",
                    help="diagnostic: reset the controller after a latched LOST (counts them) so every "
                         "turn is evaluated")
    a = ap.parse_args()
    import cv2
    race = Path(a.race)
    prof = Profile.load(a.profile)
    cprof = Profile.load(a.controller_profile) if a.controller_profile else prof
    cam = prof.camera()
    rows = list(csv.DictReader(open(race / "telemetry.csv")))
    cap = cv2.VideoCapture(str(race / "original.mp4"))
    det = detector(prof, cam, 320)
    ctrl = build(prof, cprof, cam)
    rec, tms = [], []
    n_rearm = 0
    for r in rows:
        ok, frame = cap.read()
        if not ok:
            break
        t = float(r["time"])
        est = det.detect(frame)
        age = float(r["frame_age_ms"] or 0) / 1000 + prof.video_latency_s()
        t0 = time.perf_counter()
        out = ctrl.step(est.center_xz[:, 0], est.center_xz[:, 1], est.confidence if est.valid else 0.0, t,
                        frame_age_s=age, turn_hint=getattr(est, "turn_hint", None),
                        centre_line=getattr(est, "centre_line", None), road_width=est.road_width_m,
                        road_grid=getattr(est, "road_grid", None),
                        **(est.controller_extra() if hasattr(est, "controller_extra") else {}))
        tms.append(1000 * (time.perf_counter() - t0))
        latched = (getattr(ctrl, "arc_state", None) == "LOST"
                   or (ctrl.p.fsm and getattr(ctrl, "fsm_state", None) == "LOST")
                   or bool(getattr(ctrl, "_gave_up", False))         # Pure Pursuit commit timeout
                   or bool(getattr(ctrl, "_lane_lost", False)))      # lane memory blind limit
        if a.rearm_on_lost and out.status == "lost" and latched:
            n_rearm += 1
            ctrl.reset()
        sent = Command(float(r["steering"]), float(r["throttle"]))
        ctrl.note_applied(t, sent)
        rec.append({"i": len(rec), "t": t, "rec_st": sent.steering, "rec_th": sent.throttle, "mode": r["mode"],
                    "ctrl_st": round(out.command.steering, 3), "ctrl_th": round(out.command.throttle, 3),
                    "status": out.status, "conf": round(est.confidence, 2)})
    out_f = Path(a.out) if a.out else race / f"replay_{cprof.name}.csv"
    with open(out_f, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rec[0]))
        w.writeheader()
        w.writerows(rec)
    print(f"{race.name}: {len(rec)} frames, controller {ctrl.name} ({cprof.name}); "
          f"control ms median {np.median(tms):.2f} p95 {np.percentile(tms, 95):.2f} max {np.max(tms):.2f}; "
          f"latched LOST re-armed {n_rearm}x; statuses "
          f"{ {s: sum(1 for x in rec if x['status'] == s) for s in sorted(set(x['status'] for x in rec))} }")
    hs = np.array([x["rec_st"] for x in rec])
    cs = np.array([x["ctrl_st"] for x in rec])
    if rec[0]["mode"] == "manual":
        tot_agree, tot_n, deltas, wrong = 0, 0, [], 0
        for i0, i1, s in human_turns(hs):
            seg = cs[i0:i1 + 1]
            agree = float(np.mean((np.sign(seg) == s) & (np.abs(seg) >= 0.3)))
            onset = None
            for k in range(max(0, i0 - 30), i1 - 1):
                if np.all((np.sign(cs[k:k + 3]) == s) & (np.abs(cs[k:k + 3]) >= 0.5)):
                    onset = k - i0
                    break
            wr = int(np.sum((np.sign(seg) == -s) & (np.abs(seg) >= 0.5)))
            wrong += wr
            tot_agree += agree * len(seg)
            tot_n += len(seg)
            if onset is not None:
                deltas.append(onset)
            print(f"  human turn {'R' if s > 0 else 'L'} frames {i0}-{i1}: agree {agree:.0%}  "
                  f"onset {'never' if onset is None else f'{onset:+d} frames'}  wrong-side frames {wr}")
        print(f"  TOTAL: side agreement {tot_agree / max(tot_n, 1):.0%} of human turn frames, "
              f"onset found in {len(deltas)}/{len(human_turns(hs))} turns (median {np.median(deltas) if deltas else float('nan'):+.0f} frames), "
              f"wrong-side frames {wrong}")
    if a.window:
        lo, hi = (int(v) for v in a.window.split("-"))
        for x in rec[lo:hi + 1:2]:
            print(f"  {x['i']:4d} rec {x['rec_st']:+.2f}/{x['rec_th']:.2f}  ctrl {x['ctrl_st']:+.2f}/{x['ctrl_th']:.2f} "
                  f"{x['status']:6s} conf {x['conf']:.2f}")
    print(f"-> {out_f}")


if __name__ == "__main__":
    main()
