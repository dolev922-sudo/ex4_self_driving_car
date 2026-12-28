"""ORACLE feasibility check (recovery R1, P4) - evaluation only, never scored.

Can the vehicle in the profile physically drive the track, with perfect knowledge of its pose?
Runs the privileged oracle (racelab.simulation.oracle) for each left-lock value, line and speed.

    python scripts/oracle_check.py --track-file tracks/pink_mat.json --profile configs/profiles/pink_v2.json
    python scripts/oracle_check.py ... --left-lock 12,18 --speeds 0.10,0.15,0.20,0.30 --lines centre,best
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from racelab.profile import Profile  # noqa: E402
from racelab.simulation.env import SimConfig, SimEnv  # noqa: E402
from racelab.simulation.oracle import ORACLE_LABEL, OracleDriver, run_oracle  # noqa: E402
from racelab.track_studio.spec import TrackSpec  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--track-file", default="tracks/pink_mat.json")
    ap.add_argument("--profile", default="configs/profiles/pink_v2.json")
    ap.add_argument("--left-lock", default="12,18", help="left full-lock angles to test (deg; KI-43)")
    ap.add_argument("--speeds", default="0.10,0.15,0.20,0.30", help="m/s")
    ap.add_argument("--lines", default="centre,best")
    ap.add_argument("--lookahead", type=float, default=0.06)
    ap.add_argument("--time", type=float, default=90.0)
    a = ap.parse_args()
    prof = Profile.load(a.profile)
    cam = prof.camera()
    tf = Path(a.track_file)
    track = TrackSpec.load(tf if tf.is_absolute() else ROOT / tf).to_track()
    print(ORACLE_LABEL)
    print(f"track {track.name}: length {track.length:.2f} m, width {track.width:.4f} m; profile {prof.name}")
    rows = []
    for ll in [float(v) for v in a.left_lock.split(",")]:
        vp = prof.vehicle_params(steer_full_left_deg=ll)
        for line in a.lines.split(","):
            for v in [float(s) for s in a.speeds.split(",")]:
                env = SimEnv(track, cam, vehicle=vp, config=SimConfig(), render=False)
                drv = OracleDriver(track, vp, speed_mps=v, line=line, lookahead_m=a.lookahead)
                r = run_oracle(env, drv, max_time=a.time)
                r.update(left_lock_deg=ll, right_lock_deg=vp.steer_full_right_deg, line=line, speed_mps=v)
                rows.append(r)
                t = f"{r['lap_times'][0]:.1f}s" if r["lap_times"] else "-"
                print(f"left {ll:4.1f}  {line:6s}  v {v:.2f}  laps {r['laps']}  lap {t:>6}  dep {r['departures']:2d}  "
                      f"valid {str(r['valid']):5s}  max offset {1000*r['max_footprint_offset_m']:.0f}/"
                      f"{1000*r['half_width_m']:.0f} mm  lock {100*r['steer_saturated_frac']:.0f}%")
    out = ROOT / "recordings" / "oracle" / time.strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    (out / "oracle.json").write_text(json.dumps({"label": ORACLE_LABEL, "args": vars(a),
                                                 "profile": prof.effective(), "rows": rows}, indent=2))
    print(f"-> {out / 'oracle.json'}")


if __name__ == "__main__":
    main()
