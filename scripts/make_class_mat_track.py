"""Build ``tracks/class_mat.json``: the class race mat, traced from the top-down photo in the
assignment PDF (I2SE_Exe4, page 1, top-right).

The centreline was measured by eye on that photo (372 x 522 px crop) as straights, circular
arcs and two Bezier blends, then scaled by the road width. Provenance and status:

* shape / topology / driving direction (chevrons on the mat): traced, VERIFIED by overlay;
* scale: road width 48 px on the photo = 0.14 m (owner measured 0.12-0.16 m on 2026-12-21; the
  earlier 0.27 m video estimate was wrong, KI-36) -> every length and radius scales with that number;
* the photo has slight perspective (keystone, ~5 %), not corrected.

    python scripts/make_class_mat_track.py [--road-width 0.14]
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from racelab.simulation.track import Track  # noqa: E402
from racelab.track_studio.feasibility import check  # noqa: E402
from racelab.track_studio.image_import import _smooth_closed  # noqa: E402
from racelab.track_studio.spec import TrackSpec  # noqa: E402

ROAD_WIDTH_PX = 48.0
START_PX = (54, 195)      # chequered start/finish line on the left straight
def arc(c, r, a0, a1, step=8):
    n = max(2, int(abs(a1 - a0) / step) + 1)
    a = np.radians(np.linspace(a0, a1, n))
    return [(c[0] + r * np.cos(t), c[1] + r * np.sin(t)) for t in a]
def bezier(p0, d0, p3, d3, k, step=6):
    """Cubic from p0 (heading d0) to p3 (arriving with heading d3); k = handle length."""
    p0, p3 = np.array(p0, float), np.array(p3, float)
    p1, p2 = p0 + k * np.array(d0, float), p3 - k * np.array(d3, float)
    n = max(3, int(np.hypot(*(p3 - p0)) / step) + 1)
    t = np.linspace(0, 1, n)[:, None]
    return [tuple(v) for v in (1-t)**3*p0 + 3*(1-t)**2*t*p1 + 3*(1-t)*t**2*p2 + t**3*p3]
def line(p, q, step=6):
    n = max(2, int(np.hypot(q[0]-p[0], q[1]-p[1]) / step) + 1)
    return [(p[0] + (q[0]-p[0]) * t, p[1] + (q[1]-p[1]) * t) for t in np.linspace(0, 1, n)]
segs = [
    line((54, 405), (54, 95)),                 # left straight (finish line at y 195)
    arc((84, 95), 30, 180, 270),               # top-left corner
    line((84, 65), (228, 66)),                 # top row
    arc((228, 104), 38, 270, 464),             # top-right hairpin (ends heading 14 deg up-left)
    bezier((228 + 38*np.cos(np.radians(464)), 104 + 38*np.sin(np.radians(464))),
           (-np.cos(np.radians(14)), -np.sin(np.radians(14))), (169, 117), (-1, 0), 25),  # sloped row
    arc((169, 155), 38, 270, 90),              # left U-turn
    line((169, 193), (210, 194)),              # row B
    arc((210, 228), 34, 270, 450),             # right U-turn
    line((210, 262), (137, 263)),              # row C
    arc((137, 290), 27, 270, 90),              # left U-turn
    line((137, 317), (252, 317)),              # row D
    arc((252, 344), 27, 270, 360),             # corner into the right side
    line((279, 344), (279, 402)),              # right side
    arc((257, 402), 22, 0, 90),                # bottom-right corner
    bezier((257, 424), (-1, 0), (160, 407), (-1, 0), 40),         # bottom row (bump around the trees)
    bezier((160, 407), (-1, 0), (79, 430), (-1, 0), 35),
    arc((79, 405), 25, 90, 180),               # bottom-left corner
]
P = []
for s in segs:
    P += s[1:] if P else s
P = np.array(P[:-1])


def build(road_width_m: float = 0.14) -> TrackSpec:
    mpp = road_width_m / ROAD_WIDTH_PX
    pts = P[::-1].copy()                                  # driving direction
    i0 = int(np.argmin(np.hypot(pts[:, 0] - START_PX[0], pts[:, 1] - START_PX[1])))
    world = np.stack([pts[:, 0] * mpp, -pts[:, 1] * mpp], axis=1)   # image y down -> Y up
    tr = Track(np.roll(world, -i0, axis=0), road_width_m, name="class_mat")
    tr = Track(_smooth_closed(tr.centre, 0.01 / tr.ds), road_width_m, name="class_mat")
    spec = TrackSpec.from_track(tr, spacing=0.05, source={
        "kind": "traced", "from": "assignment PDF photo (I2SE_Exe4 p.1)", "road_width_px": ROAD_WIDTH_PX,
        "metres_per_px": mpp, "scale": f"road width {road_width_m} m (PROVISIONAL unless measured)"})
    spec.notes = ("Class race mat traced from the assignment photo. Driving direction from the mat's "
                  "chevrons: down the left straight from the chequered line. Scale PROVISIONAL.")
    return spec.translated_to_origin()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--road-width", type=float, default=0.14, help="real road width (m)")
    ap.add_argument("--out", default=str(ROOT / "tracks" / "class_mat.json"))
    a = ap.parse_args()
    spec = build(a.road_width)
    spec.save(a.out)
    tr = spec.to_track()
    rep = check(tr)
    print(f"saved {a.out}: length {tr.length:.2f} m, width {spec.width} m, feasible (sim car): {rep.ok}")
    for c in rep.checks:
        if not c.ok:
            print(f"  [{c.severity}] {c.name}: {c.message}")


if __name__ == "__main__":
    main()
