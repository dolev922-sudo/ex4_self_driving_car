"""Build ``tracks/white_mat.json`` (+ ``white_mat_texture.jpg``): the owner's white mat (black edge lines, black
dashed centre line, no colour), traced from the owner's top-down phone photo of 2026-12-24.

1. perspective removed with four floor-tile joints (tiles assumed square);
2. scale: the road width (``--road-width-m``). It was NOT measured on this mat: ASSUMPTION, the pink mat's 0.1185 m
   (median line-to-line distance = this width);
3. dashes chained clockwise from the left straight, centred between the edge lines, as in make_pink_mat_track.py;
4. the photo is the texture; its brightness is matched to a real white mat seen by the car (Lab L ~174).

    python scripts/make_white_mat_track.py <photo> [--road-width-m 0.1185]
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "scripts")]

from make_pink_mat_track import centre_between_lines, chain  # noqa: E402
from racelab.simulation.track import TrackStyle  # noqa: E402
from racelab.track_studio.image_import import _resample, _smooth_closed  # noqa: E402
from racelab.track_studio.spec import TrackSpec  # noqa: E402

# tile joints in the photo (px) and their place in tiles: left/right joint, rows 0 and 1
JOINTS_PX = np.float32([(97, 260), (1195, 293), (1236, 802), (17, 775)])
JOINTS_TILES = np.float32([(0, 0), (2, 0), (2, 1), (0, 1)])
TILE_PX = 640
MAT_L = 174.0          # brightness of a white mat in front of the car (recordings of 2026-12-21)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("photo")
    ap.add_argument("--road-width-m", type=float, default=0.1185)
    ap.add_argument("--out", default=str(ROOT / "tracks" / "white_mat.json"))
    ap.add_argument("--debug", action="store_true")
    a = ap.parse_args()
    img = cv2.imread(a.photo, cv2.IMREAD_COLOR)
    if img is None:
        sys.exit(f"cannot read {a.photo}")
    off = np.float32([-0.15, 0.45])
    M = cv2.getPerspectiveTransform(JOINTS_PX, (JOINTS_TILES + off) * TILE_PX)
    top = cv2.warpPerspective(img, M, (int(2.3 * TILE_PX), int(3.6 * TILE_PX)), flags=cv2.INTER_AREA)
    print("check: third-row joint (1288,1420) lands on tile",
          np.round(cv2.perspectiveTransform(np.float32([[(1288, 1420)]]), M)[0, 0] / TILE_PX - off, 2), "expected (2, 2)")
    g = cv2.cvtColor(top, cv2.COLOR_BGR2GRAY)
    white = cv2.morphologyEx((g > 185).astype(np.uint8), cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))
    white = cv2.morphologyEx(white, cv2.MORPH_CLOSE, np.ones((25, 25), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(white)
    k = 1 + int(np.argmax(st[1:, 4]))
    ys, xs = np.nonzero(lab == k)                  # the mat is convex: its hull has no holes at shadows and dashes
    mat = np.zeros(g.shape, np.uint8)
    cv2.fillConvexPoly(mat, cv2.convexHull(np.stack([xs, ys], 1).astype(np.int32)), 1)
    mx, my, mw, mh = (int(v) for v in st[k, :4])
    inner = cv2.erode(mat, np.ones((9, 9), np.uint8))
    hat = cv2.morphologyEx(g, cv2.MORPH_CLOSE, np.ones((21, 21), np.uint8)).astype(int) - g      # darker than around it
    dark = ((hat > 35) & (inner > 0)).astype(np.uint8)
    n, _, st, cen = cv2.connectedComponentsWithStats(dark)
    size = np.maximum(st[:, 2], st[:, 3])
    d = np.array([cen[i] for i in range(1, n) if st[i, 4] > 40 and 14 < size[i] <= 110])
    line = cv2.dilate(np.isin(cv2.connectedComponents(dark)[1], [i for i in range(1, n) if size[i] > 110]).astype(np.uint8),
                      np.ones((3, 3), np.uint8))
    if a.debug:
        for i in sorted(range(1, n), key=lambda i: cen[i][1]):
            if st[i, 4] > 25:
                print(cen[i].round(), st[i, 2:5])
    left = d[np.argsort(d[:, 0])[: len(d) // 3]]
    start = left[int(np.argmin(np.abs(left[:, 1] - (my + 0.6 * mh))))]
    P = chain(d, start)
    print(f"{len(P)} of {len(d)} dashes chained, gap at the end {np.hypot(*(P[-1] - P[0])):.0f} px")
    c0 = _smooth_closed(_resample(P.astype(float), 400), 3)
    mids, ws = centre_between_lines(c0, line, 80, 220)
    c = _smooth_closed(_resample(mids, 400), 5)
    width_px = float(np.nanmedian(ws))
    res = a.road_width_m / width_px
    pad = 60
    x0, y0, x1, y1 = max(0, mx - pad), max(0, my - pad), min(top.shape[1], mx + mw + pad), min(top.shape[0], my + mh + pad)
    L = cv2.cvtColor(top[y0:y1, x0:x1], cv2.COLOR_BGR2LAB).astype(np.float32)
    L[..., 0] *= MAT_L / float(np.median(L[..., 0][mat[y0:y1, x0:x1] > 0]))
    tex = cv2.cvtColor(np.clip(L, 0, 255).astype(np.uint8), cv2.COLOR_LAB2BGR)
    out = Path(a.out)
    tex_name = out.stem + "_texture.jpg"
    cv2.imwrite(str(out.parent / tex_name), tex, [cv2.IMWRITE_JPEG_QUALITY, 92])
    h = tex.shape[0]
    cw = np.stack([(c[:, 0] - x0) * res, (h - (c[:, 1] - y0)) * res], 1)
    step = max(1, int(round(len(cw) / (np.hypot(*np.diff(cw, axis=0).T).sum() / 0.02))))
    floor = tuple(int(v) for v in np.median(tex[mat[y0:y1, x0:x1] == 0], 0)[::-1])
    style = TrackStyle(road=(172, 172, 172), ground=(172, 172, 172), floor=floor, edge_line=(35, 35, 35),
                       centre_line=(35, 35, 35), kerb_min_curv=1e9)
    spec = TrackSpec(cw[::step], a.road_width_m, "white_mat", style, source={
        "kind": "photo-trace", "photo": Path(a.photo).name, "script": "scripts/make_white_mat_track.py",
        "scale": f"road {width_px:.1f} px = {a.road_width_m} m (ASSUMPTION: width of the pink mat; not measured here)",
        "road_width_m": a.road_width_m,
        "texture": {"file": tex_name, "x0": 0.0, "y1": round(h * res, 6), "res": res,
                    "sky_top": [120, 120, 115], "sky_bottom": [105, 103, 98]}},
        notes="White mat, owner's photo 2026-12-24. Lengths depend on the assumed road width.")
    spec.save(out)
    tr = spec.to_track()
    print(f"saved {out}: length {tr.length:.2f} m, line widths {np.nanpercentile(ws, [10, 50, 90]).round() * res * 100} cm, "
          f"found {np.isfinite(ws).mean():.0%}, mat {mw * res:.2f} x {mh * res:.2f} m, tile {TILE_PX * res:.2f} m")


if __name__ == "__main__":
    main()
