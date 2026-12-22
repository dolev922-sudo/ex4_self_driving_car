"""Build ``tracks/pink_mat.json`` (+ ``pink_mat_texture.jpg``): the pink office mat used for the
autonomous runs of 2026-12-22, traced from the owner's top-down phone photo.

How (all from the photo, no hand-picked track points):

1. black marks on the mat; small blobs = centre-line dashes, long ones = edge lines;
2. dashes chained in the driving direction, starting next to the car (left straight, heading
   up the photo = first turn right, as in the real runs);
3. each point moved to the midpoint between the two edge lines along the normal (the
   hand-drawn dashes are a few mm off centre); smoothed; road width = median line distance;
4. scale: the tape-measured road width (``--road-width-m``); the car length is a cross-check.
5. **SI metres** (recovery R1): the camera now uses the measured lens height, so the simulator
   and the live system share real units (the earlier 0.73 camera-model scale is withdrawn).
6. the photo itself (cropped to the mat + floor margin, no people) is the world texture,
   so lines, dashes and the sign look like the real mat.

    python scripts/make_pink_mat_track.py <photo> [--road-width-m 0.1185]
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from racelab.simulation.track import TrackStyle  # noqa: E402
from racelab.track_studio.image_import import _resample, _smooth_closed  # noqa: E402
from racelab.track_studio.spec import TrackSpec  # noqa: E402

CAR_LENGTH_M = 0.0656


def mat_mask(img: np.ndarray) -> tuple[np.ndarray, tuple[int, int, int, int]]:
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    pink = (((hsv[..., 0] > 150) | (hsv[..., 0] < 8)) & (hsv[..., 1] > 40) & (hsv[..., 2] > 120)).astype(np.uint8)
    n, lab, st, _ = cv2.connectedComponentsWithStats(pink)
    k = 1 + int(np.argmax(st[1:, 4]))
    m = cv2.morphologyEx((lab == k).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((25, 25), np.uint8))
    return m, tuple(int(v) for v in st[k, :4])


def dashes_and_lines(img: np.ndarray, mat: np.ndarray):
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    inner = cv2.erode(mat, np.ones((9, 9), np.uint8))
    dark = ((g < 100) & (inner > 0)).astype(np.uint8)
    dark = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    n, lab, st, cen = cv2.connectedComponentsWithStats(dark)
    dashes = [cen[i] for i in range(1, n) if 40 < st[i, 4] <= 1500 and max(st[i, 2], st[i, 3]) <= 150]
    return np.array(dashes), (g < 100).astype(np.uint8)


def chain(d: np.ndarray, start_xy, heading=(0.0, -1.0)) -> np.ndarray:
    cur = d[int(np.argmin(np.hypot(*(d - start_xy).T)))]
    hd = np.asarray(heading, float)
    used, out = {tuple(cur)}, [cur]
    for _ in range(len(d)):
        v = d - cur
        dist = np.hypot(v[:, 0], v[:, 1])
        cosang = (v @ hd) / np.maximum(dist, 1e-6)
        cand = [(dist[k], k) for k in range(len(d))
                if tuple(d[k]) not in used and 15 < dist[k] < 150 and cosang[k] > 0.2]
        if not cand:
            break
        k = min(cand)[1]
        hd = (d[k] - cur) / dist[k]
        cur = d[k]
        used.add(tuple(cur))
        out.append(cur)
        if len(out) > 10 and np.hypot(*(cur - out[0])) < 80:
            break
    return np.array(out)


def centre_between_lines(c: np.ndarray, line: np.ndarray, wmin=90, wmax=160):
    t = np.roll(c, -1, 0) - np.roll(c, 1, 0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    nrm = np.stack([-t[:, 1], t[:, 0]], 1)
    mids, ws = [], []
    for p, nv in zip(c, nrm):
        hit = []
        for sgn in (1, -1):
            for r in range(25, 100):
                q = p + sgn * r * nv
                x, y = int(round(q[0])), int(round(q[1]))
                if 0 <= x < line.shape[1] and 0 <= y < line.shape[0] and line[y, x]:
                    hit.append(sgn * r)
                    break
        if len(hit) == 2 and wmin <= hit[0] - hit[1] <= wmax:
            mids.append(p + nv * (hit[0] + hit[1]) / 2)
            ws.append(hit[0] - hit[1])
        else:
            mids.append(p)
            ws.append(np.nan)
    return np.array(mids), np.array(ws, float)


def _pink(img: np.ndarray) -> np.ndarray:
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    return ((hsv[..., 0] > 150) | (hsv[..., 0] < 8)) & (hsv[..., 1] > 40) & (hsv[..., 2] > 90)


def colour_match(tex: np.ndarray, mat: np.ndarray, videos: list[str]):
    """Per-channel affine map (texture -> FPV camera) fitted on two anchors: the mat's pink
    (median) and the black marker (1st percentile); backdrop colours from the frames' top."""
    frames = []
    for v in videos:
        c = cv2.VideoCapture(v)
        ok, f = c.read()
        if ok:
            frames.append(f)
    if not frames:
        return tex, None
    h = frames[0].shape[0]
    low = [f[int(0.6 * h):] for f in frames]
    real_pink = np.median(np.vstack([f[_pink(f)] for f in low]), 0)
    real_dark = np.percentile(np.vstack([f.reshape(-1, 3) for f in low]), 1, axis=0)
    m = mat > 0
    tex_pink = np.median(tex[m & _pink(tex)], 0)
    tex_dark = np.percentile(tex[m].reshape(-1, 3), 1, axis=0)
    a = (real_pink - real_dark) / np.maximum(tex_pink - tex_dark, 1)
    b = real_dark - a * tex_dark
    out = np.clip(tex.astype(np.float32) * a + b, 0, 255).astype(np.uint8)
    top = np.median(np.vstack([f[: int(0.2 * h)].reshape(-1, 3) for f in frames]), 0)
    mid = np.median(np.vstack([f[int(0.35 * h): int(0.52 * h)].reshape(-1, 3) for f in frames]), 0)
    rgb = lambda bgr: [int(bgr[2]), int(bgr[1]), int(bgr[0])]  # noqa: E731
    print(f"colour match: gain {np.round(a, 2)} offset {np.round(b, 1)}")
    return out, (rgb(top), rgb(mid))


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("photo")
    ap.add_argument("--car-px", type=float, default=72.3, help="car length in the photo (px)")
    ap.add_argument("--car-xy", type=float, nargs=2, default=(505, 1300), help="a point next to the car (px)")
    ap.add_argument("--car-box", type=int, nargs=4, default=(460, 1284, 505, 1374),
                    help="x0 y0 x1 y1 of the car in the photo: painted out of the texture (the simulated "
                         "camera would otherwise see it as a dark blob on the road)")
    ap.add_argument("--road-width-m", type=float, default=0.1185,
                    help="tape-measured road width (VERIFIED-USER 0.113-0.124 m, nominal 0.1185) = the traced "
                         "line-to-line width in the photo -> metres per pixel (0 = use the car length instead)")
    ap.add_argument("--out", default=str(ROOT / "tracks" / "pink_mat.json"))
    ap.add_argument("--colour-ref", nargs="*", default=[],
                    help="real car videos (original.mp4): match the texture's mat/line colours and the "
                         "backdrop to what the FPV camera sees")
    a = ap.parse_args()
    img = cv2.imread(a.photo, cv2.IMREAD_COLOR)
    if img is None:
        sys.exit(f"cannot read {a.photo}")
    mat, (mx, my, mw, mh) = mat_mask(img)
    d, line = dashes_and_lines(img, mat)
    P = chain(d, np.array(a.car_xy, float))
    if len(P) < 0.8 * len(d) or np.hypot(*(P[-1] - P[0])) > 120:
        sys.exit(f"dash chain did not close ({len(P)} of {len(d)} dashes)")
    c0 = _smooth_closed(_resample(P.astype(float), 400), 3)
    mids, ws = centre_between_lines(c0, line)
    cent_px = _smooth_closed(_resample(mids, 400), 5)
    width_px = float(np.nanmedian(ws))
    car_m_per_px = CAR_LENGTH_M / a.car_px
    real_m_per_px = a.road_width_m / width_px if a.road_width_m > 0 else car_m_per_px
    res = real_m_per_px                            # SI metres per photo pixel
    # texture: the mat plus a floor margin (no people in the crop)
    pad = 60
    x0p, y0p = max(0, mx - pad), max(0, my - pad)
    x1p, y1p = min(img.shape[1], mx + mw + pad), min(img.shape[0], my + mh + pad)
    clean = img.copy()
    x0c, y0c, x1c, y1c = a.car_box
    box = np.zeros(img.shape[:2], np.uint8)
    box[y0c:y1c, x0c:x1c] = 1
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    not_pink = ~(((hsv[..., 0] > 150) | (hsv[..., 0] < 8)) & (hsv[..., 1] > 40) & (hsv[..., 2] > 120))
    car = cv2.dilate((box.astype(bool) & not_pink).astype(np.uint8), np.ones((5, 5), np.uint8)) & box
    if car.any():
        clean = cv2.inpaint(img, car, 9, cv2.INPAINT_TELEA)
    tex = clean[y0p:y1p, x0p:x1p]
    backdrop = None
    if a.colour_ref:
        tex, backdrop = colour_match(tex, mat[y0p:y1p, x0p:x1p], a.colour_ref)
    out = Path(a.out)
    tex_name = out.stem + "_texture.jpg"
    cv2.imwrite(str(out.parent / tex_name), tex, [cv2.IMWRITE_JPEG_QUALITY, 92])
    # world coords (model units, y up), origin at the texture's top-left
    hpx = tex.shape[0]
    cw = np.stack([(cent_px[:, 0] - x0p) * res, (hpx - (cent_px[:, 1] - y0p)) * res], 1)
    step = max(1, int(round(len(cw) / (np.hypot(*np.diff(cw, axis=0).T).sum() / 0.02))))
    off_mat = mat[y0p:y1p, x0p:x1p] == 0                  # floor margin of the (matched) texture
    floor = tuple(int(v) for v in np.median(tex[off_mat], 0)[::-1])
    style = TrackStyle(road=(230, 150, 175), ground=(230, 150, 175), floor=floor,
                       edge_line=(25, 25, 25), centre_line=(25, 25, 25), kerb_min_curv=1e9)
    spec = TrackSpec(cw[::step], width_px * res, "pink_mat", style, source={
        "kind": "photo-trace", "photo": Path(a.photo).name, "script": "scripts/make_pink_mat_track.py",
        "scale": (f"road {width_px:.1f} px = {a.road_width_m} m (VERIFIED-USER tape, 0.113-0.124)"
                  if a.road_width_m > 0 else f"car {a.car_px} px = {CAR_LENGTH_M} m")
                 + f"; {real_m_per_px*1000:.3f} mm/px; car-length check {car_m_per_px*1000:.3f} mm/px",
        "road_width_m": round(width_px * real_m_per_px, 4),
        "texture": {"file": tex_name, "x0": 0.0, "y1": round(hpx * res, 6), "res": res,
                    **({"sky_top": backdrop[0], "sky_bottom": backdrop[1]} if backdrop else {}),
                    "colour_ref": [Path(v).parent.name for v in a.colour_ref]}},
        notes="Pink office mat, autonomous runs 2026-12-22. SI metres (recovery R1).")
    spec.save(out)
    tr = spec.to_track()
    print(f"saved {out} + {tex_name}: length {tr.length:.2f} m, width {spec.width:.4f} m "
          f"(car-length scale would give {width_px * car_m_per_px:.4f} m), "
          f"{len(P)}/{len(d)} dashes, widths found {np.isfinite(ws).mean():.0%}")


if __name__ == "__main__":
    main()
