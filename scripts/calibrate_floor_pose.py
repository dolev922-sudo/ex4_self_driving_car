"""Camera mount pose (height, pitch, roll) from a straight floor edge at known distances.

Recording: ``scripts/record_calib.py floor_08`` / ``floor_15`` / ``floor_25`` with the car on the
pink board facing a long edge, front bumper 8 / 15 / 25 cm from the edge (the number in the folder
name, in cm). The pink-to-floor edge is found per column (Lab a*), its pixels are turned into rays
with the calibrated fisheye lens, and height, pitch and roll (shared) plus a small yaw per placement
(prior sigma 3 deg) are fitted so that every edge lies on its line. Video only; no car commands.

Usage:
  python scripts/calibrate_floor_pose.py recordings/calib/floor_08_* recordings/calib/floor_15_* \
      recordings/calib/floor_25_* [--intrinsics configs/camera/xk6401_intrinsics_20261223.json]
      [--lens-back-mm 16.5] [--max-field-deg 45] [--out FILE]
"""

from __future__ import annotations

import argparse
import json
import math
import re
from pathlib import Path

import cv2
import numpy as np


def find_edge(folder: Path, a_thresh: float = 15.0):
    ims = np.stack([cv2.imread(str(f)) for f in sorted(folder.glob("*.jpg"))]).astype(np.float32)
    im = np.median(ims, 0).astype(np.uint8)
    a = cv2.cvtColor(cv2.GaussianBlur(im, (5, 5), 0), cv2.COLOR_BGR2Lab).astype(np.float32)[:, :, 1] - 128
    H, W = a.shape
    pink = a > a_thresh
    us, vs = [], []
    for u in range(20, W - 20, 4):
        col = pink[:, u]
        if not col[-5:].all():
            continue
        v = H - 1
        while v > 0 and col[v - 1]:
            v -= 1
        if v < H * 0.4 or v < 24:
            continue
        lo, hi = np.median(a[v - 20:v - 4, u]), np.median(a[v + 4:v + 20, u])
        mid = (lo + hi) / 2
        seg = a[v - 8:v + 8, u]
        k = np.flatnonzero(seg >= mid)
        if k.size == 0:
            continue
        k = int(k[0])
        vv = v - 8 + k - ((seg[k] - mid) / (seg[k] - seg[k - 1] + 1e-6) if k > 0 else 0.0)
        us.append(u); vs.append(float(vv))
    return np.array(us, float), np.array(vs, float)


def ground(ray, h, p, r):
    c, s = math.cos(r), math.sin(r)
    x = ray[:, 0] * c - ray[:, 1] * s
    y = ray[:, 0] * s + ray[:, 1] * c
    z = ray[:, 2]
    cp, sp = math.cos(p), math.sin(p)
    vy = y * cp - z * sp
    vz = y * sp + z * cp
    t = h / vy
    return t * x, t * vz


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("folders", nargs="+")
    ap.add_argument("--intrinsics", default="configs/camera/xk6401_intrinsics_20261223.json")
    ap.add_argument("--lens-back-mm", type=float, default=16.5)
    ap.add_argument("--max-field-deg", type=float, default=45.0)
    ap.add_argument("--yaw-prior-deg", type=float, default=3.0)
    ap.add_argument("--out")
    a = ap.parse_args()
    k = json.loads(Path(a.intrinsics).read_text())
    K = np.array(k["K"]); D = np.array(k["D"]).reshape(4, 1); H = k["image_size"][1]
    sets = []
    for f in a.folders:
        f = Path(f)
        dist = int(re.search(r"floor_(\d+)", f.name).group(1)) / 100 + a.lens_back_mm / 1000
        us, vs = find_edge(f)
        n = cv2.fisheye.undistortPoints(np.c_[us, vs][:, None, :], K, D).reshape(-1, 2)
        ray = np.c_[n, np.ones(len(n))]
        keep = np.degrees(np.arctan(np.hypot(n[:, 0], n[:, 1]))) <= a.max_field_deg
        sets.append((f.name, dist, ray[keep]))
        print(f"{f.name}: edge at {len(us)} columns ({int(keep.sum())} within {a.max_field_deg:.0f} deg), "
              f"camera-to-edge {1000 * dist:.1f} mm")

    def resid(th, use):
        out = []
        for i, (_, dist, ray) in enumerate(use):
            X, Z = ground(ray, th[0], th[1], th[2])
            ps = th[3 + i]
            out.append((Z * math.cos(ps) - X * math.sin(ps) - dist) / dist)
        out.append(0.1 * np.asarray(th[3:]) / math.radians(a.yaw_prior_deg))
        return np.concatenate(out)

    def fit(use):
        th = np.array([0.03, 0.07, 0.0] + [0.0] * len(use))
        for _ in range(60):
            r0 = resid(th, use)
            J = np.zeros((r0.size, th.size))
            for j in range(th.size):
                d = np.zeros_like(th); d[j] = 1e-7
                J[:, j] = (resid(th + d, use) - r0) / 1e-7
            step = np.linalg.lstsq(J, -r0, rcond=None)[0]
            th += step
            if np.abs(step).max() < 1e-11:
                break
        return th

    th = fit(sets)
    deg = math.degrees
    hz = cv2.fisheye.distortPoints(np.array([[[0.0, math.tan(th[1])]]]), K, D).reshape(2)[1]
    print(f"height {1000 * th[0]:.1f} mm, pitch up {deg(th[1]):.2f} deg, roll {deg(th[2]):+.2f} deg, "
          f"yaw per placement {[round(deg(v), 1) for v in th[3:]]} deg; horizon row {hz:.1f} px = {hz / H:.4f} H")
    for i, (name, dist, ray) in enumerate(sets):
        X, Z = ground(ray, th[0], th[1], th[2]); ps = th[3 + i]
        Zr = Z * math.cos(ps) - X * math.sin(ps)
        print(f"  {name}: edge distance median {1000 * np.median(Zr):.1f} mm (true {1000 * dist:.1f}), "
              f"rms {1000 * np.sqrt(np.mean((Zr - dist) ** 2)):.1f} mm")
    loo = []
    if len(sets) >= 3:
        for i in range(len(sets)):
            t2 = fit(sets[:i] + sets[i + 1:])
            X, Z = ground(sets[i][2], t2[0], t2[1], t2[2])
            loo.append((sets[i][0], t2[0], t2[1], float(np.median(Z)), sets[i][1]))
            print(f"  leave out {sets[i][0]}: height {1000 * t2[0]:.1f} mm pitch {deg(t2[1]):.2f} deg -> "
                  f"predicted {1000 * np.median(Z):.1f} mm (true {1000 * sets[i][1]:.1f})")
    if a.out:
        Path(a.out).write_text(json.dumps({
            "schema_version": 1, "status": "PROVISIONAL (3 placements; leave-one-out spread below)",
            "intrinsics": a.intrinsics, "folders": [s[0] for s in sets], "lens_back_mm": a.lens_back_mm,
            "height_m": round(float(th[0]), 5), "pitch_up_deg": round(deg(th[1]), 3),
            "roll_deg": round(deg(th[2]), 3), "yaw_per_placement_deg": [round(deg(v), 2) for v in th[3:]],
            "horizon_row_px": round(float(hz), 1), "horizon_frac": round(float(hz / H), 4),
            "leave_one_out": [{"left_out": n, "height_m": round(float(h), 5), "pitch_up_deg": round(deg(p), 3),
                               "predicted_m": round(z, 4), "true_m": round(d, 4)} for n, h, p, z, d in loo],
        }, indent=2) + "\n", encoding="utf-8")
        print("saved", a.out)


if __name__ == "__main__":
    main()
