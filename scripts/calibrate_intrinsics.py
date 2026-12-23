"""Lens (intrinsic) calibration from checkerboard frames — OpenCV fisheye (Kannala-Brandt).

Usage:
  python scripts/calibrate_intrinsics.py recordings/calib/intrinsics_YYYYMMDD_HHMMSS \
      --square-mm 26.8 [--inner 9x6] [--out configs/camera/xk6401_intrinsics_YYYYMMDD.json]

Reads frames only (no car commands). Detects corners with findChessboardCornersSB, calibrates the
fisheye model (RECOMPUTE_EXTRINSIC | FIX_SKEW), drops views whose error is > 3x the median and
re-fits, reports RMS, FOV, coverage and the spread of 20 half-sample re-fits, and compares with
the pinhole (k1-k3) and rational models.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np

FLAGS = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW
CRIT = (cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 200, 1e-9)


def fisheye_fit(obj, img, size):
    K = np.zeros((3, 3)); D = np.zeros((4, 1))
    rms, K, D, rv, tv = cv2.fisheye.calibrate([o[:, None, :] for o in obj], img, size, K, D,
                                              flags=FLAGS, criteria=CRIT)
    return rms, K, D, rv, tv


def view_errors(obj, img, K, D, rv, tv):
    out = []
    for o, i, r, t in zip(obj, img, rv, tv):
        p, _ = cv2.fisheye.projectPoints(o[:, None, :], r, t, K, D)
        out.append(float(np.sqrt(np.mean(np.sum((p.reshape(-1, 2) - i.reshape(-1, 2)) ** 2, 1)))))
    return np.array(out)


def fov_deg(K, D, size):
    W, H = size
    cx, cy = K[0, 2], K[1, 2]

    def theta(u, v):
        n = cv2.fisheye.undistortPoints(np.array([[[u, v]]], np.float64), K, D).reshape(2)
        return math.atan(math.hypot(*n))

    h = math.degrees(theta(0, cy) + theta(W - 1, cy))
    v = math.degrees(theta(cx, 0) + theta(cx, H - 1))
    d = math.degrees(theta(0, 0) + theta(W - 1, H - 1))
    return h, v, d


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("folder")
    ap.add_argument("--square-mm", type=float, required=True)
    ap.add_argument("--inner", default="9x6")
    ap.add_argument("--out")
    ap.add_argument("--resamples", type=int, default=20)
    a = ap.parse_args()
    nx, ny = (int(v) for v in a.inner.split("x"))
    objp = np.zeros((nx * ny, 3), np.float64)
    objp[:, :2] = np.mgrid[0:nx, 0:ny].T.reshape(-1, 2) * a.square_mm / 1000.0

    files = sorted(Path(a.folder).glob("*.jpg"))
    obj, img, names, size = [], [], [], None
    for f in files:
        g = cv2.imread(str(f), cv2.IMREAD_GRAYSCALE)
        size = (g.shape[1], g.shape[0])
        ok, c = cv2.findChessboardCornersSB(g, (nx, ny), cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE
                                            | cv2.CALIB_CB_ACCURACY)
        if ok:
            obj.append(objp.copy()); img.append(c.reshape(-1, 1, 2).astype(np.float64)); names.append(f.name)
    print(f"board found in {len(obj)}/{len(files)} frames, image {size}")

    rms, K, D, rv, tv = fisheye_fit(obj, img, size)
    e = view_errors(obj, img, K, D, rv, tv)
    keep = e <= 3 * np.median(e)
    print(f"first fit RMS {rms:.3f} px; dropping {int((~keep).sum())} views (> 3x median {np.median(e):.3f})")
    obj = [o for o, k in zip(obj, keep) if k]; img = [i for i, k in zip(img, keep) if k]
    rms, K, D, rv, tv = fisheye_fit(obj, img, size)
    hf, vf, df = fov_deg(K, D, size)
    dist = [float(np.linalg.norm(t)) * 1000 for t in tv]
    pts = np.concatenate([i.reshape(-1, 2) for i in img])
    gx = np.clip((pts[:, 0] / size[0] * 8).astype(int), 0, 7); gy = np.clip((pts[:, 1] / size[1] * 5).astype(int), 0, 4)
    cover = len(set(zip(gx, gy)))
    print(f"fisheye: {len(obj)} views, RMS {rms:.3f} px")
    print(f"  K fx {K[0,0]:.1f} fy {K[1,1]:.1f} cx {K[0,2]:.2f} cy {K[1,2]:.2f}")
    print(f"  D {np.round(D.ravel(), 5).tolist()}")
    print(f"  principal point offset from centre ({K[0,2]-size[0]/2:+.1f}, {K[1,2]-size[1]/2:+.1f}) px")
    print(f"  FOV h {hf:.1f} v {vf:.1f} diag {df:.1f} deg; board distance {min(dist):.0f}-{max(dist):.0f} mm; "
          f"coverage {cover}/40 cells (8x5)")

    rng = np.random.default_rng(0); st = []
    for _ in range(a.resamples):
        idx = rng.choice(len(obj), len(obj) // 2, replace=False)
        _, k2, d2, _, _ = fisheye_fit([obj[i] for i in idx], [img[i] for i in idx], size)
        st.append((k2[0, 0], k2[0, 2], k2[1, 2], *fov_deg(k2, d2, size)[:2]))
    st = np.array(st); m, s = st.mean(0), st.std(0)
    print(f"  half-sample x{a.resamples}: fx {m[0]:.1f}±{s[0]:.1f} cx {m[1]:.1f}±{s[1]:.1f} cy {m[2]:.1f}±{s[2]:.1f} "
          f"HFOV {m[3]:.1f}±{s[3]:.1f} VFOV {m[4]:.1f}±{s[4]:.1f}")

    obj32 = [o.astype(np.float32) for o in obj]; img32 = [i.astype(np.float32) for i in img]
    rp, Kp, _, _, _ = cv2.calibrateCamera(obj32, img32, size, None, None)
    rr, _, _, _, _ = cv2.calibrateCamera(obj32, img32, size, None, None, flags=cv2.CALIB_RATIONAL_MODEL)
    print(f"  compare: pinhole k1-k3 RMS {rp:.3f} (fx {Kp[0,0]:.1f}); rational RMS {rr:.3f}")

    if a.out:
        d = {"schema_version": 1, "name": "xk6401_intrinsics", "model": "fisheye_kb",
             "status": "VERIFIED (measured; this car and camera mount)", "date": time.strftime("%Y-%m-%d"),
             "source": str(Path(a.folder)).replace("\\", "/"), "image_size": list(size),
             "K": np.round(K, 4).tolist(), "D": np.round(D.ravel(), 6).tolist(),
             "rms_px": round(float(rms), 4), "n_views": len(obj), "n_frames": len(files),
             "board_inner_corners": [nx, ny], "square_mm": a.square_mm,
             "fov_deg": {"horizontal": round(hf, 2), "vertical": round(vf, 2), "diagonal": round(df, 2)},
             "half_sample_std": {"fx": round(float(s[0]), 2), "cx": round(float(s[1]), 2), "cy": round(float(s[2]), 2),
                                 "hfov_deg": round(float(s[3]), 2), "vfov_deg": round(float(s[4]), 2)},
             "flags": "CALIB_RECOMPUTE_EXTRINSIC | CALIB_FIX_SKEW; views > 3x median error dropped",
             "compare_rms_px": {"pinhole_k1k3": round(float(rp), 4), "rational": round(float(rr), 4)}}
        Path(a.out).write_text(json.dumps(d, indent=2) + "\n", encoding="utf-8")
        print("saved", a.out)


if __name__ == "__main__":
    main()
