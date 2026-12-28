"""Vehicle turning and speed from a recorded drive (recovery R1-P7), no extra hardware.

Ground-plane visual odometry: track floor features between frames, project them to the ground with
the camera model, fit a rigid 2-D motion -> yaw rate and speed per frame. Then, with the command
lagged by the best-correlating delay, take the steady stretches (same steering and throttle for
~0.55 s) and report the turning radius and effective wheel angle per steering value.

    python scripts/vehicle_from_video.py recordings/races/<id>        (writes <id>/vo.json)

Distances scale with the camera height (KI-36: about +-7 %); yaw rates do not.
"""
import sys, csv, json, math, numpy as np, cv2
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from racelab.perception.camera import CameraModel
R = sys.argv[1]
cam = CameraModel.load(ROOT / "configs/camera/xk6401_provisional.json")
rows = list(csv.DictReader(open(R + "/telemetry.csv")))
cap = cv2.VideoCapture(R + "/original.mp4")
W, H = 640, 360
hz = cam.horizon_row(H, W)
mask = np.zeros((H, W), np.uint8); mask[int(hz + 0.10 * H):int(0.93 * H), :] = 255
prev = None; out = []
for i, r in enumerate(rows):
    ok, f = cap.read()
    if not ok: break
    g = cv2.cvtColor(cv2.resize(f, (W, H), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
    rec = {"i": i, "t": float(r["time"]), "st": float(r["steering"]), "th": float(r["throttle"]),
           "w": float("nan"), "v": float("nan"), "n": 0}
    if prev is not None:
        p0 = cv2.goodFeaturesToTrack(prev, 400, 0.01, 6, mask=mask)
        if p0 is not None and len(p0) >= 12:
            p1, s1, _ = cv2.calcOpticalFlowPyrLK(prev, g, p0, None, winSize=(21, 21), maxLevel=3)
            pb, s2, _ = cv2.calcOpticalFlowPyrLK(g, prev, p1, None, winSize=(21, 21), maxLevel=3)
            good = (s1[:, 0] == 1) & (s2[:, 0] == 1) & (np.linalg.norm((pb - p0)[:, 0], axis=1) < 0.7)
            a, b = p0[good, 0], p1[good, 0]
            xa, za = cam.image_to_ground(a[:, 0], a[:, 1], W, H)
            xb, zb = cam.image_to_ground(b[:, 0], b[:, 1], W, H)
            ok2 = np.isfinite(xa) & np.isfinite(xb) & (za < 0.5) & (zb < 0.5)
            if ok2.sum() >= 10:
                A, inl = cv2.estimateAffinePartial2D(np.c_[xa, za][ok2].astype(np.float32),
                                                     np.c_[xb, zb][ok2].astype(np.float32),
                                                     method=cv2.RANSAC, ransacReprojThreshold=0.004)
                if A is not None and inl.sum() >= 8:
                    dt = float(r["time"]) - out[-1]["t"]
                    ang = math.atan2(A[1, 0], A[0, 0])          # rotation of ground points in (x,z)
                    Rm = A[:, :2] / math.hypot(A[0, 0], A[1, 0])
                    tcam = -Rm.T @ A[:, 2]                     # camera displacement in prev frame
                    # ground points rotate opposite to the car; (x right, z fwd): + ang = points turn CCW in x-z
                    rec["w"] = ang / dt                         # + = car turns right (x->z rotation sign)
                    rec["v"] = tcam[1] / dt                      # forward speed of the camera point
                    rec["vx"] = tcam[0] / dt
                    rec["n"] = int(inl.sum())
    out.append(rec); prev = g
json.dump(out, open(R + "/vo.json", "w"))
st = np.array([o["st"] for o in out]); th = np.array([o["th"] for o in out])
w = np.array([o["w"] for o in out]); v = np.array([o["v"] for o in out])
print(f"frames with motion estimate: {np.isfinite(w).mean():.0%}")
corr = []
for lag in range(12):
    b = w[lag:]; m = np.isfinite(b)
    corr.append(np.corrcoef(st[:len(st) - lag][m], b[m])[0, 1])
lag = int(np.argmax(corr)); print(f"command -> motion lag: {lag} frames (corr {corr[lag]:.2f})")
for s in sorted(set(st.tolist())):
    for thr in sorted(set(th.tolist())):
        if thr <= 0:
            continue
        win = 8 if s != 0 else 4
        sel = np.array([i for i in range(lag + win, len(out))
                        if np.all(st[i - lag - win:i - lag + 1] == s) and np.all(th[i - lag - win:i - lag + 1] == thr)
                        and np.isfinite(w[i]) and v[i] > 0.02], dtype=int)
        if len(sel) < 8:
            continue
        k = float(np.median(w[sel] / v[sel]))
        rc = 1 / abs(k) if abs(k) > 1e-6 else float("inf")
        rr = math.sqrt(max(rc * rc - cam.camera_ahead_of_rear_axle_m ** 2, 1e-6)) if math.isfinite(rc) else float("inf")
        de = math.degrees(math.atan(0.0416 / rr)) if math.isfinite(rr) else 0.0
        print(f"steering {s:+.2f} throttle {thr:.2f}: n {len(sel):3d}  speed {np.median(v[sel]):.3f} m/s  "
              f"curvature {k:+.1f} 1/m  R_rear {rr:.3f} m  effective angle {de:.1f} deg")
