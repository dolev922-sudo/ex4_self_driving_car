"""Real frames for M6: extract, annotate (web page), evaluate classical vs neural vs hybrid.

    python scripts/real_frames.py extract <video> [--every 1.0]      -> datasets/real/<clip>/frames
    python scripts/real_frames.py annotate                            -> http://127.0.0.1:8002/annotate
    python scripts/real_frames.py eval [--model models/road_unet/x.pt] [--clips A B]
    python scripts/real_frames.py proxy <video> [--model ...]         -> label-free comparison on a whole video

``eval`` needs frames marked "done" in the annotation page. It reports road IoU in the
image and in the bird's-eye region the controller uses (4-60 cm ahead, +-40 cm), plus the
centreline error of the lane estimate against the labelled road's centre. Results go to
recordings/perception_eval/<timestamp>/ (local).

``proxy`` needs no labels: on every frame it reports how often each detector returns a
valid estimate, and the frame-to-frame jitter of the lateral offset at 20 cm. These are
*proxies* (a detector can be stable and wrong), not accuracy.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import cv2  # noqa: E402
import numpy as np  # noqa: E402

CAMERA = ROOT / "configs" / "camera" / "xk6401_provisional.json"


def _detectors(model: str | None):
    from racelab.perception.camera import CameraModel
    from racelab.perception.classical import ClassicalLaneDetector
    cam = CameraModel.load(CAMERA)
    dets = {"classical": ClassicalLaneDetector(cam)}
    seg = None
    try:
        from racelab.perception.neural import NeuralLaneDetector, RoadSegmenter, load_default_segmenter
        seg = RoadSegmenter(model) if model else load_default_segmenter()
    except ImportError:
        print("torch not installed: classical only")
    if seg is not None:
        dets["neural"] = NeuralLaneDetector(cam, seg, mode="neural")
        dets["hybrid"] = NeuralLaneDetector(cam, seg, mode="hybrid")
        print(f"model: {seg.info.path} ({seg.device})")
    return cam, dets, seg


def _bev_valid(cam, det, w, h):
    det._build_maps(det.p.work_width, int(round(h * det.p.work_width / w)))
    return det


def _gt_centre_x(gt_bev: np.ndarray, xs: np.ndarray, zs: np.ndarray, z_eval: np.ndarray):
    """Centre of the labelled road run that contains/closest to x=0, at the requested z rows."""
    out = []
    for z in z_eval:
        r = int(np.argmin(np.abs(zs - z)))
        row = gt_bev[r] > 0
        if not row.any():
            out.append(np.nan)
            continue
        idx = np.flatnonzero(row)
        runs = np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1)
        c0 = int(np.argmin(np.abs(xs)))
        best = min(runs, key=lambda rn: 0 if rn[0] <= c0 <= rn[-1] else min(abs(rn[0] - c0), abs(rn[-1] - c0)))
        out.append(float((xs[best[0]] + xs[best[-1]]) / 2))
    return np.asarray(out)


def cmd_eval(a) -> None:
    from racelab.datasets.real import iou, load_labeled
    frames = load_labeled(clips=a.clips)
    if not frames:
        sys.exit("no frames with status 'done' - annotate first (real_frames.py annotate)")
    cam, dets, seg = _detectors(a.model)
    z_eval = np.array([0.10, 0.15, 0.20, 0.30])
    res = {k: {"iou_img": [], "iou_bev": [], "centre_err_m": [], "valid": [], "ms": []} for k in dets}
    for fr in frames:
        H, W = fr.image.shape[:2]
        for name, det in dets.items():
            det.reset()
            t0 = time.perf_counter()
            # a single frame has no history: run it 3x so the colour model / tracker settle
            for _ in range(3):
                est = det.detect(fr.image)
            ms = 1000 * (time.perf_counter() - t0) / 3
            work_h = int(round(H * det.p.work_width / W))
            gt_small = cv2.resize(fr.mask, (det.p.work_width, work_h), interpolation=cv2.INTER_NEAREST)
            gt_bev = cv2.remap(gt_small, det._map_u, det._map_v, cv2.INTER_NEAREST)
            m = est.debug.get("mask")
            if m is not None:
                res[name]["iou_bev"].append(iou(m, gt_bev, det._valid))
            if name != "classical" and seg is not None:
                res[name]["iou_img"].append(iou(seg.predict(fr.image) > 0.5, fr.mask))
            gx = _gt_centre_x(gt_bev, det.xs, det.zs, z_eval)
            if est.valid and len(est.center_xz):
                ex = np.interp(z_eval, est.center_xz[:, 1], est.center_xz[:, 0], left=np.nan, right=np.nan)
                err = np.abs(ex - gx)
                res[name]["centre_err_m"].append(float(np.nanmean(err)) if np.isfinite(err).any() else np.nan)
            res[name]["valid"].append(bool(est.valid))
            res[name]["ms"].append(ms)
    summary = {}
    for k, r in res.items():
        ce = np.asarray(r["centre_err_m"], float)
        summary[k] = {
            "frames": len(frames),
            "iou_bev_mean": float(np.mean(r["iou_bev"])) if r["iou_bev"] else None,
            "iou_img_mean": float(np.mean(r["iou_img"])) if r["iou_img"] else None,
            "valid_rate": float(np.mean(r["valid"])),
            "centre_err_mean_m": float(np.nanmean(ce)) if np.isfinite(ce).any() else None,
            "centre_err_p90_m": float(np.nanpercentile(ce, 90)) if np.isfinite(ce).any() else None,
            "ms_median": float(np.median(r["ms"])),
        }
    out = ROOT / "recordings" / "perception_eval" / time.strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    meta = {"kind": "real held-out frames (owner-annotated)", "clips": sorted({f.clip for f in frames}),
            "model": seg.info.path if seg else None, "summary": summary}
    (out / "summary.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    print(json.dumps(meta, indent=2))


def cmd_proxy(a) -> None:
    cam, dets, seg = _detectors(a.model)
    cap = cv2.VideoCapture(a.video)
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    stats = {k: {"valid": [], "x20": [], "ms": []} for k in dets}
    for i in range(n):
        ok, f = cap.read()
        if not ok:
            break
        for name, det in dets.items():
            t0 = time.perf_counter()
            est = det.detect(f)
            stats[name]["ms"].append(1000 * (time.perf_counter() - t0))
            stats[name]["valid"].append(bool(est.valid))
            x20 = np.nan
            if est.valid and len(est.center_xz) and est.center_xz[-1, 1] >= 0.2:
                x20 = float(np.interp(0.2, est.center_xz[:, 1], est.center_xz[:, 0]))
            stats[name]["x20"].append(x20)
    summary = {}
    for k, s in stats.items():
        x = np.asarray(s["x20"])
        d = np.abs(np.diff(x))
        summary[k] = {"frames": len(x), "valid_rate": float(np.mean(s["valid"])),
                      "jitter_x20_median_m": float(np.nanmedian(d)) if np.isfinite(d).any() else None,
                      "jitter_x20_p95_m": float(np.nanpercentile(d, 95)) if np.isfinite(d).any() else None,
                      "jumps_over_3cm": int(np.nansum(d > 0.03)),
                      "ms_median": float(np.median(s["ms"])), "ms_p95": float(np.percentile(s["ms"], 95))}
    print(json.dumps({"video": Path(a.video).name, "kind": "PROXY (no labels)", "summary": summary}, indent=2))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    e = sub.add_parser("extract")
    e.add_argument("video")
    e.add_argument("--every", type=float, default=1.0)
    e.add_argument("--max", type=int, default=400)
    an = sub.add_parser("annotate")
    an.add_argument("--port", type=int, default=8002)
    ev = sub.add_parser("eval")
    ev.add_argument("--model", default=None)
    ev.add_argument("--clips", nargs="*", default=None)
    pr = sub.add_parser("proxy")
    pr.add_argument("video")
    pr.add_argument("--model", default=None)
    a = ap.parse_args()
    if a.cmd == "extract":
        from racelab.datasets.real import extract_frames
        ps = extract_frames(a.video, a.every, max_frames=a.max)
        print(f"{len(ps)} frames in {ps[0].parent if ps else '-'}")
    elif a.cmd == "annotate":
        import uvicorn

        from racelab.web.annotate import create_annotate_app
        print(f"Annotation: http://127.0.0.1:{a.port}/annotate")
        uvicorn.run(create_annotate_app(), host="127.0.0.1", port=a.port, log_level="warning")
    elif a.cmd == "eval":
        cmd_eval(a)
    else:
        cmd_proxy(a)


if __name__ == "__main__":
    main()
