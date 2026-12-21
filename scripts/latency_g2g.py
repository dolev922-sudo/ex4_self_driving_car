"""Video latency tools (read-only: never sends any control packet).

Modes
-----
fps   : open a stream with one backend and report time-to-first-frame, FPS and frame
        interval statistics.
sweep : one command for the whole latency matrix (owner, offline at the car): g2g for
        PyAV UDP/TCP x decoder threads 1/auto, OpenCV, and a read-only check whether a second
        stream (live/ch00_0) exists. Results -> recordings/latency/sweep_*.json + a table.
g2g   : glass-to-glass latency. A full-screen window toggles black/white at random
        intervals; point the (stationary) car camera at the screen. Each detected
        transition in the received video gives one latency sample.

Examples
--------
    python scripts/latency_g2g.py fps --backend opencv --seconds 20
    python scripts/latency_g2g.py g2g --backend pyav --samples 30 --out recordings/latency
The URL defaults to the car's RTSP stream; any file path or URL OpenCV/PyAV can open
also works (useful for a dry run).
"""

from __future__ import annotations

import argparse
import json
import random
import statistics
import time
from pathlib import Path

import _bootstrap  # noqa: F401

from racelab.core.clock import now
from racelab.video.glass_to_glass import LatencyMatcher, roi_brightness
from racelab.video.sources import BACKENDS, DEFAULT_RTSP_URL, make_source


def _interval_stats(intervals: list[float]) -> dict:
    if not intervals:
        return {}
    s = sorted(intervals)
    return {"fps": 1.0 / statistics.mean(s), "interval_mean_ms": 1000 * statistics.mean(s),
            "interval_std_ms": 1000 * statistics.pstdev(s), "interval_max_ms": 1000 * s[-1]}


def run_fps(a: argparse.Namespace) -> dict:
    src = make_source(a.backend, a.url).start()
    t_end = now() + a.seconds
    while now() < t_end and src._thread.is_alive():
        time.sleep(0.1)
    src.close()
    out = {"mode": "fps", "backend": a.backend, "url": a.url, "frames": src.stats.frames,
           "t_open_s": src.stats.t_open_s, "skipped_by_consumer": src.slot.overwritten,
           "errors": src.stats.errors, "last_error": src.stats.last_error,
           **_interval_stats(src.stats.intervals)}
    return out


def _parse_roi(text: str | None):
    if not text:
        return None
    x, y, w, h = (int(v) for v in text.split(","))
    return x, y, w, h


def _open_window():
    import cv2
    win = "g2g pattern (q = quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.setWindowProperty(win, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
    return win


def run_g2g(a: argparse.Namespace, src=None, win: str | None = None, label: str | None = None) -> dict:
    import cv2
    import numpy as np

    own_window = win is None
    src = (src or make_source(a.backend, a.url)).start()
    matcher = LatencyMatcher(max_latency_s=a.min_period * 0.95 * 2)
    win = win or _open_window()
    black = np.zeros((360, 640, 3), np.uint8)
    white = np.full_like(black, 255)
    cv2.imshow(win, black)
    cv2.waitKey(1)
    white_on = False
    next_toggle = now() + 3.0  # time to calibrate on a steady pattern
    last_idx = -1
    roi = _parse_roi(a.roi)
    print(f"[{label or a.backend}] Aim the car camera at the screen. Collecting {a.samples} samples...")
    try:
        while len(matcher.samples) < a.samples:
            t = now()
            if t >= next_toggle:
                white_on = not white_on
                cv2.imshow(win, white if white_on else black)
                cv2.waitKey(1)          # push the frame to the compositor
                matcher.on_toggle(now(), white_on)
                next_toggle = now() + random.uniform(a.min_period, a.max_period)
            f = src.latest()
            if f is not None and f.index != last_idx:
                last_idx = f.index
                img = f.image
                if roi is None:  # default: centre 30 % of the frame
                    h, w = img.shape[:2]
                    r = (int(w * 0.35), int(h * 0.35), int(w * 0.3), int(h * 0.3))
                else:
                    r = roi
                lat = matcher.on_frame(f.t_receive, roi_brightness(img, r))
                if lat is not None:
                    print(f"  sample {len(matcher.samples):3d}: {lat * 1000:7.1f} ms")
            if (cv2.waitKey(1) & 0xFF) == ord("q"):
                break
            if not src._thread.is_alive():
                print("source stopped:", src.stats.last_error)
                break
    finally:
        if own_window:
            cv2.destroyAllWindows()
        src.close()
    return {"mode": "g2g", "backend": a.backend, "url": a.url, "label": label, **matcher.summary(),
            "frames": src.stats.frames, "skipped_by_consumer": src.slot.overwritten,
            "note": "includes monitor refresh/scan-out bias (~1 refresh period)"}


SWEEP = [  # (label, backend, kwargs)
    ("pyav-udp-t1", "pyav", {"transport": "udp", "thread_count": 1}),
    ("pyav-tcp-t1", "pyav", {"transport": "tcp", "thread_count": 1}),
    ("pyav-udp-tauto", "pyav", {"transport": "udp", "thread_count": 0}),
    ("opencv-udp", "opencv", {}),
]


def run_sweep(a: argparse.Namespace) -> dict:
    import cv2
    from racelab.video.sources import PyAvSource
    print("Checklist: laptop on mains + best performance, Wi-Fi power saving off, OneDrive and")
    print("network apps closed, phone app disconnected, laptop close to the car. The car does not move.")
    rows = []
    win = _open_window()
    try:
        for label, backend, kw in SWEEP:
            try:
                r = run_g2g(argparse.Namespace(**{**vars(a), "backend": backend}),
                            src=make_source(backend, a.url, **kw), win=win, label=label)
            except Exception as e:  # noqa: BLE001 - one failing config must not end the sweep
                r = {"label": label, "error": repr(e)}
            r["options"] = kw
            rows.append(r)
        # read-only probe of a possible second stream (lower resolution / other buffering)
        alt = a.url.replace("ch00_1", "ch00_0")
        probe = {"url": alt, "opened": False}
        if alt != a.url:
            src = PyAvSource(alt).start()
            t_end = now() + 8.0
            while now() < t_end and src.stats.frames == 0 and src._thread.is_alive():
                time.sleep(0.1)
            probe["opened"] = src.stats.frames > 0
            probe["error"] = src.stats.last_error
            img = src.latest()
            probe["resolution"] = None if img is None else list(img.image.shape[:2])
            src.close()
            if probe["opened"]:
                r = run_g2g(argparse.Namespace(**{**vars(a), "backend": "pyav", "url": alt}),
                            src=PyAvSource(alt), win=win, label="pyav-udp-t1-ch00_0")
                r["options"] = {"transport": "udp", "thread_count": 1}
                rows.append(r)
    finally:
        cv2.destroyAllWindows()
    print("\nlabel                  median ms   p95 ms   n")
    for r in rows:
        if "error" in r:
            print(f"{r['label']:22s} ERROR {r['error']}")
        else:
            print(f"{r['label']:22s} {r.get('median_ms', float('nan')):9.1f} {r.get('p95_ms', float('nan')):8.1f} "
                  f"{r.get('n', '?')}")
    print("second stream ch00_0:", probe)
    return {"mode": "sweep", "url": a.url, "rows": rows, "second_stream": probe}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["fps", "g2g", "sweep"])
    ap.add_argument("--backend", choices=sorted(BACKENDS), default="opencv")
    ap.add_argument("--url", default=DEFAULT_RTSP_URL)
    ap.add_argument("--seconds", type=float, default=20.0, help="fps mode duration")
    ap.add_argument("--samples", type=int, default=30, help="g2g samples (sweep: per configuration)")
    ap.add_argument("--min-period", type=float, default=2.0,
                    help="min seconds between toggles; must exceed the expected latency")
    ap.add_argument("--max-period", type=float, default=3.0)
    ap.add_argument("--roi", help="x,y,w,h in camera pixels (default: centre 30%%)")
    ap.add_argument("--out", help="directory for a JSON result file")
    a = ap.parse_args()
    if a.mode == "sweep" and a.out is None:
        a.out = "recordings/latency"
    result = run_fps(a) if a.mode == "fps" else run_g2g(a) if a.mode == "g2g" else run_sweep(a)
    result["timestamp"] = time.strftime("%Y-%m-%dT%H:%M:%S")
    print(json.dumps(result, indent=2))
    if a.out:
        d = Path(a.out)
        d.mkdir(parents=True, exist_ok=True)
        p = d / f"{a.mode}_{a.backend}_{time.strftime('%Y%m%d_%H%M%S')}.json"
        p.write_text(json.dumps(result, indent=2), encoding="utf-8")
        print("saved", p)


if __name__ == "__main__":
    main()
