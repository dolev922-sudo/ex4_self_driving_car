"""Process a recorded FPV video: overlay MP4 + frames.csv (time,frame,wheel,speed).

    python scripts/process_video.py <video.mp4> [--out recordings/offline/<name>]
        [--overlay-width 1280] [--debug-mask] [--max-frames N] [--no-overlay]

Outputs (git-ignored): overlay.mp4, frames.csv, debug.csv, metadata.json.
The wheel/speed values are *recommendations* of the classical pipeline for the shown
frame; the recorded car was driven by a human.
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import _bootstrap  # noqa: F401

from racelab.offline import process_video
from racelab.perception.camera import CameraModel

ROOT = Path(__file__).resolve().parents[1]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("video")
    ap.add_argument("--out")
    ap.add_argument("--camera", default=str(ROOT / "configs/camera/xk6401_provisional.json"))
    ap.add_argument("--overlay-width", type=int, default=None)
    ap.add_argument("--no-overlay", action="store_true")
    ap.add_argument("--debug-mask", action="store_true")
    ap.add_argument("--max-frames", type=int)
    ap.add_argument("--backend", default="auto", choices=["auto", "pyav", "opencv"])
    a = ap.parse_args()
    out = Path(a.out) if a.out else ROOT / "recordings" / "offline" / f"{Path(a.video).stem}_{time.strftime('%Y%m%d_%H%M%S')}"
    meta = process_video(a.video, out, CameraModel.load(a.camera), overlay=not a.no_overlay,
                         overlay_width=a.overlay_width, backend=a.backend,
                         max_frames=a.max_frames, debug_mask=a.debug_mask)
    print(json.dumps({k: meta[k] for k in ("frames_processed", "csv_rows", "decode_backend", "pts", "timing")}, indent=2))
    print("output:", out)


if __name__ == "__main__":
    main()
