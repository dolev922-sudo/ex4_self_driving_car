"""Train the road-segmentation U-Net on synthetic simulator data (M6).

    python scripts/train_segmentation.py --iters 6000                 # ~GPU minutes
    python scripts/train_segmentation.py --iters 6000 --backdrop-videos "<folder with the class videos>"

The model goes to models/road_unet/ (local, not committed) with a JSON model card.
--backdrop-videos only borrows the UPPER 40 % of real frames as room background in the
synthetic images; real frames are never used as road labels for training.
"""

from __future__ import annotations

import argparse
import glob
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))


def main() -> None:
    from racelab.datasets.synth import load_backdrops
    from racelab.training.segmentation import TrainConfig, train
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--iters", type=int, default=6000)
    ap.add_argument("--batch", type=int, default=32)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--lr", type=float, default=2e-3)
    ap.add_argument("--base", type=int, default=16)
    ap.add_argument("--val-n", type=int, default=512)
    ap.add_argument("--val-every", type=int, default=500)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--backdrop-videos", default=None, help="folder or glob of real videos (upper 40 % used)")
    ap.add_argument("--out", default=str(ROOT / "models" / "road_unet"))
    a = ap.parse_args()
    extra = {}
    if a.backdrop_videos:
        pat = a.backdrop_videos
        files = sorted(glob.glob(str(Path(pat) / "*.mp4")) if Path(pat).is_dir() else glob.glob(pat))
        extra["backdrop_images"] = load_backdrops(files, per_video=40)
        print(f"backdrops: {len(extra['backdrop_images'])} frames from {len(files)} videos")
    cfg = TrainConfig(iters=a.iters, batch=a.batch, lr=a.lr, workers=a.workers, base=a.base,
                      val_n=a.val_n, val_every=a.val_every, seed=a.seed)
    train(cfg, a.out, extra, log=lambda s: print(s, flush=True))


if __name__ == "__main__":
    main()
