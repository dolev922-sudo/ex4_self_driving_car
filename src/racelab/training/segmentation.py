"""Road-segmentation training on synthetic simulator data (M6).

Training data is generated on the fly by ``SynthRoadGenerator`` in DataLoader workers
(every worker its own seed range), so nothing large is written to disk. A fixed
validation set comes from a disjoint seed. Real annotated frames are used for
*evaluation only* (``racelab.datasets.real``), never for training here, so the real-frame
score stays an honest held-out measurement.
"""

from __future__ import annotations

import json
import subprocess
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np
import torch
from torch.utils.data import IterableDataset, get_worker_info

from racelab.datasets.synth import SynthConfig, SynthRoadGenerator
from racelab.perception.neural import IN_H, IN_W, MEAN, STD, build_unet

VAL_SEED = 7_000_000
SHUFFLE_BUFFER = 128


@dataclass
class TrainConfig:
    iters: int = 6000
    batch: int = 32
    lr: float = 2e-3
    weight_decay: float = 1e-4
    workers: int = 8
    base: int = 16
    val_n: int = 512
    val_every: int = 500
    seed: int = 0
    synth: dict = field(default_factory=dict)   # SynthConfig overrides (JSON-safe)


def _to_arrays(img: np.ndarray, lab: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    x = (img[..., ::-1].astype(np.float32) / 255.0 - MEAN) / STD
    return np.ascontiguousarray(x.transpose(2, 0, 1)), lab.astype(np.float32)[None]


class SynthStream(IterableDataset):
    """Endless synthetic stream; each DataLoader worker gets its own seed (picklable for
    Windows' spawn start method)."""

    def __init__(self, seed: int, synth_cfg: SynthConfig) -> None:
        self.seed, self.synth_cfg = seed, synth_cfg

    def __iter__(self):
        import cv2
        wi = get_worker_info()
        wid = 0 if wi is None else wi.id
        cv2.setNumThreads(1)
        g = SynthRoadGenerator(self.seed * 10_000 + wid, self.synth_cfg)
        rng = np.random.default_rng(self.seed * 10_000 + wid + 1)
        # a DataLoader batch comes from ONE worker; without shuffling, a batch would be one
        # scene (samples_per_track consecutive frames) -> skewed BatchNorm statistics
        buf: list = []
        while True:
            buf.append(g.next())                       # uint8 (img, label): small in memory
            if len(buf) < SHUFFLE_BUFFER:
                continue
            x, y = _to_arrays(*buf.pop(int(rng.integers(len(buf)))))
            yield torch.from_numpy(x), torch.from_numpy(y)


def make_val_set(n: int, synth_cfg: SynthConfig) -> tuple[np.ndarray, np.ndarray]:
    g = SynthRoadGenerator(VAL_SEED, synth_cfg)
    xs, ys = zip(*(_to_arrays(*g.next()) for _ in range(n)))
    return np.stack(xs), np.stack(ys)


def dice_bce(logits, target):
    import torch
    bce = torch.nn.functional.binary_cross_entropy_with_logits(logits, target)
    p = torch.sigmoid(logits)
    inter = (p * target).sum(dim=(1, 2, 3))
    union = p.sum(dim=(1, 2, 3)) + target.sum(dim=(1, 2, 3))
    dice = 1 - ((2 * inter + 1) / (union + 1)).mean()
    return bce + dice


def iou(pred: np.ndarray, gt: np.ndarray) -> float:
    pred, gt = pred.astype(bool), gt.astype(bool)
    u = np.logical_or(pred, gt).sum()
    return 1.0 if u == 0 else float(np.logical_and(pred, gt).sum() / u)


def evaluate_val(net, xs: np.ndarray, ys: np.ndarray, device: str, batch: int = 64) -> float:
    import torch
    net.eval()
    ious = []
    with torch.inference_mode():
        for i in range(0, len(xs), batch):
            x = torch.from_numpy(xs[i:i + batch]).to(device)
            with torch.autocast(device, dtype=torch.float16, enabled=device == "cuda"):
                p = torch.sigmoid(net(x)).float().cpu().numpy()
            for j in range(len(p)):
                ious.append(iou(p[j, 0] > 0.5, ys[i + j, 0] > 0.5))
    net.train()
    return float(np.mean(ious))


def _git_rev() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], text=True).strip()
    except Exception:
        return "unknown"


def train(cfg: TrainConfig, out_dir: str | Path, synth_extra: dict | None = None, log=print) -> Path:
    """Train and save ``road_unet_<timestamp>.pt`` (+ .json model card). Returns the path."""
    from torch.utils.data import DataLoader

    torch.manual_seed(cfg.seed)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    synth_cfg = SynthConfig(**cfg.synth, **(synth_extra or {}))
    net = build_unet(cfg.base).to(device)
    n_params = sum(p.numel() for p in net.parameters())
    opt = torch.optim.AdamW(net.parameters(), lr=cfg.lr, weight_decay=cfg.weight_decay)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=cfg.lr, total_steps=cfg.iters, pct_start=0.1)
    scaler = torch.amp.GradScaler(enabled=device == "cuda")
    loader = DataLoader(SynthStream(cfg.seed, synth_cfg), batch_size=cfg.batch, num_workers=cfg.workers,
                        persistent_workers=cfg.workers > 0, pin_memory=device == "cuda")
    t0 = time.time()
    log(f"device={device} params={n_params / 1e6:.2f}M; building validation set ({cfg.val_n})...")
    xs, ys = make_val_set(cfg.val_n, synth_cfg)
    history = []
    it = 0
    loss_acc = 0.0
    for x, y in loader:
        x, y = x.to(device, non_blocking=True), y.to(device, non_blocking=True)
        with torch.autocast(device, dtype=torch.float16, enabled=device == "cuda"):
            loss = dice_bce(net(x), y)
        opt.zero_grad(set_to_none=True)
        scaler.scale(loss).backward()
        scaler.step(opt)
        scaler.update()
        sched.step()
        loss_acc += float(loss.detach())
        it += 1
        if it % cfg.val_every == 0 or it == cfg.iters:
            v = evaluate_val(net, xs, ys, device)
            history.append({"iter": it, "loss": loss_acc / cfg.val_every, "val_iou": v,
                            "elapsed_s": round(time.time() - t0, 1)})
            log(f"iter {it:6d}  loss {loss_acc / cfg.val_every:.4f}  val IoU {v:.4f}  ({time.time() - t0:.0f} s)")
            loss_acc = 0.0
        if it >= cfg.iters:
            break
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    path = out_dir / f"road_unet_{stamp}.pt"
    meta = {"status": "TRAINED ON SYNTHETIC DATA ONLY (no real frames in training)",
            "base": cfg.base, "input": [IN_W, IN_H], "params": n_params, "device": device,
            "train": asdict(cfg), "synth_backdrops_from_real_video": bool(synth_cfg.backdrop_images),
            "history": history, "final_val_iou_sim": history[-1]["val_iou"] if history else None,
            "git": _git_rev(), "date": stamp, "wall_s": round(time.time() - t0, 1)}
    torch.save({"state_dict": net.state_dict(), "meta": meta}, path)
    path.with_suffix(".json").write_text(json.dumps(meta, indent=2, default=str), encoding="utf-8")
    log(f"saved {path}")
    return path
