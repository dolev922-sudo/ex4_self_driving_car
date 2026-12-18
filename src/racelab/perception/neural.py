"""Neural road segmentation + hybrid lane detector (M6).

* ``RoadUNet`` - small U-Net (no pretrained weights, no extra dependency besides torch):
  input BGR uint8 frame resized to 320x176, output road probability per pixel.
* ``RoadSegmenter`` - loads a checkpoint (``models/road_unet/*.pt`` + JSON metadata) and
  runs inference on CUDA if available, else CPU.
* ``NeuralLaneDetector`` - the classical geometry pipeline (bird's-eye scan, robust fit,
  tracking - unchanged) fed with the network's road mask instead of / together with the
  colour model:
    - ``mode="neural"``: road = p > 0.5;
    - ``mode="hybrid"``: road = mean of network probability and colour-model mask when the
      colour model is consistent (seed agrees), else the network alone.

torch is imported lazily: the rest of racelab (and the live car path) works without it.
"""

from __future__ import annotations

import json
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from racelab.perception.camera import CameraModel
from racelab.perception.classical import ClassicalLaneDetector, DetectorParams

IN_W, IN_H = 320, 176
MEAN = np.array([0.45, 0.45, 0.45], np.float32)
STD = np.array([0.25, 0.25, 0.25], np.float32)


def _torch():
    import torch  # noqa: PLC0415
    return torch


def build_unet(base: int = 16):
    """U-Net with 4 down/up stages (channels base..16*base). ~1.9 M params at base=16."""
    torch = _torch()
    nn = torch.nn

    def block(cin, cout):
        return nn.Sequential(
            nn.Conv2d(cin, cout, 3, padding=1, bias=False), nn.BatchNorm2d(cout), nn.ReLU(inplace=True),
            nn.Conv2d(cout, cout, 3, padding=1, bias=False), nn.BatchNorm2d(cout), nn.ReLU(inplace=True))

    class RoadUNet(nn.Module):
        def __init__(self) -> None:
            super().__init__()
            c = [base, base * 2, base * 4, base * 8, base * 16]
            self.enc = nn.ModuleList([block(3, c[0]), block(c[0], c[1]), block(c[1], c[2]), block(c[2], c[3])])
            self.mid = block(c[3], c[4])
            self.up = nn.ModuleList([nn.ConvTranspose2d(c[i + 1], c[i], 2, stride=2) for i in (3, 2, 1, 0)])
            self.dec = nn.ModuleList([block(c[i] * 2, c[i]) for i in (3, 2, 1, 0)])
            self.head = nn.Conv2d(c[0], 1, 1)

        def forward(self, x):
            skips = []
            for e in self.enc:
                x = e(x)
                skips.append(x)
                x = torch.nn.functional.max_pool2d(x, 2)
            x = self.mid(x)
            for up, dec, s in zip(self.up, self.dec, reversed(skips)):
                x = dec(torch.cat([up(x), s], dim=1))
            return self.head(x)            # logits (N,1,H,W)

    return RoadUNet()


def to_tensor_batch(images_bgr: list[np.ndarray]):
    """BGR uint8 (any size) -> normalized float tensor (N,3,IN_H,IN_W), RGB order."""
    torch = _torch()
    arr = np.stack([cv2.resize(im, (IN_W, IN_H), interpolation=cv2.INTER_AREA)[..., ::-1] for im in images_bgr])
    arr = (arr.astype(np.float32) / 255.0 - MEAN) / STD
    return torch.from_numpy(np.ascontiguousarray(arr.transpose(0, 3, 1, 2)))


@dataclass
class ModelInfo:
    path: str
    status: str
    meta: dict


class RoadSegmenter:
    """Inference wrapper. ``predict(image)`` -> float32 road probability at the image size."""

    def __init__(self, checkpoint: str | Path, device: str | None = None) -> None:
        torch = _torch()
        ck = torch.load(str(checkpoint), map_location="cpu", weights_only=False)
        self.meta = ck.get("meta", {})
        self.net = build_unet(self.meta.get("base", 16))
        self.net.load_state_dict(ck["state_dict"])
        self.device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self.net.to(self.device).eval()
        self.info = ModelInfo(str(checkpoint), self.meta.get("status", "UNKNOWN"), self.meta)
        self.last_ms = 0.0

    def predict(self, image_bgr: np.ndarray, out_size: tuple[int, int] | None = None) -> np.ndarray:
        torch = _torch()
        t0 = time.perf_counter()
        x = to_tensor_batch([image_bgr]).to(self.device)
        with torch.inference_mode():
            if self.device == "cuda":
                with torch.autocast("cuda", dtype=torch.float16):
                    p = torch.sigmoid(self.net(x))
            else:
                p = torch.sigmoid(self.net(x))
        prob = p[0, 0].float().cpu().numpy()
        w, h = out_size or (image_bgr.shape[1], image_bgr.shape[0])
        prob = cv2.resize(prob, (w, h), interpolation=cv2.INTER_LINEAR)
        self.last_ms = 1000 * (time.perf_counter() - t0)
        return prob


class NeuralLaneDetector(ClassicalLaneDetector):
    """Classical geometry + tracking on a neural (or hybrid) road mask."""

    def __init__(self, camera: CameraModel, segmenter: RoadSegmenter, params: DetectorParams | None = None,
                 mode: str = "hybrid") -> None:
        if mode not in ("neural", "hybrid"):
            raise ValueError("mode must be 'neural' or 'hybrid'")
        self.seg, self.mode = segmenter, mode
        super().__init__(camera, params)

    def reset(self) -> None:
        self.__init__(self.cam, self.seg, self.p, self.mode)

    def _road_probability_bev(self, small_bgr: np.ndarray) -> np.ndarray:
        prob = self.seg.predict(small_bgr, (small_bgr.shape[1], small_bgr.shape[0]))
        return cv2.remap(prob, self._map_u, self._map_v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)

    def _fuse_masks(self, colour_mask: np.ndarray | None, seed_ok: bool, nn_bev: np.ndarray) -> np.ndarray:
        if self.mode == "neural" or colour_mask is None or not seed_ok:
            return (nn_bev > 0.5).astype(np.uint8)
        return ((0.5 * nn_bev + 0.5 * colour_mask.astype(np.float32)) > 0.5).astype(np.uint8)


def load_default_segmenter(models_dir: str | Path | None = None) -> RoadSegmenter | None:
    """Newest checkpoint in ``models/road_unet`` (local, not in git), or None."""
    d = Path(models_dir) if models_dir else Path(__file__).resolve().parents[3] / "models" / "road_unet"
    cks = sorted(d.glob("*.pt"), key=lambda p: p.stat().st_mtime)
    if not cks:
        return None
    return RoadSegmenter(cks[-1])


def write_model_card(path: str | Path, meta: dict) -> None:
    Path(path).write_text(json.dumps(meta, indent=2, default=str), encoding="utf-8")
