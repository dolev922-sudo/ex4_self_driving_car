"""Real-frame dataset: frame extraction, polygon annotations, splits, evaluation (M6).

Layout (local only, ``datasets/`` is git-ignored)::

    datasets/real/<clip>/frames/<clip>_f000123.jpg
    datasets/real/<clip>/labels/<clip>_f000123.json    # annotation (polygons, who/when)
    datasets/real/<clip>/labels/<clip>_f000123.png     # rendered mask 0/255

Annotation JSON (schema 1)::

    {"schema_version": 1, "image": "<clip>_f000123.jpg", "size": [W, H],
     "polygons": [{"mode": "add"|"sub", "points": [[x, y], ...]}, ...],
     "annotator": "owner" | "...", "source": "manual" | "model-prefill+manual",
     "status": "done" | "draft", "time": "..."}

Polygons are applied in order (add = road, sub = not road, e.g. the inner island).
Only ``status == "done"`` labels count for evaluation.

Split: whole clips, or contiguous time blocks inside a clip, never random frames - adjacent
frames are nearly identical, a random split would leak.
"""

from __future__ import annotations

import json
import re
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
REAL_DIR = ROOT / "datasets" / "real"
CLIP_RE = re.compile(r"^[A-Za-z0-9_\-]{1,64}$")
FRAME_RE = re.compile(r"^([A-Za-z0-9_\-]{1,64})_f(\d{6})$")


def clip_name(video: str | Path) -> str:
    stem = re.sub(r"[^A-Za-z0-9_\-]", "_", Path(video).stem)[:64]
    return stem or "clip"


def extract_frames(video: str | Path, every_s: float = 1.0, root: Path = REAL_DIR,
                   max_frames: int = 400) -> list[Path]:
    """Save one frame every ``every_s`` seconds (JPEG q95). Existing files are kept."""
    cap = cv2.VideoCapture(str(video))
    if not cap.isOpened():
        raise FileNotFoundError(video)
    fps = cap.get(cv2.CAP_PROP_FPS) or 25.0
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    step = max(1, int(round(every_s * fps)))
    clip = clip_name(video)
    out = root / clip / "frames"
    out.mkdir(parents=True, exist_ok=True)
    (root / clip / "labels").mkdir(parents=True, exist_ok=True)
    saved = []
    for i in range(0, n, step)[:max_frames]:
        cap.set(cv2.CAP_PROP_POS_FRAMES, i)
        ok, f = cap.read()
        if not ok:
            break
        p = out / f"{clip}_f{i:06d}.jpg"
        if not p.exists():
            cv2.imwrite(str(p), f, [cv2.IMWRITE_JPEG_QUALITY, 95])
        saved.append(p)
    cap.release()
    return saved


def render_mask(ann: dict) -> np.ndarray:
    W, H = ann["size"]
    m = np.zeros((H, W), np.uint8)
    for poly in ann.get("polygons", []):
        pts = np.round(np.asarray(poly["points"], np.float64)).astype(np.int32)
        if len(pts) < 3:
            continue
        cv2.fillPoly(m, [pts.reshape(-1, 1, 2)], 255 if poly.get("mode", "add") == "add" else 0)
    return m


def validate_annotation(ann: dict) -> dict:
    if ann.get("schema_version") != 1:
        raise ValueError("schema_version must be 1")
    size = ann.get("size")
    if not (isinstance(size, list) and len(size) == 2 and all(isinstance(v, int) and 8 <= v <= 8192 for v in size)):
        raise ValueError("size must be [W, H] integers")
    polys = ann.get("polygons", [])
    if not isinstance(polys, list) or len(polys) > 200:
        raise ValueError("polygons must be a list (max 200)")
    for p in polys:
        if p.get("mode", "add") not in ("add", "sub"):
            raise ValueError("polygon mode must be add/sub")
        pts = np.asarray(p.get("points", []), np.float64)
        if pts.ndim != 2 or pts.shape[1] != 2 or len(pts) > 2000 or not np.all(np.isfinite(pts)):
            raise ValueError("bad polygon points")
    if ann.get("status", "draft") not in ("done", "draft"):
        raise ValueError("status must be done/draft")
    return ann


def frame_paths(frame_id: str, root: Path = REAL_DIR) -> tuple[Path, Path, Path]:
    m = FRAME_RE.match(frame_id)
    if not m:
        raise ValueError("bad frame id")
    clip = m.group(1)
    d = root / clip
    return d / "frames" / f"{frame_id}.jpg", d / "labels" / f"{frame_id}.json", d / "labels" / f"{frame_id}.png"


def save_annotation(frame_id: str, ann: dict, root: Path = REAL_DIR) -> Path:
    _, jp, pp = frame_paths(frame_id, root)
    ann = validate_annotation(dict(ann))
    ann["image"] = f"{frame_id}.jpg"
    ann.setdefault("time", time.strftime("%Y-%m-%dT%H:%M:%S"))
    jp.parent.mkdir(parents=True, exist_ok=True)
    jp.write_text(json.dumps(ann, indent=1), encoding="utf-8")
    cv2.imwrite(str(pp), render_mask(ann))
    return jp


def list_frames(root: Path = REAL_DIR) -> list[dict]:
    out = []
    if not root.is_dir():
        return out
    for clip in sorted(p for p in root.iterdir() if p.is_dir() and CLIP_RE.match(p.name)):
        for f in sorted((clip / "frames").glob("*.jpg")):
            jp = clip / "labels" / f"{f.stem}.json"
            status = "none"
            if jp.is_file():
                try:
                    status = json.loads(jp.read_text(encoding="utf-8")).get("status", "draft")
                except Exception:
                    status = "broken"
            out.append({"id": f.stem, "clip": clip.name, "status": status})
    return out


@dataclass
class LabeledFrame:
    id: str
    clip: str
    image: np.ndarray       # BGR
    mask: np.ndarray        # uint8 0/1


def load_labeled(root: Path = REAL_DIR, clips: list[str] | None = None) -> list[LabeledFrame]:
    out = []
    for item in list_frames(root):
        if item["status"] != "done" or (clips and item["clip"] not in clips):
            continue
        ip, jp, _ = frame_paths(item["id"], root)
        ann = json.loads(jp.read_text(encoding="utf-8"))
        img = cv2.imread(str(ip))
        if img is None:
            continue
        m = render_mask(ann)
        if m.shape != img.shape[:2]:
            m = cv2.resize(m, (img.shape[1], img.shape[0]), interpolation=cv2.INTER_NEAREST)
        out.append(LabeledFrame(item["id"], item["clip"], img, (m > 127).astype(np.uint8)))
    return out


def mask_to_polygons(mask: np.ndarray, eps_px: float = 2.5, min_area: float = 400.0) -> list[dict]:
    """Model prefill -> editable polygons (outer = add, holes = sub)."""
    cs, hier = cv2.findContours((mask > 0).astype(np.uint8), cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    polys = []
    if hier is None:
        return polys
    for c, h in zip(cs, hier[0]):
        if cv2.contourArea(c) < min_area:
            continue
        a = cv2.approxPolyDP(c, eps_px, True).reshape(-1, 2)
        if len(a) >= 3:
            polys.append({"mode": "sub" if h[3] >= 0 else "add", "points": a.tolist()})
    polys.sort(key=lambda p: p["mode"] != "add")          # adds first, then holes
    return polys


# ------------------------------------------------------------------ evaluation
def iou(pred: np.ndarray, gt: np.ndarray, valid: np.ndarray | None = None) -> float:
    pred, gt = pred.astype(bool), gt.astype(bool)
    if valid is not None:
        pred, gt = pred & valid, gt & valid
    u = np.logical_or(pred, gt).sum()
    return 1.0 if u == 0 else float(np.logical_and(pred, gt).sum() / u)
