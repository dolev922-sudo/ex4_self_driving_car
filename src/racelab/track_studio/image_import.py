"""Import a track from a top-down image (Track Studio, M5).

Works for a scan / top-down photo of a mat or a drawing of a closed road. Colour-agnostic
(no hard-coded road colour): the road is the colour region that forms a **ring** (a
component with a large hole). Steps:

1. downscale, convert to Lab, segment: either around a user-picked road pixel
   (``seed_px``) or by k-means clusters, keeping the cluster whose cleaned mask contains
   the largest ring-shaped component;
2. take the outer boundary and the largest hole boundary of that ring;
   Painted lines (another colour on the road) are merged back when the union is still a
   constant-width ring; road width can still be off by ~10 % (kerbs/edge lines counted
   or not) - set the real width in the editor;
3. centreline = midpoints between each outer-boundary sample and its nearest
   hole-boundary point, smoothed and resampled; road width in px = median of the
   boundary distances;
4. scale to metres: ``metres_per_px`` if known, else ``road_width_m`` / width_px, else the
   measured class-mat road width (0.14 m) - recorded as an ASSUMPTION in ``source``.

A perspective photo must be rectified first (not done here). The result is a
:class:`TrackSpec` the editor can refine.
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from racelab.track_studio.spec import TrackSpec, signed_area

DEFAULT_ROAD_WIDTH_M = 0.14   # VERIFIED-USER class-mat road width 0.12-0.16 m (HARDWARE_FACTS)


class ImportError_(ValueError):
    pass


@dataclass
class ImportResult:
    spec: TrackSpec
    mask: np.ndarray            # uint8 road mask at working resolution
    centre_px: np.ndarray       # (N,2) centreline in working-image pixels
    width_px: float
    metres_per_px: float        # at the ORIGINAL image resolution
    scale_source: str


def _clean(mask: np.ndarray, k: int) -> np.ndarray:
    ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, ker)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, ker)


def _best_ring(mask: np.ndarray, min_hole_frac: float = 0.03, max_width_cv: float = 0.15):
    """Best ring-shaped component: has a hole >= ``min_hole_frac`` of the image, does not
    touch the border, and has a near-constant width (coefficient of variation of the
    outer-to-hole distance <= ``max_width_cv``). Returns (score, outer, hole, mean width px, cv) or None."""
    contours, hier = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    if hier is None:
        return None
    hier = hier[0]
    img_area = mask.shape[0] * mask.shape[1]
    best = None
    for i, (nxt, prv, child, parent) in enumerate(hier):
        if parent != -1 or child == -1:
            continue
        outer_area = cv2.contourArea(contours[i])
        holes = []
        c = child
        while c != -1:
            holes.append(c)
            c = hier[c][0]
        h = max(holes, key=lambda j: cv2.contourArea(contours[j]))
        hole_area = cv2.contourArea(contours[h])
        if hole_area < min_hole_frac * img_area:
            continue
        road_area = outer_area - sum(cv2.contourArea(contours[j]) for j in holes)
        outer = contours[i][:, 0, :].astype(np.float64)
        hole = contours[h][:, 0, :].astype(np.float64)
        # A road is a band of near-constant width. The floor/verge around a road is a
        # "ring" too (its hole is the road), but its width varies wildly and it usually
        # reaches the image border.
        x, y, w, hh = cv2.boundingRect(contours[i])
        if x <= 1 or y <= 1 or x + w >= mask.shape[1] - 1 or y + hh >= mask.shape[0] - 1:
            continue
        o_s, h_s = _resample(outer, 120), _resample(hole, 240)
        gap = np.sqrt(((o_s[:, None] - h_s[None]) ** 2).sum(-1).min(axis=1))
        cv = float(gap.std() / max(gap.mean(), 1e-9))
        if cv > max_width_cv:
            continue
        score = road_area * (1.0 - cv / max_width_cv)
        if best is None or score > best[0]:
            best = (score, outer, hole, float(gap.mean()), cv)
    return best


def _resample(poly: np.ndarray, n: int) -> np.ndarray:
    closed = np.vstack([poly, poly[:1]])
    seg = np.hypot(*np.diff(closed, axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    q = np.linspace(0, s[-1], n, endpoint=False)
    return np.stack([np.interp(q, s, closed[:, 0]), np.interp(q, s, closed[:, 1])], axis=1)


def _smooth_closed(p: np.ndarray, sigma: float) -> np.ndarray:
    n = len(p)
    r = int(3 * sigma) + 1
    x = np.arange(-r, r + 1)
    k = np.exp(-0.5 * (x / sigma) ** 2)
    k /= k.sum()
    ext = np.vstack([p[-r:], p, p[:r]])
    return np.stack([np.convolve(ext[:, i], k, "valid") for i in range(2)], axis=1)[:n]


def segment_road(img_bgr: np.ndarray, seed_px: tuple[int, int] | None = None, k: int = 7,
                 rng_seed: int = 0) -> tuple[np.ndarray, tuple]:
    """Road mask (uint8 0/255) at the given resolution + ring tuple from ``_best_ring``."""
    lab = cv2.cvtColor(cv2.GaussianBlur(img_bgr, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    h, w = lab.shape[:2]
    ksz = max(3, int(round(min(h, w) / 150)) | 1)
    candidates = []
    data = lab.reshape(-1, 3)
    sub = data[np.random.default_rng(rng_seed).choice(len(data), min(len(data), 40_000), replace=False)]
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.5)
    cv2.setRNGSeed(rng_seed)
    _, _, centres = cv2.kmeans(sub, k, None, crit, 3, cv2.KMEANS_PP_CENTERS)
    lbl = np.argmin(((data[:, None, :] - centres[None]) ** 2).sum(-1), axis=1).reshape(h, w)
    raw_layers = [((lbl == c) * 255).astype(np.uint8) for c in range(k)]
    if seed_px is not None:
        x, y = int(seed_px[0]), int(seed_px[1])
        if not (0 <= x < w and 0 <= y < h):
            raise ImportError_("seed pixel outside the image")
        ref = lab[max(0, y - 2):y + 3, max(0, x - 2):x + 3].reshape(-1, 3).mean(axis=0)
        dist = np.linalg.norm(lab - ref, axis=2)
        d8 = np.clip(dist, 0, 255).astype(np.uint8)
        thr, _ = cv2.threshold(d8, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        for t in (thr, thr * 0.7, thr * 1.3, 25.0):
            candidates.append(_clean(((dist <= t) * 255).astype(np.uint8), ksz))
    else:
        candidates += [_clean(layer, ksz) for layer in raw_layers]
    rings = [(m, _best_ring(m)) for m in candidates]
    rings = [(m, r) for m, r in rings if r is not None]
    if not rings:
        raise ImportError_("no closed road found (need a ring-shaped region of one colour)")
    mask, ring = max(rings, key=lambda mr: mr[1][0])
    # Painted lines are thin bands of another colour: edge lines hug the road, a solid
    # centre line splits it into two lanes. Merge a colour layer when the union is still a
    # constant-width ring (the floor/verge never is) and at most ~2 lanes wide.
    changed = True
    while changed:
        changed = False
        for m in raw_layers:
            union = _clean(cv2.bitwise_or(mask, m), ksz)
            ru = _best_ring(union)
            if ru is not None and ring[3] * 1.02 < ru[3] <= 2.4 * ring[3] and ru[4] <= max(0.03, 2 * ring[4]):
                mask, ring, changed = union, ru, True
    return mask, ring


def import_image(img_bgr: np.ndarray, road_width_m: float | None = None, metres_per_px: float | None = None,
                 seed_px: tuple[int, int] | None = None, name: str = "imported", max_side: int = 800,
                 ctrl_spacing_m: float = 0.10, clockwise: bool = False) -> ImportResult:
    if img_bgr is None or img_bgr.ndim != 3:
        raise ImportError_("expected a colour image")
    H, W = img_bgr.shape[:2]
    f = min(1.0, max_side / max(H, W))
    work = cv2.resize(img_bgr, (int(W * f), int(H * f)), interpolation=cv2.INTER_AREA) if f < 1 else img_bgr
    seed = None if seed_px is None else (seed_px[0] * f, seed_px[1] * f)
    mask, (_, outer, hole, _, _) = segment_road(work, seed)

    n = max(200, int(len(outer)))
    outer_r = _resample(outer, n)
    hole_r = _resample(hole, max(200, len(hole)))
    d2 = ((outer_r[:, None, :] - hole_r[None]) ** 2).sum(-1)
    j = d2.argmin(axis=1)
    gap = np.sqrt(d2[np.arange(n), j])
    width_px = float(np.median(gap))
    mid = (outer_r + hole_r[j]) / 2
    centre = _resample(_smooth_closed(mid, sigma=max(2.0, n / 150)), 400)

    if metres_per_px is not None:
        mpp_work, scale_source = metres_per_px / f, "given metres_per_px"
    else:
        wm = road_width_m if road_width_m is not None else DEFAULT_ROAD_WIDTH_M
        mpp_work = wm / width_px
        scale_source = ("given road width" if road_width_m is not None
                        else f"ASSUMPTION: class-mat road width {DEFAULT_ROAD_WIDTH_M} m (owner measured 0.12-0.16 m)")
    width_m = width_px * mpp_work

    world = np.stack([centre[:, 0] * mpp_work, -centre[:, 1] * mpp_work], axis=1)  # image y down -> Y up
    world -= (world.min(axis=0) + world.max(axis=0)) / 2
    if (signed_area(world) > 0) == clockwise:
        world = world[::-1]
        centre = centre[::-1]
    seg = np.hypot(*np.diff(np.vstack([world, world[:1]]), axis=0).T)
    n_ctrl = max(8, int(round(seg.sum() / ctrl_spacing_m)))
    idx = np.linspace(0, len(world), n_ctrl, endpoint=False).astype(int)
    spec = TrackSpec(world[idx], width_m, name, source={
        "kind": "image", "image_size": [W, H], "width_px": round(width_px / f, 2),
        "metres_per_px": mpp_work * f, "scale": scale_source,
        "segmentation": "seed pixel" if seed_px is not None else "k-means ring"})
    return ImportResult(spec, mask, centre, width_px, mpp_work * f, scale_source)
