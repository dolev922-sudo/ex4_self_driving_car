"""Lane memory: keep the road through turns from whatever lines are visible (D-055, opt-in).

The owner's idea (2026-12-23): when a turn starts and the dashed line or an edge line leaves the
view, do not forget the road. Remember where the centre line was, move that memory with the car's
own (commanded) motion, and label every line seen now by where it lies relative to the remembered
centre:

* about 0 from the centre and dash-sized   -> the dashed centre line;
* about -w/2 (left) and long               -> the left edge line;
* about +w/2 (right) and long              -> the right edge line.

w is the road width measured at the start of the run. Each labelled line then gives the centre by
itself (an edge shifted by w/2 along the remembered normal), so the centre is known even when only
the outer edge of a right turn is visible. Lines far from all three (the other leg of a hairpin, the
mat edge) are ignored.

All geometry is in the rear-axle frame of the capture time (x right, z forward, metres), the frame
``PathController`` uses. Only detector output is used (BEV line cells and the detector's own centre
path), never simulator ground truth.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class LaneMemoryParams:
    step_m: float = 0.01               # spacing of the remembered centre path
    extend_m: float = 0.30             # extend the memory this far beyond its end (constant curvature)
    max_len_m: float = 0.45
    line_max_z_m: float = 0.30         # camera z: farther line cells are smeared in the BEV
    min_cells: int = 4                 # smaller dark blobs are noise
    dash_max_m: float = 0.06           # a dash is at most this long (0.03 m on the mats seen)
    edge_min_m: float = 0.05           # an edge-line piece is at least this long
    label_tol_frac: float = 0.45       # |offset - target| < tol * w/2 to get a label
    window_m: float = 0.02             # corrections within this arc distance move a path point
    det_min_conf: float = 0.6          # the detector's own centre path is used above this confidence
    det_max_z_m: float = 0.20          # ... and up to this camera z
    min_support_m: float = 0.04        # a path needs this much line support ahead to be followed
    max_thick_m: float = 0.02          # area / length: a line is thin (8 mm drawn, smeared ~15 mm)
    tail_m: float = 0.10               # keep this much unsupported memory beyond the last support
    out_tail_m: float = 0.03           # ... and give the controller this much of it
    extend_fit_m: float = 0.08         # curvature of the extension from this last stretch
    extend_max_kappa: float = 12.0     # |1/m|, about the car's tightest turn
    # plausible road width (ASSUMPTION: 2.2-6x the car's 31.6 mm width); a width outside it (an
    # auto-width failure measured 0.41 m in the sim, KI-47) is ignored and the last plausible one kept
    gate_frac: float = 0.4             # a correction larger than this * w in one frame is rejected
    width_min_m: float = 0.07
    width_max_m: float = 0.20


@dataclass
class LaneObservation:
    x: np.ndarray                      # centre path (rear-axle frame of the capture time)
    z: np.ndarray
    confidence: float
    labels: dict                       # label -> number of line cells used
    support_m: float


def _resample(x: np.ndarray, z: np.ndarray, step: float) -> tuple[np.ndarray, np.ndarray]:
    if x.size < 2:
        return x.copy(), z.copy()
    s = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(z)))])
    if s[-1] < step:
        return x.copy(), z.copy()
    q = np.arange(0.0, s[-1] + 1e-9, step)
    return np.interp(q, s, x), np.interp(q, s, z)


def _normals(x: np.ndarray, z: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Unit right-normals of a polyline (x right, z forward)."""
    tx, tz = np.gradient(x), np.gradient(z)
    n = np.hypot(tx, tz) + 1e-12
    tx, tz = tx / n, tz / n
    return tz, -tx                     # rotate the tangent by -90 deg: right of the direction of travel


def _extend(x: np.ndarray, z: np.ndarray, length: float, step: float, fit_m: float = 0.08,
            max_kappa: float = 12.0) -> tuple[np.ndarray, np.ndarray]:
    """Continue the path beyond its end with the heading and curvature of its last part."""
    if x.size < 3 or length <= 0:
        return x, z
    k = int(min(x.size, max(3, round(fit_m / step) + 1)))
    h = np.unwrap(np.arctan2(np.diff(x[-k:]), np.diff(z[-k:])))     # heading from +z, + = right
    ds = np.hypot(np.diff(x[-k:]), np.diff(z[-k:]))
    sc = np.concatenate([[0.0], np.cumsum(ds[1:])])
    kap = float(np.polyfit(sc, h, 1)[0]) if h.size >= 3 else 0.0      # least squares dh/ds
    kap = float(np.clip(kap, -max_kappa, max_kappa))
    n = int(length / step)
    hh = h[-1] + kap * step * np.arange(1, n + 1)
    ex = x[-1] + np.cumsum(step * np.sin(hh))
    ez = z[-1] + np.cumsum(step * np.cos(hh))
    return np.concatenate([x, ex]), np.concatenate([z, ez])


class LaneMemory:
    def __init__(self, params: LaneMemoryParams | None = None) -> None:
        self.p = params or LaneMemoryParams()
        self.reset()

    def reset(self) -> None:
        self.path: tuple[np.ndarray, np.ndarray] | None = None     # remembered centre (current frame)
        self.last_labels: dict = {}
        self.width: float | None = None

    # ------------------------------------------------------------------ memory motion
    def move(self, motion: tuple[float, float, float], transform) -> None:
        """Move the remembered path into the new capture frame (``transform`` from PathController)."""
        if self.path is None:
            return
        x, z = transform(self.path[0], self.path[1], motion)
        keep = z > -0.02
        if keep.sum() < 2:
            self.path = None
            return
        self.path = (x[keep], z[keep])

    # ------------------------------------------------------------------ observation
    def _line_components(self, dark, valid, x0, z0, cell, camera_ahead):
        p = self.p
        nz = int(np.searchsorted(z0 + cell * np.arange(dark.shape[0]), p.line_max_z_m))
        d = dark[:nz].astype(np.uint8)
        n, lab, stats, _ = cv2.connectedComponentsWithStats(d, connectivity=8)
        comps = []
        for i in range(1, n):
            if stats[i, cv2.CC_STAT_AREA] < p.min_cells:
                continue
            ii, jj = np.nonzero(lab == i)
            xs = x0 + cell * jj
            zs = z0 + cell * ii + camera_ahead
            ext = float(np.hypot(np.ptp(xs), np.ptp(zs))) + cell
            if xs.size * cell * cell / ext > p.max_thick_m:
                continue                             # a wide dark area (floor, shadow), not a line
            comps.append((xs, zs, ext))
        return comps

    def update(self, road_grid, width: float | None, det_x: np.ndarray, det_z: np.ndarray,
               det_conf: float, camera_ahead: float) -> LaneObservation | None:
        """One frame. ``det_x/det_z``: the detector's centre path (rear-axle frame)."""
        p = self.p
        if width and p.width_min_m <= float(width) <= p.width_max_m:
            self.width = float(width)
        w = self.width                               # None: no edge labels (dashes / detector only)
        det_ok = det_conf >= p.det_min_conf and det_x.size >= 3
        if det_ok:
            # a confident detector path re-anchors the memory (a wrong memory must not label lines)
            self.path = _resample(det_x, det_z, p.step_m)
        if self.path is None or self.path[0].size < 3:
            return None
        px, pz = _extend(*self.path, length=p.extend_m, step=p.step_m, fit_m=p.extend_fit_m,
                         max_kappa=p.extend_max_kappa)
        px, pz = _resample(px, pz, p.step_m)
        s = np.arange(px.size) * p.step_m
        keep = s <= p.max_len_m
        px, pz, s = px[keep], pz[keep], s[keep]
        nx_, nz_ = _normals(px, pz)
        # corrections: (arc position on the remembered path, lateral residual, weight)
        cs, cr = [], []
        labels: dict = {}
        self.debug = {"pred": (px.copy(), pz.copy()), "comps": [], "det": (det_x.copy(), det_z.copy(), det_ok)}

        def project(xs, zs):
            d2 = (xs[:, None] - px[None]) ** 2 + (zs[:, None] - pz[None]) ** 2
            j = np.argmin(d2, axis=1)
            off = (xs - px[j]) * nx_[j] + (zs - pz[j]) * nz_[j]
            return j, off, np.sqrt(d2[np.arange(j.size), j])

        if det_ok:
            m = det_z <= p.det_max_z_m + camera_ahead
            if m.sum() >= 2:
                j, off, _ = project(det_x[m], det_z[m])
                cs += list(s[j]); cr += list(off)
                labels["detector"] = int(m.sum())
        if road_grid is not None and len(road_grid) > 5 and road_grid[5] is not None and w:
            mask, valid, x0, z0, cell, dark = road_grid[:6]
            tol = p.label_tol_frac * w / 2
            for xs, zs, ext in self._line_components(dark, valid, x0, z0, cell, camera_ahead):
                j, off, _ = project(xs, zs)
                med = float(np.median(off))
                self.debug["comps"].append([xs, zs, None, med, ext])
                for name, target in (("left", -w / 2), ("centre", 0.0), ("right", w / 2)):
                    if abs(med - target) > tol:
                        continue
                    if name == "centre" and ext > p.dash_max_m:
                        continue                     # a long line near the centre is not the dashes
                    if name != "centre" and ext < p.edge_min_m:
                        continue                     # a short piece near an edge: ambiguous
                    cs += list(s[j]); cr += list(off - target)
                    labels[name] = labels.get(name, 0) + int(xs.size)
                    self.debug["comps"][-1][2] = name
                    break
        self.last_labels = labels
        if not cs:
            self.path = (px, pz)                     # nothing seen: keep moving the memory
            return None
        cs, cr = np.asarray(cs), np.asarray(cr)
        res = np.full(px.size, np.nan)
        for k in range(px.size):
            sel = np.abs(cs - s[k]) <= p.window_m
            if sel.any():
                res[k] = float(np.median(cr[sel]))
        sup = np.isfinite(res)
        if not sup.any():
            self.path = (px, pz)
            return None
        gate = p.gate_frac * (w if w else 0.12)
        if not det_ok and float(np.nanmax(np.abs(res))) > gate:
            self.path = (px, pz)                     # implausible jump: keep the moved memory
            self.last_labels = {"rejected": labels}
            return None
        last = int(np.flatnonzero(sup)[-1])
        # unsupported points between supported ones: interpolate; before the first: hold it
        idx = np.arange(px.size)
        res = np.interp(idx, idx[sup], res[sup])
        if res.size >= 5:
            res = np.convolve(np.pad(res, 2, mode="edge"), np.ones(5) / 5, mode="valid")
        nxp, nzp = px + res * nx_, pz + res * nz_
        support = float(s[last] - s[int(np.flatnonzero(sup)[0])])
        mem_end = min(px.size, last + 1 + int(p.tail_m / p.step_m))
        out_end = min(px.size, last + 1 + int(p.out_tail_m / p.step_m))
        self.path = (nxp[:mem_end], nzp[:mem_end])
        conf = float(min(1.0, support / 0.15)) if support >= p.min_support_m else 0.0
        return LaneObservation(nxp[:out_end], nzp[:out_end], conf, labels, support)
