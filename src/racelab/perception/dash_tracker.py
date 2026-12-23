"""Dashed centre line tracker (D-046): find the dashes, chain them, give a path and a turn cue.

Stand-alone (does not need the road mask), so it keeps working where the road region is
ambiguous (a mat that is one colour, curves at medium range, the car near an edge line).

1. **Dark marks**: below the horizon, at a working width of ``work_width`` px, a mark is a
   pixel darker than its local background (morphological closing removes thin dark marks, so
   ``closing - gray`` is their contrast). No colour is assumed - only "darker than the mat".
2. **Dash test on the ground**: each blob's pixels are projected to the ground with the camera
   model; PCA gives centre, axis, length and width in metres. A dash is short (``len_m``),
   thin (``max_width_m``) and elongated (``min_aspect``). Long edge lines and big blobs fail.
3. **Chain**: from the dash nearest the car (near the previous frame's line when there is one)
   outwards; each link is ``link_m`` long, bends at most ``max_bend_deg`` from the current
   direction, and the next dash's own axis must agree with the link (``max_axis_deg``).
4. **Output**: centre points from the car through the chain (+ ``extend_m`` along the last
   direction), the heading change along the chain and a turn cue (side, distance) once it
   passes ``turn_deg``.

Units: camera-model metres (x right, z forward from the camera), like the rest of perception.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

from racelab.perception.camera import CameraModel


@dataclass
class DashParams:
    work_width: int = 640
    horizon_margin_frac: float = 0.02    # skip this much below the horizon (image height fraction)
    close_px: int = 11                   # closing kernel at work width (> dash width in px)
    min_contrast: float = 22.0           # grey levels darker than the local background
    link_contrast: float = 9.0           # hysteresis: weaker dark pixels still join a blob, so a
                                         # faint solid line stays one long blob (not "dashes")
    min_px: int = 5
    max_px: int = 3000
    z_range: tuple[float, float] = (0.03828, 0.689)
    len_m: tuple[float, float] = (0.01225, 0.08421)
    max_width_m: float = 0.0245
    min_aspect: float = 1.6
    max_start_z: float = 0.245            # the first dash must be this close
    max_start_x: float = 0.0689           # ... and this far to the side at most (no history;
                                         # the next road's centre line is ~0.12 away)
    track_x_tol: float = 0.04593            # with history: within this of the previous line
    link_m: tuple[float, float] = (0.01837, 0.1455)
    max_bend_deg: float = 50.0
    max_axis_deg: float = 40.0
    max_dashes: int = 12
    extend_m: float = 0.06124
    turn_deg: float = 45.0
    min_chain: int = 2                   # dashes needed for a path
    # chain direction: weight of the last link vs the new dash's own axis (0.5 = old behaviour).
    # Hand-drawn dashes can be slanted while the road goes straight (owner, 2026-12-23), so the
    # positions of the dashes are a better guide than the slant of one dash.
    link_dir_weight: float = 0.5
    # a linked dash must look like the chain's dashes: length within this factor of the median
    # length so far (0 = off). Fragments of an edge line differ in length.
    similar_len_factor: float = 0.0
    # split a long, thin dark blob into dashes: in the image the gaps between far dashes close up
    # and the whole dashed line becomes one blob that is too long to be a dash (new track
    # 2026-12-23). Re-threshold the blob's contrast at these multiples of min_contrast and keep
    # the first split that gives >= 2 valid dashes. Empty = off.
    split_thresholds: tuple = ()


@dataclass
class Dash:
    x: float
    z: float
    ax: float          # unit axis (x, z), oriented away from the car
    az: float
    length: float
    width: float


@dataclass
class DashResult:
    dashes: list[Dash] = field(default_factory=list)       # all dash candidates
    chain: list[Dash] = field(default_factory=list)        # ordered from the car outwards
    path: np.ndarray | None = None                         # (N,2) x,z centre points
    heading_change_deg: float = 0.0                        # + = bends right
    turn: tuple[int, float] | None = None                  # (side +1 right / -1 left, distance m)
    arc: tuple[float, float, float] | None = None          # circle through the bend: (xc, zc, R)
    confidence: float = 0.0


class DashTracker:
    def __init__(self, cam: CameraModel, p: DashParams | None = None) -> None:
        self.cam, self.p = cam, p or DashParams()
        self._maps: dict = {}
        self._prev_x: float | None = None      # previous line x at z ~0.12
        self._miss = 0

    def reset(self) -> None:
        self._prev_x, self._miss = None, 0

    # ------------------------------------------------------------------ detection
    def _grid(self, W: int, H: int):
        key = (W, H)
        if key not in self._maps:
            p = self.p
            s = p.work_width / W
            h = int(round(H * s))
            hz = self.cam.horizon_frac if hasattr(self.cam, "horizon_frac") else 0.5
            r0 = int(min(h - 2, max(0, (hz + p.horizon_margin_frac) * h)))
            self._maps[key] = (s, h, r0)
        return self._maps[key]

    def find_dashes(self, image_bgr: np.ndarray) -> list[Dash]:
        p = self.p
        H, W = image_bgr.shape[:2]
        s, h, r0 = self._grid(W, H)
        small = cv2.resize(image_bgr, (p.work_width, h), interpolation=cv2.INTER_AREA)
        g = cv2.cvtColor(small[r0:], cv2.COLOR_BGR2GRAY)
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (p.close_px, p.close_px))
        contrast = cv2.subtract(cv2.morphologyEx(g, cv2.MORPH_CLOSE, k), g)
        strong = contrast >= p.min_contrast
        weak = (contrast >= p.link_contrast).astype(np.uint8)
        n, lab, st, _ = cv2.connectedComponentsWithStats(weak, connectivity=8)
        has_strong = np.zeros(n, bool)
        has_strong[np.unique(lab[strong])] = True
        out: list[Dash] = []

        def measure(ys, xs, y0, x0):
            """Pixels (relative to y0/x0 in the work strip) -> (Dash or None, reason, length, width)."""
            if len(xs) > 300:
                sel = np.linspace(0, len(xs) - 1, 300).astype(int)
                xs, ys = xs[sel], ys[sel]
            u = (xs + x0 + 0.5) / s
            v = (ys + y0 + r0 + 0.5) / s
            gx, gz = self.cam.image_to_ground(u, v, W, H)
            ok = np.isfinite(gx) & np.isfinite(gz)
            if ok.sum() < 3:
                return None, "ground", 0.0, 0.0
            gx, gz = gx[ok], gz[ok]
            cx, cz = float(gx.mean()), float(gz.mean())
            if not (p.z_range[0] <= cz <= p.z_range[1]):
                return None, "z", 0.0, 0.0
            P = np.stack([gx - cx, gz - cz], 1)
            ev, evec = np.linalg.eigh(np.cov(P.T) + 1e-12 * np.eye(2))
            length, width = 4 * math.sqrt(max(ev[1], 0)), 4 * math.sqrt(max(ev[0], 0))
            if width > p.max_width_m:
                return None, "wide", length, width
            if length > p.len_m[1]:
                return None, "long", length, width
            if length < p.len_m[0] or length < p.min_aspect * max(width, 1e-4):
                return None, "short", length, width
            ax, az = float(evec[0, 1]), float(evec[1, 1])
            if az < 0:
                ax, az = -ax, -az
            return Dash(cx, cz, ax, az, length, width), "ok", length, width

        for i in range(1, n):
            area = int(st[i, cv2.CC_STAT_AREA])
            if not has_strong[i] or area < p.min_px or area > p.max_px:
                continue
            x0, y0, bw, bh = (int(v) for v in st[i, :4])
            blob = lab[y0:y0 + bh, x0:x0 + bw] == i
            ys, xs = np.nonzero(blob)
            d, why, _, _ = measure(ys, xs, y0, x0)
            if d is not None:
                out.append(d)
                continue
            if why != "long" or not p.split_thresholds:
                continue
            cb = np.where(blob, contrast[y0:y0 + bh, x0:x0 + bw], 0)
            for f in p.split_thresholds:
                m = (cb >= f * p.min_contrast).astype(np.uint8)
                n2, lab2, st2, _ = cv2.connectedComponentsWithStats(m, connectivity=4)
                parts = []
                for j in range(1, n2):
                    if st2[j, cv2.CC_STAT_AREA] < p.min_px:
                        continue
                    yj, xj = np.nonzero(lab2 == j)
                    dj, _, _, _ = measure(yj, xj, y0, x0)
                    if dj is not None:
                        parts.append(dj)
                if len(parts) >= 2:
                    out.extend(parts)
                    break
        return out

    # ------------------------------------------------------------------ chain
    def _start(self, dashes: list[Dash]) -> Dash | None:
        p = self.p
        best, cost = None, 1e9
        for d in dashes:
            if d.z > p.max_start_z:
                continue
            if self._prev_x is not None:
                off = abs(d.x - self._prev_x)
                if off > p.track_x_tol + 0.3 * max(0.0, d.z - 0.12):
                    continue
            elif abs(d.x) > p.max_start_x:
                continue
            c = d.z + 0.5 * abs(d.x - (self._prev_x or 0.0))
            if c < cost:
                best, cost = d, c
        return best

    def _chain(self, dashes: list[Dash], first: Dash) -> list[Dash]:
        p = self.p
        chain = [first]
        used = {id(first)}
        dx, dz = first.ax, first.az
        cos_bend = math.cos(math.radians(p.max_bend_deg))
        cos_axis = math.cos(math.radians(p.max_axis_deg))
        while len(chain) < p.max_dashes:
            cur = chain[-1]
            best, bcost = None, 1e9
            for d in dashes:
                if id(d) in used:
                    continue
                vx, vz = d.x - cur.x, d.z - cur.z
                L = math.hypot(vx, vz)
                if not (p.link_m[0] <= L <= p.link_m[1]):
                    continue
                ux, uz = vx / L, vz / L
                cb = ux * dx + uz * dz
                if cb < cos_bend:
                    continue
                if abs(ux * d.ax + uz * d.az) < cos_axis:
                    continue
                if p.similar_len_factor > 0:
                    med = float(np.median([c.length for c in chain]))
                    if not (med / p.similar_len_factor <= d.length <= med * p.similar_len_factor):
                        continue
                c = L * (2.0 - cb)
                if c < bcost:
                    best, bcost, bu = d, c, (ux, uz)
            if best is None:
                break
            ax, az = best.ax, best.az
            if ax * bu[0] + az * bu[1] < 0:
                ax, az = -ax, -az
            wl = p.link_dir_weight
            dx, dz = wl * bu[0] + (1 - wl) * ax, wl * bu[1] + (1 - wl) * az
            n = math.hypot(dx, dz)
            dx, dz = dx / n, dz / n
            chain.append(best)
            used.add(id(best))
        return chain

    # ------------------------------------------------------------------ main
    def update(self, image_bgr: np.ndarray) -> DashResult:
        p = self.p
        dashes = self.find_dashes(image_bgr)
        res = DashResult(dashes=dashes)
        first = self._start(dashes)
        if first is None:
            self._lost()
            return res
        chain = self._chain(dashes, first)
        if len(chain) < p.min_chain:
            self._lost()
            return res
        res.chain = chain
        pts = [(c.x, c.z) for c in chain]
        # back to the car along the first dash's axis (the line passes under the car)
        f = chain[0]
        back = max(0.0, f.z - 0.03)
        k = back / max(f.az, 0.3)
        head = [(f.x - f.ax * k * t, f.z - f.az * k * t) for t in (1.0, 0.5)]
        last = chain[-1]
        if len(chain) >= 2:
            vx, vz = last.x - chain[-2].x, last.z - chain[-2].z
            L = math.hypot(vx, vz)
            ex, ez = vx / L, vz / L
        else:
            ex, ez = last.ax, last.az
        tail = [(last.x + ex * p.extend_m, last.z + ez * p.extend_m)]
        res.path = np.array(head + pts + tail, dtype=np.float64)
        # heading along the chain: first dash axis -> last link
        h0 = math.atan2(f.ax, f.az)
        h1 = math.atan2(ex, ez)
        dh = math.degrees(math.atan2(math.sin(h1 - h0), math.cos(h1 - h0)))
        res.heading_change_deg = dh
        if abs(dh) >= p.turn_deg:
            # distance to the first link whose heading has turned past turn_deg
            s, hp = 0.0, h0
            for a, b in zip(chain, chain[1:]):
                hb = math.atan2(b.x - a.x, b.z - a.z)
                s += math.hypot(b.x - a.x, b.z - a.z)
                if abs(math.degrees(math.atan2(math.sin(hb - h0), math.cos(hb - h0)))) >= p.turn_deg:
                    break
                hp = hb
            res.turn = (1 if dh > 0 else -1, float(math.hypot(f.x, f.z) + s))
            res.arc = self._fit_arc(chain, h0, res.turn[0])
        res.confidence = min(1.0, len(chain) / 5.0)
        # line position at z ~0.12 for the next frame's start
        z = res.path[:, 1]
        i = int(np.argmin(np.abs(z - 0.12)))
        self._prev_x = float(res.path[i, 0])
        self._miss = 0
        return res

    def _fit_arc(self, chain: list[Dash], h0: float, side: int):
        """Circle through the dashes of the bend (from the link before the heading first leaves
        the start direction by 12 deg). Its centre tells where to start turning: a car whose turn
        radius matches the road's follows the road if it starts when the centre is abeam."""
        k0 = len(chain) - 1
        for i, (a, b) in enumerate(zip(chain, chain[1:])):
            hb = math.atan2(b.x - a.x, b.z - a.z)
            if abs(math.atan2(math.sin(hb - h0), math.cos(hb - h0))) >= math.radians(12):
                k0 = i
                break
        pts = np.array([(c.x, c.z) for c in chain[k0:]])
        if len(pts) < 3:
            return None
        A = np.column_stack([2 * pts[:, 0], 2 * pts[:, 1], np.ones(len(pts))])
        bvec = (pts ** 2).sum(1)
        try:
            (xc, zc, c0), *_ = np.linalg.lstsq(A, bvec, rcond=None)
        except np.linalg.LinAlgError:
            return None
        r2 = c0 + xc * xc + zc * zc
        if r2 <= 0:
            return None
        R = math.sqrt(r2)
        if not (0.03 <= R <= 0.45) or (xc - pts[0, 0]) * side <= 0:
            return None
        return (float(xc), float(zc), float(R))

    def _lost(self) -> None:
        self._miss += 1
        if self._miss > 3:
            self._prev_x = None
