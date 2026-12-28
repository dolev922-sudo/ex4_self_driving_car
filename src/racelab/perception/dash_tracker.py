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
    min_width_m: float = 0.0             # > 0: thinner marks are no dashes (pencil lines)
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
    # second, wider closing kernel for dashes closer than near_z_m: a dash right in front of the car
    # is wider than close_px and would vanish, so the chain started at a later, slanted dash
    # (run 20261223_174356, 3.0 s). 0 = off.
    near_close_px: int = 0
    near_z_m: float = 0.16
    # start the chain by following the previous frame's path from the car outwards instead of its
    # x at z 0.12: in a sharp bend the line crosses that distance twice and the chain was read from
    # its far end, i.e. with the wrong turn side (same run, 44.3-44.8 s)
    path_memory: bool = False
    path_tol_m: float = 0.03             # a start dash lies this close to the previous path
    # inside a U-turn only one or two dashes stay in view (manual lap 20261222_213446, 13.7 s and
    # 21.8-23.9 s). > 0: a chain that continues the previous path may be this short; needs
    # path_memory. 0 = min_chain always.
    min_chain_tracked: int = 0
    # > 0: when the line left the view to one side in a turn, for this many frames a new chain must
    # start on that side (on the other one it is the broken-up outer edge line, not the dashes), and its
    # first dash points onwards in the turn. Needs path_memory. 0 = off.
    exit_side_frames: int = 0
    exit_heading_deg: float = 45.0       # the last path bent at least this much to that side
    exit_keep: bool = False              # only a path confirmed over frames may change the exit side
    surface_rel: float = 0.0             # > 0: the ground beside a dash must look like the ground beside
                                         # the dashes followed so far: chroma distance / chroma (floor
                                         # joints were taken for dashes, run 20261224_141743, 22 s)
    surface_learn_frames: int = 8        # learn it only from a chain followed this long
    exit_min_x_m: float = 0.0            # the new first dash lies at least this far to that side
    # > 0: after the dashes were out of view, a new chain must start on the remembered path (perception/
    # path_memory.py), within this distance (+ memory_tol_grow per metre driven blind). Between two roads
    # the line was read from its far end and the car steered right in a left bend (run 20261224_153155,
    # 19.0 s). Applies while a remembered path is given in ``memory``. 0 = off.
    memory_tol_m: float = 0.0
    memory_tol_grow: float = 0.15
    # > 0: a dash has the same colour on both sides (it is drawn on the mat). A mark whose two sides
    # differ by more than this (Lab a/b distance) is a border between two surfaces, e.g. the edge
    # of the mat against the floor (run 20261223_183656, 7.2 s). No colour is assumed. 0 = off.
    side_colour_max: float = 0.0
    side_offset_m: float = 0.010         # sampled this far beyond the mark's own half width
    # > 0: the same by brightness, for a mat without colour (white, on a grey floor): the ground on both
    # sides of a dash is at least this fraction as light as the other side and as the ground the car
    # started on. The dark gap between a white mat and the floor was followed (run 20261221_194302). 0 = off.
    side_light_min: float = 0.0
    # add dashes between the car and the first dash of the chain: a path that once started at the second
    # dash kept doing so (standing car, before run 20261224_174448)
    back_fill: bool = False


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
        self._prev_path: np.ndarray | None = None
        self.tracked = 0                       # consecutive frames whose chain continued the last one
        self._exit_side, self._exit_age = 0, 10 ** 6
        self._surface = None
        self._light: float | None = None       # Lab L of the ground under the line
        self._sides = {}
        self.memory: tuple[np.ndarray, float] | None = None    # (path in this frame, metres driven blind)

    def reset(self) -> None:
        self._prev_x, self._miss = None, 0
        self._prev_path, self.tracked = None, 0
        self._exit_side, self._exit_age = 0, 10 ** 6
        self._surface = None
        self._light = None
        self._sides = {}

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
        far = self._blobs(g, p.close_px, s, r0, W, H)
        if p.near_close_px <= p.close_px:
            return far
        # each kernel looks at the whole strip (a seam between them would cut dashes in two); the wide
        # one is used close to the car, and replaces the pieces the narrow one found of the same dash
        near = [d for d in self._blobs(g, p.near_close_px, s, r0, W, H) if d.z <= p.near_z_m]
        def covered(d: Dash) -> bool:
            for q in near:
                vx, vz = d.x - q.x, d.z - q.z
                if (abs(vx * q.ax + vz * q.az) <= 0.5 * q.length + 0.004
                        and abs(vx * q.az - vz * q.ax) <= 0.5 * q.width + 0.004):
                    return True
            return False
        return near + [d for d in far if not covered(d)]

    def _blobs(self, g: np.ndarray, close_px: int, s: float, r0: int, W: int, H: int) -> list[Dash]:
        """Dashes among the marks darker than their surroundings at one closing-kernel size."""
        p = self.p
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (close_px, close_px))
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
            if width < p.min_width_m:
                return None, "thin", length, width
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

    def _same_sides(self, image_bgr: np.ndarray, dashes: list[Dash]) -> list[Dash]:
        """Keep the marks with the same surface colour on both sides (unseen side = keep)."""
        p = self.p
        H, W = image_bgr.shape[:2]
        s, h, _ = self._grid(W, H)
        small = cv2.blur(cv2.resize(image_bgr, (p.work_width, h), interpolation=cv2.INTER_AREA), (3, 3))
        lab = cv2.cvtColor(small, cv2.COLOR_BGR2LAB).astype(np.float32)
        ab = lab[:, :, 1:]
        if self._light is None:                    # the car starts on the mat
            self._light = float(np.median(lab[int(0.80 * h):int(0.97 * h),
                                              int(0.25 * p.work_width):int(0.75 * p.work_width), 0]))
        self._lights = {}
        out = []
        self._sides = {}
        ref = self._surface
        for d in dashes:
            off = 0.5 * d.width + p.side_offset_m
            al = np.array([-0.3, 0.0, 0.3]) * d.length
            side, light = [], []
            for sg in (-1.0, 1.0):
                u, v = self.cam.ground_to_image(d.x + al * d.ax + sg * off * d.az,
                                                d.z + al * d.az - sg * off * d.ax, W, H)
                u, v = np.asarray(u) * s, np.asarray(v) * s
                ok = np.isfinite(u) & np.isfinite(v)
                ok &= (np.nan_to_num(u, nan=-1) >= 0) & (np.nan_to_num(u, nan=-1) < p.work_width - 1)
                ok &= (np.nan_to_num(v, nan=-1) >= 0) & (np.nan_to_num(v, nan=-1) < h - 1)
                if ok.any():
                    side.append(np.median(ab[v[ok].astype(int), u[ok].astype(int)], axis=0))
                    light.append(float(np.median(lab[v[ok].astype(int), u[ok].astype(int), 0])))
            if p.side_light_min > 0 and light:
                if min(light) < p.side_light_min * max(light + [self._light]):
                    continue
                self._lights[id(d)] = min(light)
            if (p.side_colour_max > 0 and len(side) == 2
                    and float(np.hypot(*(side[0] - side[1]))) > p.side_colour_max):
                continue
            if side:
                ab_d = np.mean(side, axis=0) - 128.0
                self._sides[id(d)] = ab_d
                if (p.surface_rel > 0 and ref is not None and float(np.hypot(*ref)) >= 15.0
                        and float(np.hypot(*(ab_d - ref))) > p.surface_rel * float(np.hypot(*ref))):
                    continue
            out.append(d)
        return out

    # ------------------------------------------------------------------ chain
    def _start(self, dashes: list[Dash]) -> Dash | None:
        p = self.p
        best, cost = None, 1e9
        for d in dashes:
            if d.z > p.max_start_z:
                continue
            if self._exiting() and d.x * self._exit_side < p.exit_min_x_m:
                continue
            if self._prev_x is not None and not self._exiting():
                off = abs(d.x - self._prev_x)
                if off > p.track_x_tol + 0.3 * max(0.0, d.z - 0.12):
                    continue
            elif abs(d.x) > p.max_start_x * (2.0 if self._exiting() else 1.0):
                continue
            c = d.z + 0.5 * abs(d.x - (self._prev_x or 0.0))
            if c < cost:
                best, cost = d, c
        return best

    def _start_on_path(self, dashes: list[Dash], P: np.ndarray | None = None,
                       tol: float | None = None) -> tuple[Dash, tuple[float, float]] | None:
        """First dash along the previous path (from the car outwards) and the path's direction there."""
        P = self._prev_path if P is None else P
        tol = self.p.path_tol_m if tol is None else tol
        if P is None or len(P) < 2:
            return None
        a, d = P[:-1], np.diff(P, axis=0)
        L = np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-9)
        s0 = np.concatenate([[0.0], np.cumsum(L)[:-1]])
        best, best_s = None, 1e9
        for q in dashes:
            if math.hypot(q.x, q.z) > self.p.max_start_z:
                continue
            w = np.array([q.x, q.z]) - a
            t = np.clip((w * d).sum(1) / L ** 2, 0.0, 1.0)
            r = np.hypot(*(w - t[:, None] * d).T)
            i = int(np.argmin(r))
            s = float(s0[i] + t[i] * L[i])
            if r[i] <= tol and s < best_s:
                best, best_s = (q, (float(d[i, 0] / L[i]), float(d[i, 1] / L[i]))), s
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

    def _back_fill(self, dashes: list[Dash], chain: list[Dash]) -> list[Dash]:
        """Put dashes that lead straight into the chain, nearer to the car, before its first one."""
        p = self.p
        cos_bend, cos_axis = math.cos(math.radians(p.max_bend_deg)), math.cos(math.radians(p.max_axis_deg))
        for _ in range(3):
            f = chain[0]
            if len(chain) >= 2:
                dx, dz = chain[1].x - f.x, chain[1].z - f.z
                n = math.hypot(dx, dz)
                dx, dz = dx / n, dz / n
            else:
                dx, dz = f.ax, f.az
            best, bcost = None, 1e9
            for d in dashes:
                vx, vz = f.x - d.x, f.z - d.z
                L = math.hypot(vx, vz)
                if d is f or d.z >= f.z or not (p.link_m[0] <= L <= p.link_m[1]):
                    continue
                cb = (vx * dx + vz * dz) / L
                if cb < cos_bend or abs(vx * d.ax + vz * d.az) < cos_axis * L:
                    continue
                if L * (2.0 - cb) < bcost and all(d is not c for c in chain):
                    best, bcost = d, L * (2.0 - cb)
            if best is None:
                break
            if best.ax * (f.x - best.x) + best.az * (f.z - best.z) < 0:
                best.ax, best.az = -best.ax, -best.az
            chain = [best] + chain
        return chain

    # ------------------------------------------------------------------ main
    def update(self, image_bgr: np.ndarray) -> DashResult:
        p = self.p
        dashes = self.find_dashes(image_bgr)
        if (p.side_colour_max > 0 or p.surface_rel > 0 or p.side_light_min > 0) and dashes:
            dashes = self._same_sides(image_bgr, dashes)
        res = DashResult(dashes=dashes)
        cont = self._start_on_path(dashes) if p.path_memory else None
        known = None
        if cont is None and p.memory_tol_m > 0 and self.memory is not None:
            known = self._start_on_path(dashes, self.memory[0], p.memory_tol_m + p.memory_tol_grow * self.memory[1])
            if known is None:                              # dashes, but not where the line is: another road
                self._lost()
                return res
        if cont is not None or known is not None:
            first, (tx, tz) = cont or known
            if first.ax * tx + first.az * tz < 0:          # a dash across the view has no "away"
                first.ax, first.az = -first.ax, -first.az
            if first.ax * tx + first.az * tz < math.cos(math.radians(p.max_axis_deg)):
                # a dash cut by the image edge or partly found: its axis is not the line's
                first.ax, first.az = tx, tz
        else:
            first = self._start(dashes)
            if first is not None and self._exiting():
                h = math.degrees(math.atan2(first.ax, first.az)) * self._exit_side
                if h < -45.0:                          # an axis has two directions: the turn goes on
                    first.ax, first.az = -first.ax, -first.az
        if first is None:
            self._lost()
            return res
        chain = self._chain(dashes, first)
        if p.back_fill:
            chain = self._back_fill(dashes, chain)
        short_ok = p.min_chain_tracked > 0 and cont is not None
        if len(chain) < (min(p.min_chain, p.min_chain_tracked) if short_ok else p.min_chain):
            self._lost()
            return res
        res.chain = chain
        pts = [(c.x, c.z) for c in chain]
        # back to the car along the first dash's axis (the line passes under the car)
        f = chain[0]
        back = max(0.0, f.z - 0.03)
        k = back / max(f.az, 0.3)
        head = [(f.x - f.ax * k * t, f.z - f.az * k * t) for t in (1.0, 0.5)]
        if p.path_memory and len(chain) >= 2:
            # the slant of one hand-drawn dash must not swing the path under the car
            bx, bz = chain[1].x - f.x, chain[1].z - f.z
            bl = math.hypot(bx, bz)
            if f.ax * bx + f.az * bz < bl * math.cos(math.radians(50.0)):
                f.ax, f.az = bx / bl, bz / bl              # axis contradicts the next dash
            hx, hz = 0.5 * (f.ax + bx / bl), 0.5 * (f.az + bz / bl)
            hl = math.hypot(hx, hz)
            if hl > 0.5 and hz / hl > 0.2:
                hx, hz = hx / hl, hz / hl
                k = min(back / hz, 0.06)
                head = [(f.x - hx * k * t, f.z - hz * k * t) for t in (1.0, 0.5)]
            else:                                          # it runs across the view: no way back
                head = []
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
        if p.path_memory:
            self.tracked = self.tracked + 1 if cont is not None else 0
            self._prev_path = res.path
            hx, hz = res.path[-1] - res.path[-2]
            he = math.degrees(math.atan2(hx, hz))
            if p.exit_keep and self.tracked < 2 and not self._exiting():
                self._exit_side = 0                    # one false chain must not choose a side
            elif not p.exit_keep or self.tracked >= 2:
                self._exit_side = 0 if abs(he) < p.exit_heading_deg else (1 if he > 0 else -1)
                self._exit_age = 0
            else:
                self._exit_age += 1
            if p.side_light_min > 0 and self.tracked >= p.surface_learn_frames and len(chain) >= 3:
                seen = [self._lights[id(c)] for c in chain if id(c) in self._lights]
                if seen:                                   # follows exposure and lighting
                    self._light = 0.95 * self._light + 0.05 * float(np.median(seen))
            if p.surface_rel > 0 and self.tracked >= p.surface_learn_frames and len(chain) >= 3:
                seen = [self._sides[id(c)] for c in chain if id(c) in self._sides]
                if seen:
                    ab = np.median(seen, axis=0)
                    self._surface = ab if self._surface is None else 0.9 * self._surface + 0.1 * ab
        return res

    def _exiting(self) -> bool:
        """The line was last seen bending to one side, a short time ago."""
        return (self.p.exit_side_frames > 0 and self._exit_side != 0
                and 0 < self._exit_age <= self.p.exit_side_frames)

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
        self._exit_age += 1
        self.tracked = 0
        if self._miss > 3:
            self._prev_x = None
            self._prev_path = None
