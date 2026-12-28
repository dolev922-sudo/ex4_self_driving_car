"""Remember the shape of the road ahead and move it with the car (owner's idea, 2026-12-24).

Before a U-turn the camera sees all of it; once the car is in the turn the dashes leave the view.
Only the side of the turn was remembered then, not its shape. Here the last seen dash path is
kept in ground coordinates and shifted by the car's own motion, so the car can keep following it.

* ``FloorMotion``: motion between two frames from the floor itself (corner features + optical flow,
  projected to the ground, rigid 2-D fit with RANSAC). No wheel sensors, no command model: the
  real speed differs from the model by up to 50 % (battery, full lock).
* ``PathMemory``: the path (near -> far). New dashes replace the part they cover; the part beyond
  the last visible dash is kept. It ends when the motion cannot be measured, or after a maximum
  distance driven without seeing the line.

Units: camera ground frame, metres (x right, z forward from the camera).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

from racelab.perception.camera import CameraModel


@dataclass
class PathMemoryParams:
    work_width: int = 640
    # weigh every point by the directions in which its surroundings show motion: a point on a long line says
    # nothing about motion along it (white mat, 2026-12-24: stretches read at a third of the true speed)
    edge_aware: bool = False
    max_features: int = 200
    max_z_m: float = 0.5                 # floor features further away are too imprecise
    min_inliers: int = 8
    ransac_m: float = 0.004
    max_step_m: float = 0.06             # a larger jump between two frames is a wrong fit
    max_step_deg: float = 20.0
    # measured rotation is multiplied by this. On four real drives the remembered path drifted to the
    # inside of the U-turns; 1.06-1.12 removes the drift (PROVISIONAL, real camera only)
    yaw_gain: float = 1.0
    max_missed: int = 4                  # frames without a motion fit (last motion repeated)
    max_blind_m: float = 0.40            # path length driven without seeing the line
    join_m: float = 0.03                 # the old far part continues a new chain within this distance
    first_dashes: int = 3                # a new memory needs this many dashes ...
    first_frames: int = 8                # ... in a chain followed this long (a false chain at the
                                         # start was driven along, simulator seed 2)
    step_m: float = 0.005
    behind_m: float = 0.04               # keep this much path behind the nearest point


class FloorMotion:
    """Rigid motion of the ground points from the previous frame to this one: new = R(a) old + t."""

    def __init__(self, cam: CameraModel, p: PathMemoryParams) -> None:
        self.cam, self.p = cam, p
        self._prev: np.ndarray | None = None
        self._mask: np.ndarray | None = None
        self._m = (0.0, 0.0, 0.0)            # last motion (edge_aware)

    def reset(self) -> None:
        self._prev = None
        self._m = (0.0, 0.0, 0.0)

    def update(self, image_bgr: np.ndarray) -> tuple[float, float, float] | None:
        p = self.p
        W = p.work_width
        H = int(round(image_bgr.shape[0] * W / image_bgr.shape[1]))
        g = cv2.cvtColor(cv2.resize(image_bgr, (W, H), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
        prev, self._prev = self._prev, g
        if prev is None or prev.shape != g.shape:
            return None
        if self._mask is None or self._mask.shape != g.shape:
            self._mask = np.zeros((H, W), np.uint8)
            self._mask[int(self.cam.horizon_row(H, W) + 0.08 * H):int(0.95 * H), :] = 255
        p0 = cv2.goodFeaturesToTrack(prev, p.max_features, 0.01, 6, mask=self._mask)
        if p0 is None or len(p0) < p.min_inliers:
            return None
        lk = dict(winSize=(21, 21), maxLevel=3)
        p1, s1, _ = cv2.calcOpticalFlowPyrLK(prev, g, p0, None, **lk)
        pb, s2, _ = cv2.calcOpticalFlowPyrLK(g, prev, p1, None, **lk)
        good = (s1[:, 0] == 1) & (s2[:, 0] == 1) & (np.linalg.norm((pb - p0)[:, 0], axis=1) < 0.7)
        a, b = p0[good, 0], p1[good, 0]
        if p.edge_aware:
            return self._fit_edge_aware(prev, a, b, W, H)
        xa, za = self.cam.image_to_ground(a[:, 0], a[:, 1], W, H)
        xb, zb = self.cam.image_to_ground(b[:, 0], b[:, 1], W, H)
        ok = np.isfinite(xa) & np.isfinite(xb) & (za < p.max_z_m) & (zb < p.max_z_m)
        if ok.sum() < p.min_inliers:
            return None
        A0, B0 = np.c_[xa, za][ok], np.c_[xb, zb][ok]
        M, inl = cv2.estimateAffinePartial2D(A0.astype(np.float32), B0.astype(np.float32),
                                             method=cv2.RANSAC, ransacReprojThreshold=p.ransac_m)
        if M is None or inl.sum() < p.min_inliers:
            return None
        sel = inl[:, 0] == 1
        # rigid refit on the inliers (no scale: the camera height does not change)
        ca, cb = A0[sel].mean(0), B0[sel].mean(0)
        qa, qb = A0[sel] - ca, B0[sel] - cb
        ang = math.atan2(float((qa[:, 0] * qb[:, 1] - qa[:, 1] * qb[:, 0]).sum()), float((qa * qb).sum()))
        c, s = math.cos(ang), math.sin(ang)
        tx, tz = cb[0] - (c * ca[0] - s * ca[1]), cb[1] - (s * ca[0] + c * ca[1])
        if math.hypot(tx, tz) > p.max_step_m or abs(math.degrees(ang)) > p.max_step_deg:
            return None
        return ang, float(tx), float(tz)

    def _fit_edge_aware(self, prev: np.ndarray, a: np.ndarray, b: np.ndarray, W: int, H: int):
        """Motion that explains the picture flow, each point counted only across the edges it lies on."""
        p = self.p
        x, z = self.cam.image_to_ground(a[:, 0], a[:, 1], W, H)
        ok = np.isfinite(x) & np.isfinite(z) & (z < p.max_z_m)
        if ok.sum() < p.min_inliers:
            return None
        a, b, x, z = a[ok], b[ok], x[ok], z[ok]
        gx, gy = cv2.Sobel(prev, cv2.CV_32F, 1, 0), cv2.Sobel(prev, cv2.CV_32F, 0, 1)
        i, j = np.clip(a[:, 1].round().astype(int), 0, H - 1), np.clip(a[:, 0].round().astype(int), 0, W - 1)
        T = [cv2.boxFilter(q, -1, (15, 15))[i, j].astype(float) for q in (gx * gx, gx * gy, gy * gy)]
        mean, dif = (T[0] + T[2]) / 2, np.hypot((T[0] - T[2]) / 2, T[1])
        l1, l2 = mean + dif, np.maximum(0.0, mean - dif)
        th = 0.5 * np.arctan2(2 * T[1], T[0] - T[2])
        n = np.stack([np.cos(th), np.sin(th)], 1)                 # across the edge
        e = np.stack([-n[:, 1], n[:, 0]], 1)                      # along it
        along = np.sqrt(np.clip((l2 / np.maximum(l1, 1e-6) - 0.05) / 0.25, 0.0, 1.0))      # 0 = a line, 1 = a corner

        def residual(m):
            c, s = math.cos(m[0]), math.sin(m[0])
            u, v = self.cam.ground_to_image(c * x - s * z + m[1], s * x + c * z + m[2], W, H)
            d = np.stack([u, v], 1) - b
            return np.r_[(d * n).sum(1), along * (d * e).sum(1)]

        best = None
        for start in (self._m, (0.0, 0.0, 0.0)):
            m = np.array(start, float)
            for _ in range(8):
                r = residual(m)
                if not np.isfinite(r).all():
                    break
                w = 1.0 / (1.0 + (r / 1.0) ** 2)                  # px; wrong matches fade out
                J = np.stack([(residual(m + dm) - r) / 1e-4 for dm in 1e-4 * np.eye(3)], 1)
                A = (J * w[:, None]).T @ J + np.diag([1e-3, 1e-1, 1e-1])
                step = np.linalg.solve(A, -(J * w[:, None]).T @ r)
                m = m + step
                if np.abs(step).max() < 1e-5:
                    break
            r = residual(m)
            if np.isfinite(r).all():
                cost = float(np.log1p(r ** 2).sum())
                if best is None or cost < best[0]:
                    best = (cost, m, r)
        if best is None:
            return None
        m, r = best[1], best[2][: len(x)]
        if (np.abs(r) < 1.0).sum() < p.min_inliers or math.hypot(m[1], m[2]) > p.max_step_m or \
                abs(math.degrees(m[0])) > p.max_step_deg:
            return None
        self._m = tuple(float(q) for q in m)
        return self._m


def _resample(path: np.ndarray, step: float) -> np.ndarray:
    d = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(path, axis=0).T))])
    keep = np.concatenate([[True], np.diff(d) > 1e-9])
    path, d = path[keep], d[keep]
    n = max(2, int(d[-1] / step) + 1)
    q = np.linspace(0.0, d[-1], n)
    return np.stack([np.interp(q, d, path[:, 0]), np.interp(q, d, path[:, 1])], 1)


class PathMemory:
    def __init__(self, cam: CameraModel, p: PathMemoryParams | None = None) -> None:
        self.p = p or PathMemoryParams()
        self.motion = FloorMotion(cam, self.p)
        self._car = np.array([0.0, -cam.camera_ahead_of_rear_axle_m])
        self.reset()

    def reset(self) -> None:
        self.motion.reset()
        self.path: np.ndarray | None = None
        self.travel_m = 0.0                  # distance driven, all frames
        self.turned_rad = 0.0                # heading change, + = right, all frames
        self.blind_m = 0.0                   # distance driven since the line was last seen
        self._last = (0.0, 0.0, 0.0)
        self._missed = 0

    def update(self, image_bgr: np.ndarray, seen: np.ndarray | None) -> np.ndarray | None:
        """advance() + finish(); see finish()."""
        self.advance(image_bgr)
        return self.finish(seen)

    def advance(self, image_bgr: np.ndarray) -> None:
        """Move the remembered path by the car's motion since the previous frame."""
        p = self.p
        m = self.motion.update(image_bgr)
        if m is None:
            self._missed += 1
            m = self._last
        else:
            if p.yaw_gain != 1.0:
                m = self._scaled(m)
            self._missed, self._last = 0, m
        if self._missed <= p.max_missed:
            sa, ca = math.sin(m[0]), math.cos(m[0])
            moved = np.array([-sa * self._car[1], ca * self._car[1]]) + np.array(m[1:]) - self._car
            step = float(np.hypot(*moved))
            self.travel_m += step
            self.turned_rad += m[0]
        else:
            step = 0.0
        if self.path is not None:
            if self._missed > p.max_missed:
                self.path = None
            else:
                c, s = math.cos(m[0]), math.sin(m[0])
                self.path = self.path @ np.array([[c, s], [-s, c]]) + np.array(m[1:])
                self.blind_m += step

    def ahead(self) -> np.ndarray | None:
        """The remembered path from the car onwards, moved to this frame (after advance())."""
        if self.path is None:
            return None
        P = self.path[self._nearest(self._car):]
        return P if len(P) >= 4 else None

    def finish(self, seen: np.ndarray | None) -> np.ndarray | None:
        """``seen``: the dash centres of a confirmed chain (near -> far), or None. Returns the
        remembered path from the first dash in view onwards (from the car when none is), or None.
        The part beside or behind the car is not returned while dashes are in view: after cutting a
        corner it looks like a bend to the other side (run 20261224_145708, full left in a right turn)."""
        p = self.p
        if seen is not None and len(seen) >= (2 if self.path is not None else p.first_dashes):
            self._merge(np.asarray(seen, float))
            self.blind_m = 0.0
        if self.path is None:
            return None
        if self.blind_m > p.max_blind_m:
            self.path = None
            return None
        i = self._nearest(self._car)
        first = None if seen is None or self.blind_m > 0 else \
            int(np.argmin(np.hypot(*(self.path - np.asarray(seen[0], float)).T)))
        back = max(0, i - int(p.behind_m / p.step_m))
        self.path = self.path[back:]
        i -= back
        if first is not None:
            i = max(i, first - back)
        if len(self.path) - i < 4:
            return None
        return self.path[i:]

    def _scaled(self, m: tuple[float, float, float]) -> tuple[float, float, float]:
        """More rotation about the car's rear axle, same travel."""
        a0, a1 = m[0], m[0] * self.p.yaw_gain
        rot = lambda a, q: np.array([math.cos(a) * q[0] - math.sin(a) * q[1],      # noqa: E731
                                     math.sin(a) * q[0] + math.cos(a) * q[1]])
        t = rot(a0, self._car) + np.array(m[1:]) - rot(a1, self._car)
        return a1, float(t[0]), float(t[1])

    def _nearest(self, q: np.ndarray) -> int:
        """Nearest point, searched only along the first part of the path: the far leg of a U-turn
        can be as close to the car as the near one."""
        d = np.hypot(*(self.path - q).T)
        n = min(len(d), int((self.p.behind_m + 0.06) / self.p.step_m) + 1)
        return int(np.argmin(d[:n]))

    def _merge(self, seen: np.ndarray) -> None:
        new = _resample(seen, self.p.step_m)
        old = self.path
        if old is not None and len(old) > 3:
            d = np.hypot(*(old - new[-1]).T)
            j = int(np.argmin(d))
            # the old far part goes on from the last visible dash, in the same direction
            if d[j] <= self.p.join_m and len(old) - j > 3:
                k = min(j + 6, len(old) - 1)
                u, w = old[k] - old[j], new[-1] - new[max(0, len(new) - 7)]
                if float(u @ w) > 0.5 * float(np.hypot(*u) * np.hypot(*w)):
                    # shift fades out along the kept part: no step in the path
                    off = new[-1] - old[j]
                    tail = old[j + 1:]
                    f = np.exp(-np.arange(1, len(tail) + 1) * self.p.step_m / 0.05)[:, None]
                    new = np.vstack([new, tail + off * f])
            # what lies before the first visible dash is under or beside the car: keep it too
            d0 = np.hypot(*(old - new[0]).T)
            i = int(np.argmin(d0))
            if d0[i] <= self.p.join_m and i > 0:
                head = old[:i]
                f = np.exp(-np.arange(len(head), 0, -1) * self.p.step_m / 0.05)[:, None]
                new = np.vstack([head + (new[0] - old[i]) * f, new])
        self.path = new
