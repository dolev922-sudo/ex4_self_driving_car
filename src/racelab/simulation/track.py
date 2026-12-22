"""Closed race tracks: centreline geometry, queries and a procedural generator.

World frame: X right, Y up (metres), yaw counter-clockwise from +X. Driving direction =
increasing arc length s. Lateral offset d is positive to the RIGHT of the driving
direction (same convention as the vehicle/camera frame: x right).
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np


@dataclass
class TrackStyle:
    """Appearance (RGB). Randomised for robustness tests (NFR-08)."""

    road: tuple[int, int, int] = (38, 44, 58)          # dark blue-grey mat (as in the class videos)
    ground: tuple[int, int, int] = (205, 185, 120)     # beige verge
    floor: tuple[int, int, int] = (190, 160, 120)      # room floor around the mat
    edge_line: tuple[int, int, int] = (235, 235, 235)
    centre_line: tuple[int, int, int] = (235, 235, 235)
    kerb_a: tuple[int, int, int] = (210, 40, 40)
    kerb_b: tuple[int, int, int] = (235, 235, 235)
    grass: tuple[int, int, int] = (90, 190, 60)
    edge_line_w: float = 0.008
    centre_line_w: float = 0.008
    dash_len: float = 0.03
    dash_gap: float = 0.035
    centre_dashed: bool = True
    draw_centre: bool = True
    kerb_w: float = 0.015
    kerb_block: float = 0.02
    kerb_min_curv: float = 2.0      # 1/m: kerbs on sections tighter than R = 0.5 m
    texture_noise: float = 6.0      # road texture std (printed mat grain)

    @staticmethod
    def random(rng: np.random.Generator) -> "TrackStyle":
        def col():
            return tuple(int(v) for v in rng.integers(0, 256, 3))
        road = col()
        # keep the road distinguishable from the verge (perception needs *some* contrast)
        ground = col()
        while np.abs(np.subtract(road, ground)).sum() < 120:
            ground = col()
        line = col()
        return TrackStyle(road=road, ground=ground, floor=col(), edge_line=line,
                          centre_line=line if rng.random() < 0.7 else col(),
                          kerb_a=col(), kerb_b=col(), grass=col(),
                          centre_dashed=bool(rng.random() < 0.7),
                          draw_centre=bool(rng.random() < 0.85),
                          texture_noise=float(rng.uniform(0, 12)))


@dataclass
class Track:
    centre: np.ndarray            # (N,2) closed polyline, uniformly resampled, no duplicate end
    width: float                  # road width (m), edge to edge
    style: TrackStyle = field(default_factory=TrackStyle)
    name: str = "track"
    ds: float = 0.005
    # optional top-down photo used as the world texture instead of the procedural mat:
    # {"path": <abs path>, "x0": m, "y1": m, "res": m/px} (world x of column 0, y of row 0)
    texture: dict | None = None

    def __post_init__(self) -> None:
        c = np.asarray(self.centre, dtype=np.float64)
        c = _resample_closed(c, self.ds)
        self.centre = c
        nxt = np.roll(c, -1, axis=0)
        seg = nxt - c
        self.seg_len = np.hypot(seg[:, 0], seg[:, 1])
        self.s = np.concatenate([[0.0], np.cumsum(self.seg_len)[:-1]])
        self.length = float(self.seg_len.sum())
        self.heading = np.arctan2(seg[:, 1], seg[:, 0])
        dh = np.angle(np.exp(1j * (np.roll(self.heading, -1) - self.heading)))
        self.curvature = dh / self.seg_len          # + = left turn (CCW)
        # right normal of the driving direction
        self.normal_right = np.stack([np.sin(self.heading), -np.cos(self.heading)], axis=1)
        # python-float copies for fast scalar queries
        self._cx, self._cy = c[:, 0].tolist(), c[:, 1].tolist()
        self._nx, self._ny = self.normal_right[:, 0].tolist(), self.normal_right[:, 1].tolist()
        self._s, self._seg = self.s.tolist(), self.seg_len.tolist()
        self.last_index = 0

    # ------------------------------------------------------------------ queries
    def nearest_index(self, p: np.ndarray, hint: int | None = None, window: int = 80) -> int:
        """Nearest centreline vertex; with ``hint`` only a window around it is searched
        (falls back to a global search if the best match sits on the window edge)."""
        n = len(self.centre)
        if hint is not None:
            idx = (np.arange(-window, window + 1) + hint) % n
            diff = self.centre[idx] - p
            k = int(np.argmin(diff[:, 0] ** 2 + diff[:, 1] ** 2))
            if 0 < k < 2 * window:
                return int(idx[k])
        diff = self.centre - p
        return int(np.argmin(diff[:, 0] ** 2 + diff[:, 1] ** 2))

    def project(self, p: np.ndarray, hint: int | None = None) -> tuple[float, float, float]:
        """World point -> (s, d (+right), track heading at s)."""
        p = np.asarray(p, dtype=np.float64)
        i = self.nearest_index(p, hint)
        self.last_index = i
        # refine on the two adjacent segments (plain floats: numpy is slow for scalars)
        px, py = float(p[0]), float(p[1])
        n = len(self.centre)
        best = (1e18, 0.0, 0, 0.0, 0.0)
        for j in ((i - 1) % n, i):
            ax, ay = self._cx[j], self._cy[j]
            bx, by = self._cx[(j + 1) % n], self._cy[(j + 1) % n]
            abx, aby = bx - ax, by - ay
            tt = ((px - ax) * abx + (py - ay) * aby) / max(1e-12, abx * abx + aby * aby)
            tt = 0.0 if tt < 0 else (1.0 if tt > 1 else tt)
            qx, qy = ax + tt * abx, ay + tt * aby
            dist2 = (px - qx) ** 2 + (py - qy) ** 2
            if dist2 < best[0]:
                best = (dist2, tt, j, qx, qy)
        _, tt, j, qx, qy = best
        s = (self._s[j] + tt * self._seg[j]) % self.length
        d = (px - qx) * self._nx[j] + (py - qy) * self._ny[j]
        return float(s), d, float(self.heading[j])

    def project_many(self, pts: np.ndarray, hint: int | None = None) -> np.ndarray:
        """Vectorised |lateral distance| to the centreline (nearest vertex approximation)."""
        pts = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
        if hint is not None:
            idx = (np.arange(-40, 41) + hint) % len(self.centre)
            d2 = ((pts[:, None, :] - self.centre[idx][None]) ** 2).sum(-1)
            k = d2.argmin(axis=1)
            if np.all((k > 0) & (k < len(idx) - 1)):
                i = idx[k]
                return np.abs(((pts - self.centre[i]) * self.normal_right[i]).sum(-1))
        d2 = ((pts[:, None, :] - self.centre[None, :, :]) ** 2).sum(-1)
        i = d2.argmin(axis=1)
        return np.abs(((pts - self.centre[i]) * self.normal_right[i]).sum(-1))

    def pose_at(self, s: float, d: float = 0.0) -> tuple[float, float, float]:
        s = s % self.length
        j = int(np.searchsorted(self.s, s, side="right") - 1)
        t = (s - self.s[j]) / self.seg_len[j]
        a = self.centre[j]
        b = self.centre[(j + 1) % len(self.centre)]
        p = a + t * (b - a) + d * self.normal_right[j]
        return float(p[0]), float(p[1]), float(self.heading[j])

    def bounds(self, margin: float = 0.0) -> tuple[float, float, float, float]:
        lo = self.centre.min(axis=0) - self.width / 2 - margin
        hi = self.centre.max(axis=0) + self.width / 2 + margin
        return float(lo[0]), float(lo[1]), float(hi[0]), float(hi[1])

    def min_radius(self) -> float:
        k = np.abs(self.curvature).max()
        return float("inf") if k == 0 else float(1.0 / k)

    def self_clearance(self) -> float:
        """Min distance between centreline points that are far apart along the track."""
        c = self.centre[:: max(1, int(0.02 / self.ds))]
        sp = self.s[:: max(1, int(0.02 / self.ds))]
        d = np.sqrt(((c[:, None] - c[None]) ** 2).sum(-1))
        ds = np.abs(sp[:, None] - sp[None])
        ds = np.minimum(ds, self.length - ds)
        far = ds > 3 * self.width
        return float(d[far].min()) if far.any() else float("inf")

    # ------------------------------------------------------------------ io
    def to_dict(self) -> dict:
        return {"schema_version": 1, "name": self.name, "width": self.width,
                "centre": self.centre[:: max(1, int(0.02 / self.ds))].round(5).tolist(),
                "style": asdict(self.style)}

    def save(self, path: str | Path) -> None:
        Path(path).write_text(json.dumps(self.to_dict()), encoding="utf-8")

    @classmethod
    def load(cls, path: str | Path) -> "Track":
        d = json.loads(Path(path).read_text(encoding="utf-8"))
        st = d.get("style", {})
        st = {k: tuple(v) if isinstance(v, list) else v for k, v in st.items()}
        return cls(np.asarray(d["centre"]), float(d["width"]), TrackStyle(**st), d.get("name", "track"))


def _resample_closed(c: np.ndarray, ds: float) -> np.ndarray:
    if np.allclose(c[0], c[-1]):
        c = c[:-1]
    closed = np.vstack([c, c[:1]])
    seg = np.hypot(*np.diff(closed, axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    L = s[-1]
    n = max(16, int(round(L / ds)))
    q = np.linspace(0, L, n, endpoint=False)
    return np.stack([np.interp(q, s, closed[:, 0]), np.interp(q, s, closed[:, 1])], axis=1)


@dataclass
class GeneratorParams:
    width: float = 0.14                 # VERIFIED-USER road width 0.12-0.16 m (2026-12-21)
    size: tuple[float, float] = (1.2, 0.8)   # bounding box of the centreline (m); class mat ~1.06 x 0.66
    harmonics: int = 5
    amplitude: float = 0.35
    min_radius: float = 0.15            # feasibility: > car min turning radius (~0.09-0.12 m) + margin
    min_clearance_factor: float = 1.6   # centreline-to-centreline distance / width


def generate(seed: int, params: GeneratorParams | None = None, style: TrackStyle | None = None,
             max_tries: int = 500) -> Track:
    """Random smooth closed track (star-shaped Fourier radius → never self-intersects),
    rejected until it satisfies the curvature and clearance constraints."""
    p = params or GeneratorParams()
    rng = np.random.default_rng(seed)
    th = np.linspace(0, 2 * np.pi, 1440, endpoint=False)
    for _ in range(max_tries):
        r = np.ones_like(th)
        for k in range(2, p.harmonics + 1):
            r += rng.uniform(0, p.amplitude / k) * np.cos(k * th + rng.uniform(0, 2 * np.pi))
        if r.min() <= 0.2:
            continue
        pts = np.stack([r * np.cos(th), r * np.sin(th)], axis=1)
        pts -= pts.mean(axis=0)
        span = pts.max(axis=0) - pts.min(axis=0)
        pts *= np.array(p.size) / span
        tr = Track(pts, p.width, style or TrackStyle(), name=f"proc_{seed}")
        if tr.min_radius() >= p.min_radius and tr.self_clearance() >= p.min_clearance_factor * p.width:
            # start on the longest low-curvature stretch (like a start/finish straight)
            k = np.abs(tr.curvature)
            win = max(1, int(0.3 / tr.ds))
            smooth = np.convolve(np.concatenate([k, k[:win]]), np.ones(win) / win, "valid")[: len(k)]
            start = int(np.argmin(smooth))
            tr = Track(np.roll(tr.centre, -start, axis=0), p.width, tr.style, tr.name)
            return tr
    raise RuntimeError(f"no feasible track for seed {seed} after {max_tries} tries")


def oval(length: float = 0.9, radius: float = 0.25, width: float = 0.14,
         style: TrackStyle | None = None) -> Track:
    """Stadium track (two straights + two semicircles), CCW, starting mid-straight."""
    st = length - 2 * radius
    pts = []
    n = 200
    for x in np.linspace(-st / 2, st / 2, n, endpoint=False):
        pts.append((x, -radius))
    for a in np.linspace(-math.pi / 2, math.pi / 2, n, endpoint=False):
        pts.append((st / 2 + radius * math.cos(a), radius * math.sin(a)))
    for x in np.linspace(st / 2, -st / 2, n, endpoint=False):
        pts.append((x, radius))
    for a in np.linspace(math.pi / 2, 3 * math.pi / 2, n, endpoint=False):
        pts.append((-st / 2 + radius * math.cos(a), radius * math.sin(a)))
    return Track(np.asarray(pts), width, style or TrackStyle(), name="oval")
