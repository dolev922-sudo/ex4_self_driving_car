"""Advanced procedural track generator (Track Studio, M5).

Families (all deterministic per seed, all rejected until feasible):

* ``fourier`` - smooth star-shaped loop from a random Fourier radius (the M3 generator);
* ``blob``    - random control points around an ellipse, joined by a Catmull-Rom spline
                (irregular, organic shapes; can have hairpins);
* ``fillet``  - a random star-shaped polygon whose corners are replaced by circular arcs:
                straights + constant-radius turns, like printed class mats.

``difficulty`` in [0, 1] tightens turns and adds shape complexity. Feasibility is judged by
:mod:`racelab.track_studio.feasibility` against a :class:`VehicleParams` (sim defaults
if none is given) - the generator does not hard-code car limits.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass

import numpy as np

from racelab.simulation.track import Track, TrackStyle
from racelab.simulation.vehicle import VehicleParams
from racelab.track_studio.feasibility import FeasibilityLimits, FeasibilityReport, check_track
from racelab.track_studio.spec import TrackSpec, signed_area

FAMILIES = ("fourier", "blob", "fillet")


@dataclass
class StudioGenParams:
    family: str = "fillet"
    difficulty: float = 0.5            # 0 = gentle, 1 = tight and complex
    width: float = 0.14                # VERIFIED-USER class-mat road width (m)
    size: tuple[float, float] = (1.6, 1.1)   # centreline bounding box (m)
    clockwise: bool = False            # driving direction (fixed per track)
    random_style: bool = False
    max_tries: int = 400

    def __post_init__(self) -> None:
        if self.family not in FAMILIES:
            raise ValueError(f"family must be one of {FAMILIES}")
        if not 0.0 <= self.difficulty <= 1.0:
            raise ValueError("difficulty must be in [0, 1]")
        self.size = (float(self.size[0]), float(self.size[1]))


class GenerationError(RuntimeError):
    pass


def _fit_box(pts: np.ndarray, size: tuple[float, float]) -> np.ndarray:
    pts = pts - (pts.min(axis=0) + pts.max(axis=0)) / 2
    span = pts.max(axis=0) - pts.min(axis=0)
    return pts * (np.array(size) / np.maximum(span, 1e-9))


def _fourier(rng: np.random.Generator, p: StudioGenParams) -> np.ndarray:
    th = np.linspace(0, 2 * np.pi, 720, endpoint=False)
    harmonics = 3 + int(round(4 * p.difficulty))
    amp = 0.2 + 0.3 * p.difficulty
    r = np.ones_like(th)
    for k in range(2, harmonics + 1):
        r += rng.uniform(0, amp / k) * np.cos(k * th + rng.uniform(0, 2 * np.pi))
    if r.min() <= 0.2:
        return None
    pts = np.stack([r * np.cos(th), r * np.sin(th)], axis=1)
    return _fit_box(pts, p.size)[::12]          # 60 control points


def _blob(rng: np.random.Generator, p: StudioGenParams) -> np.ndarray:
    n = int(rng.integers(7, 9 + int(round(5 * p.difficulty))))
    jitter = 0.15 + 0.25 * p.difficulty
    th = (np.arange(n) + rng.uniform(-jitter, jitter, n)) * 2 * np.pi / n + rng.uniform(0, 2 * np.pi)
    r = 1.0 + rng.uniform(-0.08 - 0.3 * p.difficulty, 0.08 + 0.12 * p.difficulty, n)
    pts = np.stack([r * np.cos(th), r * np.sin(th)], axis=1)
    return _fit_box(pts, p.size)


def _fillet_polygon(corners: np.ndarray, radii: np.ndarray, step: float = 0.02) -> np.ndarray | None:
    """Polygon (CCW) with each corner replaced by a tangent circular arc."""
    n = len(corners)
    pieces = []
    tangent_pts = []
    for i in range(n):
        a, b, c = corners[i - 1], corners[i], corners[(i + 1) % n]
        u, v = (a - b), (c - b)
        lu, lv = np.linalg.norm(u), np.linalg.norm(v)
        u, v = u / lu, v / lv
        ang = math.acos(float(np.clip(np.dot(u, v), -1, 1)))       # interior angle
        if ang < 0.35 or ang > math.pi - 0.05:
            return None
        t = radii[i] / math.tan(ang / 2)                           # tangent length
        if t > 0.45 * min(lu, lv):
            t = 0.45 * min(lu, lv)
        r = t * math.tan(ang / 2)
        p_in, p_out = b + u * t, b + v * t
        bis = (u + v) / np.linalg.norm(u + v)
        centre = b + bis * (r / math.sin(ang / 2))
        a0 = math.atan2(*(p_in - centre)[::-1])
        a1 = math.atan2(*(p_out - centre)[::-1])
        cross = u[0] * v[1] - u[1] * v[0]
        da = (a1 - a0) % (2 * math.pi)
        if cross > 0:            # turn direction of the arc follows the polygon orientation
            da -= 2 * math.pi
        if abs(da) > math.pi:
            da = da - math.copysign(2 * math.pi, da)
        m = max(2, int(abs(da) * r / step))
        aa = a0 + da * np.linspace(0, 1, m)
        tangent_pts.append((p_in, p_out))
        pieces.append(np.stack([centre[0] + r * np.cos(aa), centre[1] + r * np.sin(aa)], axis=1))
    out = []
    for i in range(n):
        out.append(pieces[i])
        p_end, p_next = pieces[i][-1], pieces[(i + 1) % n][0]
        L = np.linalg.norm(p_next - p_end)
        m = max(1, int(L / step))
        out.append(p_end + (p_next - p_end) * np.linspace(0, 1, m, endpoint=False)[1:, None])
    return np.vstack(out)


def _fillet(rng: np.random.Generator, p: StudioGenParams) -> np.ndarray:
    n = int(rng.integers(4, 7 + int(round(3 * p.difficulty))))
    th = np.sort(rng.uniform(0, 2 * np.pi, n))
    gaps = np.diff(np.concatenate([th, th[:1] + 2 * np.pi]))
    if gaps.min() < 0.5:
        return None
    r = 1.0 + rng.uniform(-0.1 - 0.35 * p.difficulty, 0.2, n)
    corners = _fit_box(np.stack([r * np.cos(th), r * np.sin(th)], axis=1), p.size)
    rmin = 0.35 - 0.15 * p.difficulty
    radii = rng.uniform(rmin, rmin + 0.25, n)
    dense = _fillet_polygon(corners, radii)
    if dense is None:
        return None
    # control points every ~8 cm reproduce arcs and straights closely
    seg = np.hypot(*np.diff(np.vstack([dense, dense[:1]]), axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    q = np.arange(0, s[-1], 0.08)
    return np.stack([np.interp(q, s, np.append(dense[:, 0], dense[0, 0])),
                     np.interp(q, s, np.append(dense[:, 1], dense[0, 1]))], axis=1)


_BUILDERS = {"fourier": _fourier, "blob": _blob, "fillet": _fillet}


def _start_on_straight(spec: TrackSpec) -> TrackSpec:
    """Move control point 0 to the start of the longest low-curvature stretch."""
    tr = spec.to_track()
    k = np.abs(tr.curvature)
    win = max(1, int(0.3 / tr.ds))
    smooth = np.convolve(np.concatenate([k, k[:win]]), np.ones(win) / win, "valid")[: len(k)]
    s_best = tr.s[int(np.argmin(smooth))]
    cp = spec.control_points
    s_cp = np.array([tr.project(c)[0] for c in cp])
    i = int(np.argmin(np.minimum(np.abs(s_cp - s_best), tr.length - np.abs(s_cp - s_best))))
    return spec.with_start(i)


def generate_spec(seed: int, params: StudioGenParams | None = None, vehicle: VehicleParams | None = None,
                  limits: FeasibilityLimits | None = None) -> tuple[TrackSpec, FeasibilityReport]:
    p = params or StudioGenParams()
    lim = limits or FeasibilityLimits.from_vehicle(vehicle or VehicleParams())
    rng = np.random.default_rng([seed, FAMILIES.index(p.family)])
    style = TrackStyle.random(np.random.default_rng(seed + 7)) if p.random_style else TrackStyle()
    last_report = None
    for attempt in range(p.max_tries):
        cp = _BUILDERS[p.family](rng, p)
        if cp is None:
            continue
        if (signed_area(cp) > 0) == p.clockwise:      # enforce the driving direction
            cp = cp[::-1]
        try:
            spec = TrackSpec(cp, p.width, f"{p.family}_{seed}", style,
                             {"kind": "generated", "seed": seed, "attempt": attempt, **asdict(p)})
        except ValueError:
            continue
        report = check_track(spec.to_track(), lim)
        last_report = report
        if report.ok and not any(c.name in ("neighbour_clearance", "curvature_rate") for c in report.warnings):
            spec = _start_on_straight(spec)
            return spec, check_track(spec.to_track(), lim)
    msg = "" if last_report is None else "; ".join(c.message for c in last_report.errors[:2])
    raise GenerationError(f"no feasible {p.family} track for seed {seed} after {p.max_tries} tries ({msg})")


def generate_track(seed: int, params: StudioGenParams | None = None, vehicle: VehicleParams | None = None) -> Track:
    return generate_spec(seed, params, vehicle)[0].to_track()
