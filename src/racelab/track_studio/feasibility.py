"""Feasibility checks for a track (Track Studio, M5).

Every limit is derived from a :class:`VehicleParams` (or given explicitly) - nothing about
the car is hard-coded here. Turning limits are checked **per side** because the real
car's steering is asymmetric (HARDWARE_FACTS §5): a left turn is limited by the left
full-scale angle, a right turn by the right one. Curvature sign: + = left turn.

Severity: ``error`` = the car cannot drive it / the road overlaps itself;
``warn`` = drivable but risky (perception, servo rate, no start straight, size).
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field

import numpy as np

from racelab.simulation.track import Track
from racelab.simulation.vehicle import VehicleParams


@dataclass
class FeasibilityLimits:
    min_radius_left: float          # m, tightest left turn the car can make (no margin)
    min_radius_right: float
    car_width: float
    radius_margin: float = 1.3      # required radius = margin * car minimum radius
    min_width_factor: float = 3.0   # road at least 3 car widths wide
    width_warn_range: tuple[float, float] = (0.15, 0.45)   # outside: unlike the class mats
    clearance_factor: float = 1.6   # neighbouring stretches: centre distance / width (perception)
    max_extent: tuple[float, float] | None = None          # mat size (m), if known
    length_range: tuple[float, float] = (2.0, 30.0)
    max_kappa_rate: float | None = None                    # |d kappa / ds| (1/m^2) warn limit
    start_straight: float = 0.20    # m of near-straight road after the start line (warn)
    start_kappa: float = 1.0        # 1/m: "near straight"
    source: str = ""

    @classmethod
    def from_vehicle(cls, vp: VehicleParams, test_speed: float = 0.3, **kw) -> "FeasibilityLimits":
        """Turning radius R = L / tan(delta_max) per side (+ trim offset); the curvature-rate
        limit is what the servo slew rate allows at ``test_speed``:
        d delta/dt = L * dkappa/ds * v  <=  steer_rate_max."""
        off = vp.steer_offset_deg

        def radius(deg: float) -> float:
            d = math.radians(max(0.5, deg))
            return vp.wheelbase / math.tan(d)

        return cls(min_radius_left=radius(vp.steer_full_left_deg + off),
                   min_radius_right=radius(vp.steer_full_right_deg - off),
                   car_width=vp.width,
                   max_kappa_rate=vp.steer_rate_max / (vp.wheelbase * test_speed),
                   source=f"VehicleParams(left={vp.steer_full_left_deg}deg, right={vp.steer_full_right_deg}deg, "
                          f"offset={off}deg, L={vp.wheelbase}m)", **kw)


@dataclass
class Check:
    name: str
    ok: bool
    severity: str        # "error" | "warn"
    value: float | None
    limit: float | None
    message: str
    where: list[float] = field(default_factory=list)   # arc length(s) of the worst spot (m)

    def __post_init__(self) -> None:   # plain Python types (JSON-safe, no numpy scalars)
        self.ok = bool(self.ok)
        self.value = None if self.value is None else float(self.value)
        self.limit = None if self.limit is None else float(self.limit)
        self.where = [float(w) for w in self.where]


@dataclass
class FeasibilityReport:
    checks: list[Check]
    limits: dict

    @property
    def ok(self) -> bool:
        return all(c.ok for c in self.checks if c.severity == "error")

    @property
    def errors(self) -> list[Check]:
        return [c for c in self.checks if not c.ok and c.severity == "error"]

    @property
    def warnings(self) -> list[Check]:
        return [c for c in self.checks if not c.ok and c.severity == "warn"]

    def to_dict(self) -> dict:
        def clean(v):
            return None if v is None or (isinstance(v, float) and not math.isfinite(v)) else v
        return {"ok": self.ok, "n_errors": len(self.errors), "n_warnings": len(self.warnings),
                "checks": [{**asdict(c), "value": clean(c.value), "limit": clean(c.limit)} for c in self.checks],
                "limits": {k: clean(v) for k, v in self.limits.items()}}


def _smooth_circular(x: np.ndarray, n: int) -> np.ndarray:
    if n <= 1:
        return x
    k = np.ones(n) / n
    return np.convolve(np.concatenate([x[-n:], x, x[:n]]), k, "same")[n:-n]


def _clearance(track: Track) -> tuple[float, float]:
    """Min centreline distance between stretches > 3 widths apart along the track
    (and the arc length where it happens)."""
    step = max(1, int(0.01 / track.ds))
    c, sp = track.centre[::step], track.s[::step]
    d = np.sqrt(((c[:, None] - c[None]) ** 2).sum(-1))
    ds = np.abs(sp[:, None] - sp[None])
    ds = np.minimum(ds, track.length - ds)
    # "far along the track": beyond the distance at which a turn can bring the road back
    far = ds > max(3 * track.width, 0.25)
    if not far.any():
        return float("inf"), 0.0
    d = np.where(far, d, np.inf)
    i, _ = np.unravel_index(int(np.argmin(d)), d.shape)
    return float(d.min()), float(sp[i])


def check_track(track: Track, limits: FeasibilityLimits) -> FeasibilityReport:
    checks: list[Check] = []
    # curvature smoothed over ~2 cm: the sampled polyline adds noise, the car averages it
    win = max(1, int(round(0.02 / track.ds)))
    k = _smooth_circular(track.curvature, win)

    for side, sign, rmin in (("left", 1.0, limits.min_radius_left), ("right", -1.0, limits.min_radius_right)):
        ks = np.clip(sign * k, 0, None)
        i = int(np.argmax(ks))
        r = float("inf") if ks[i] <= 1e-9 else 1.0 / ks[i]
        need = limits.radius_margin * rmin
        checks.append(Check(
            f"turn_radius_{side}", r >= need, "error", r, need,
            f"tightest {side} turn R = {r:.3f} m; car needs >= {need:.3f} m "
            f"({limits.radius_margin} x {rmin:.3f} m)" if math.isfinite(r) else f"no {side} turns",
            [float(track.s[i])] if math.isfinite(r) else []))

    clr, s_clr = _clearance(track)
    checks.append(Check("road_overlap", clr >= track.width, "error", clr, track.width,
                        f"closest non-adjacent stretches {clr:.3f} m apart (centre to centre); the road "
                        f"overlaps itself below {track.width:.3f} m", [s_clr] if math.isfinite(clr) else []))
    need_clr = limits.clearance_factor * track.width
    checks.append(Check("neighbour_clearance", clr >= need_clr, "warn", clr, need_clr,
                        f"stretches closer than {need_clr:.3f} m can confuse perception "
                        f"(another road visible next to this one)", [s_clr] if math.isfinite(clr) else []))

    wmin = limits.min_width_factor * limits.car_width
    checks.append(Check("road_width_min", track.width >= wmin, "error", track.width, wmin,
                        f"road {track.width:.3f} m; at least {limits.min_width_factor} car widths ({wmin:.3f} m)"))
    lo, hi = limits.width_warn_range
    checks.append(Check("road_width_typical", lo <= track.width <= hi, "warn", track.width, None,
                        f"road {track.width:.3f} m; class mats are ~0.27 m (PROVISIONAL), checked range {lo}-{hi} m"))

    x0, y0, x1, y1 = track.bounds()
    ext = (x1 - x0, y1 - y0)
    if limits.max_extent is not None:
        mx, my = limits.max_extent
        fits = (ext[0] <= mx and ext[1] <= my) or (ext[0] <= my and ext[1] <= mx)
        checks.append(Check("fits_mat", fits, "error", max(ext), max(mx, my),
                            f"track footprint {ext[0]:.2f} x {ext[1]:.2f} m vs mat {mx:.2f} x {my:.2f} m"))

    lmin, lmax = limits.length_range
    checks.append(Check("length", lmin <= track.length <= lmax, "warn", track.length, None,
                        f"centreline length {track.length:.2f} m (checked range {lmin}-{lmax} m)"))

    if limits.max_kappa_rate is not None:
        dk = np.abs(np.diff(np.concatenate([k, k[:1]]))) / track.seg_len
        dk = _smooth_circular(dk, win)
        i = int(np.argmax(dk))
        checks.append(Check("curvature_rate", dk[i] <= limits.max_kappa_rate, "warn", float(dk[i]),
                            limits.max_kappa_rate,
                            f"curvature changes by up to {dk[i]:.0f} 1/m^2; the servo slew rate allows "
                            f"{limits.max_kappa_rate:.0f} at the test speed", [float(track.s[i])]))

    # forward-looking only: the circular smoothing window would mix in the curve that
    # ends at the start line
    n0 = max(win, int(limits.start_straight / track.ds))
    kmax0 = float(np.abs(k[win // 2:n0]).max())
    checks.append(Check("start_straight", kmax0 <= limits.start_kappa, "warn", kmax0, limits.start_kappa,
                        f"first {limits.start_straight:.2f} m after the start line: max curvature "
                        f"{kmax0:.2f} 1/m (a standing start is easier on a straight)", [0.0]))
    return FeasibilityReport(checks, asdict(limits))


def check(track: Track, vehicle: VehicleParams | None = None, **limit_kw) -> FeasibilityReport:
    """Convenience: limits from ``vehicle`` (sim defaults if None)."""
    return check_track(track, FeasibilityLimits.from_vehicle(vehicle or VehicleParams(), **limit_kw))
