"""Mid-range road lines traced in the camera image (D-044).

The camera sits a few centimetres above the mat, so the road between ~0.12 m and ~0.4 m
(model units) is squeezed into a few dozen image rows just below the horizon. In the
bird's-eye grid that band smears into one blob, and the row scan (x as a function of z)
drops rows where the road runs sideways, so a curve at medium range looks straight.

In the image itself the black edge lines stay sharp. This module follows each edge line
from where the near-range scan left it, step by step along the line (so a line that turns
sideways is still followed), at full image resolution, and turns the two traced lines into a
centre path in ground coordinates. Every stage checks itself and gives up rather than guess:

* a line must start next to the near-range boundary it continues, on the correct side;
* the walk stops at a gap, a junction (dark run suddenly much wider), the image border or
  close to the horizon, where lines converge;
* the centre path from the left line and the one from the right line must agree; the path
  ends where they stop agreeing (one line ran into another part of the track);
* a single line is trusted only over a short distance.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np


@dataclass
class TraceParams:
    seed_z: tuple[float, float] = (0.09187, 0.1531)    # near-range boundary points that seed a line
                                      # (the seam: the near-range fit is reliable up to here)
    seed_min_points: int = 3
    seed_search_px: int = 14          # find the dark line this far from the projected boundary
    dark_min: float = 18.0            # L units darker than the road (lower bound)
    dark_sd: float = 3.0              # ... or this many road sd, whichever is larger
    step_px: float = 3.0
    search_frac: float = 0.07         # half search width = this * (row - horizon), clipped
    search_px: tuple[int, int] = (2, 8)
    fan_deg: tuple[float, ...] = (0.0, 12.0, -12.0, 24.0, -24.0)
    max_miss: int = 2                 # steps without a dark pixel before the walk ends (solid)
    dash_max_miss: int = 14           # ... for the dashed centre line (gaps between dashes)
    dash_min_steps: int = 6           # the dashed line must be followed at least this far
    dash_max_area: int = 6000         # a "dash" blob larger than this is a solid line
    dash_seed_radius_px: int = 70     # look for the first dash this far around the seam
    back_px: float = 1.5              # a step may move down the image at most this much
    max_steps: int = 250
    junction_ratio: float = 2.5       # dark run this much wider than usual: another line joins
    stop_z_m: float = 0.8421            # stop where the line is this far (lines converge)
    tangent_win: int = 3              # points each side used for the ground tangent
    resample_m: float = 0.007656
    agree_frac: float = 0.35          # centre paths from two lines agree within this * width
    agree_grow: float = 0.2           # ... plus this * arc length (depth error grows with range)
    single_max_m: float = 0.2297        # one line only: trust it over this arc length
    min_line_m: float = 0.04593          # traced lines shorter than this are not used
    single_min_line_m: float = 0.09187   # a line used alone must be at least this long
    extend_max_m: float = 0.1225        # both traced: longer one may continue this far alone
    min_path_m: float = 0.06124          # shorter traced paths are ignored
    turn_deg: float = 45.0            # heading change along the path that counts as sharp
    max_turn_deg: float = 95.0        # the path is cut where it has turned this much (beyond,
                                      # depth near the horizon is too coarse to follow a hairpin)
    cont_m: float = 0.04593              # continuity: the first part of a traced line ...
    edge_cont_deg: float = 35.0       # ... keeps the direction of its near-range boundary
    dash_cont_deg: float = 60.0       # ... or of the near-range path (dashed line)
    offset_tol_frac: float = 0.5      # seam: traced line within this * width of its boundary
    edge_off_frac: tuple[float, float] = (0.2, 1.3)   # edge line to path, * width
    dash_off_frac: float = 0.7        # dashed line to path, * width
    max_seam_ahead_m: float = 0.09187    # a traced line may start at most this far beyond the seam


@dataclass
class TraceResult:
    path: np.ndarray                  # (N, 2) ground x, z beyond the seam
    turn: tuple[int, float] | None    # (side +1 right / -1 left, distance) or None
    lines_px: list = field(default_factory=list)    # traced image polylines (debug/overlay)
    used: str = ""                    # lines that agree, e.g. "left+dash"


def _unit(v):
    n = float(np.hypot(v[0], v[1]))
    return v / n if n > 1e-9 else v


def _rot(v, deg):
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


def _runs(vals: np.ndarray):
    """(start, end) index pairs of True runs."""
    if not vals.any():
        return []
    d = np.diff(np.concatenate([[0], vals.astype(np.int8), [0]]))
    return list(zip(np.nonzero(d == 1)[0], np.nonzero(d == -1)[0] - 1))


def walk_line(dark: np.ndarray, start, direction, v_horizon: float, v_stop: float,
              p: TraceParams, max_miss: int | None = None) -> np.ndarray:
    """Follow a dark line in a binary image from `start` (u, v) along `direction`.

    Returns the visited line centres (M, 2), the start included.
    """
    H, W = dark.shape
    q = np.asarray(start, float)
    d = _unit(np.asarray(direction, float))
    pts = [q.copy()]
    widths: list[float] = []
    miss = 0
    max_miss = p.max_miss if max_miss is None else max_miss
    for _ in range(p.max_steps):
        half = int(np.clip(round(p.search_frac * (q[1] - v_horizon)), *p.search_px))
        ss = np.arange(-half, half + 1)
        found = None
        for turn in p.fan_deg:
            dd = _rot(d, turn)
            probe = q + p.step_px * dd
            n = np.array([-dd[1], dd[0]])
            pu = np.round(probe[0] + ss * n[0]).astype(int)
            pv = np.round(probe[1] + ss * n[1]).astype(int)
            inb = (pu >= 0) & (pu < W) & (pv >= 0) & (pv < H)
            if not inb.any():
                continue
            vals = np.zeros(len(ss), bool)
            vals[inb] = dark[pv[inb], pu[inb]] > 0
            runs = _runs(vals)
            if not runs:
                continue
            a, b = min(runs, key=lambda r: abs((r[0] + r[1]) / 2 - half))
            centre = probe + ((a + b) / 2 - half) * n
            found = (centre, float(b - a + 1))
            break
        if found is None:
            miss += 1
            if miss > max_miss:
                break
            q = q + p.step_px * d                      # coast over a short gap
            continue
        centre, width = found
        if centre[1] - q[1] > p.back_px:               # heading back towards the car
            miss += 1
            if miss > max_miss:
                break
            q = q + p.step_px * d
            continue
        if len(widths) >= 4 and width > p.junction_ratio * max(2.0, float(np.median(widths))):
            break                                      # another line joins: stop before it
        miss = 0
        widths.append(width)
        step = centre - q
        if float(np.hypot(*step)) < 1e-6:
            break
        d = _unit(0.5 * d + 0.5 * _unit(step))
        q = centre
        if not (0 <= q[0] < W and 0 <= q[1] < H) or q[1] <= v_stop:
            break
        pts.append(q.copy())
    return np.asarray(pts)


def _tangents(xz: np.ndarray, win: int) -> np.ndarray:
    n = len(xz)
    t = np.zeros_like(xz)
    for i in range(n):
        a, b = max(0, i - win), min(n - 1, i + win)
        t[i] = _unit(xz[b] - xz[a]) if b > a else np.array([0.0, 1.0])
    return t


def _resample(xz: np.ndarray, step: float) -> np.ndarray:
    if len(xz) < 2:
        return xz
    seg = np.hypot(*np.diff(xz, axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    if s[-1] < step:
        return xz[[0, -1]]
    ss = np.arange(0.0, s[-1] + 1e-9, step)
    return np.stack([np.interp(ss, s, xz[:, 0]), np.interp(ss, s, xz[:, 1])], axis=1)


def _arc(xz: np.ndarray) -> float:
    return float(np.hypot(*np.diff(xz, axis=0).T).sum()) if len(xz) > 1 else 0.0


def _initial_dir(xz: np.ndarray, length: float):
    """Unit direction from the first point to the first point `length` along the line."""
    seg = np.hypot(*np.diff(xz, axis=0).T)
    s = np.cumsum(seg)
    k = int(np.searchsorted(s, length)) + 1
    if k >= len(xz):
        return None
    return _unit(xz[k] - xz[0])


def _angle(a, b) -> float:
    return float(np.degrees(np.arccos(np.clip(a @ b, -1.0, 1.0))))


def _cut_turn(xz: np.ndarray, ref, max_deg: float, win: int) -> np.ndarray:
    """Keep a polyline up to where its heading has turned more than max_deg from ref."""
    if len(xz) < 3:
        return xz
    t = _tangents(xz, win)
    rel = np.degrees(np.arctan2(ref[0] * t[:, 1] - ref[1] * t[:, 0], t @ ref))
    over = np.nonzero(np.abs(rel) > max_deg)[0]
    return xz[: int(over[0])] if len(over) else xz


def _seed(bnd: list, p: TraceParams):
    b = np.asarray([q for q in bnd if p.seed_z[0] <= q[1] <= p.seed_z[1]], float)
    if len(b) < p.seed_min_points:
        return None
    b = b[np.argsort(b[:, 1])]
    return b


def _find_line_near(dark: np.ndarray, uv, normal, half: int):
    """Nearest dark run to `uv` along `normal` (u, v); returns its centre or None."""
    H, W = dark.shape
    ss = np.arange(-half, half + 1)
    pu = np.round(uv[0] + ss * normal[0]).astype(int)
    pv = np.round(uv[1] + ss * normal[1]).astype(int)
    inb = (pu >= 0) & (pu < W) & (pv >= 0) & (pv < H)
    vals = np.zeros(len(ss), bool)
    vals[inb] = dark[pv[inb], pu[inb]] > 0
    runs = _runs(vals)
    if not runs:
        return None
    a, b = min(runs, key=lambda r: abs((r[0] + r[1]) / 2 - half))
    return np.asarray(uv, float) + ((a + b) / 2 - half) * np.asarray(normal, float)


def _nearest_dash(dark: np.ndarray, uv, radius: int, max_area: int):
    """Nearest dash-like blob (small, elongated, not touching the window) to uv.

    Returns (centroid (u, v), long axis pointing up the image) or None.
    """
    H, W = dark.shape
    u0, v0 = int(round(uv[0])), int(round(uv[1]))
    a, b = max(0, v0 - radius), min(H, v0 + radius + 1)
    c, d = max(0, u0 - radius), min(W, u0 + radius + 1)
    win = dark[a:b, c:d]
    if win.size == 0:
        return None
    n, lab, stats, cents = cv2.connectedComponentsWithStats(win, connectivity=8)
    best = None
    for k in range(1, n):
        x, y, w, h, area = stats[k]
        if area < 6 or area > max_area or x == 0 or y == 0 or x + w >= win.shape[1] or y + h >= win.shape[0]:
            continue                      # tiny, or touches the window: a long (solid) line
        yy, xx = np.nonzero(lab == k)
        cov = np.cov(np.stack([xx, yy]).astype(float))
        ev, vec = np.linalg.eigh(cov)
        if ev[1] < 2.0 * max(ev[0], 1e-6):
            continue                      # not elongated
        cu, cv_ = cents[k][0] + c, cents[k][1] + a
        dist = float(np.hypot(cu - uv[0], cv_ - uv[1]))
        if best is None or dist < best[0]:
            ax = vec[:, 1]
            best = (dist, np.array([cu, cv_]), ax if ax[1] < 0 else -ax)
    return None if best is None else (best[1], best[2])


def _centre_from_line(xz: np.ndarray, near_end: np.ndarray, p: TraceParams):
    """Path parallel to a traced line, at the line's offset from near_end (seam).

    The result starts at near_end and is sampled every resample_m along the road, so the
    paths from different lines can be compared sample by sample.
    """
    xz = _resample(xz, p.resample_m)
    if len(xz) < 3:
        return None, 0.0, "short"
    t = _tangents(xz, p.tangent_win)
    nrm = np.stack([t[:, 1], -t[:, 0]], axis=1)              # right-hand normal
    # the line point level with the seam (closest along-track), its offset and tangent
    s = (near_end - xz) @ t[0]
    i0 = int(np.argmin(np.abs(s))) if s.min() <= 0 <= s.max() else 0
    off = float((near_end - xz[i0]) @ nrm[i0])
    cen = (xz + nrm * off)[i0:]
    # an offset curve on the inside of a tight bend folds back (cusp): drop the points that
    # run backwards along the line, then resample, since offsetting changes the spacing
    tt = t[i0:]
    keep = [0]
    for i in range(1, len(cen)):
        if float((cen[i] - cen[keep[-1]]) @ tt[i]) > 0:
            keep.append(i)
    cen = _resample(cen[keep], p.resample_m)
    ahead = float((cen[0] - near_end) @ t[i0])
    if ahead > p.max_seam_ahead_m:
        return None, off, f"starts {ahead:.3f} m ahead"
    if ahead > p.resample_m:                                # bridge the seam gap
        k = int(ahead / p.resample_m)
        lead = near_end + (cen[0] - near_end) * (np.arange(k)[:, None] / k)
        cen = np.vstack([lead, cen])
    else:
        cen = cen + (near_end - cen[0])
    if len(cen) < 3:
        return None, off, "short"
    return cen, off, ""


def _vote(centres: dict, width: float, p: TraceParams):
    """Combine centre paths sample by sample; stop where no two of them agree."""
    names = list(centres)
    n_max = max(len(c) for c in centres.values())
    out, used = [], set()
    multi_end = None
    for k in range(n_max):
        tol = p.agree_frac * width + p.agree_grow * k * p.resample_m
        av = {nm: centres[nm][k] for nm in names if len(centres[nm]) > k}
        if len(av) >= 2:
            best = None
            keys = list(av)
            for i in range(len(keys)):
                for j in range(i + 1, len(keys)):
                    d = float(np.hypot(*(av[keys[i]] - av[keys[j]])))
                    if d <= tol and (best is None or d < best[0]):
                        best = (d, keys[i], keys[j])
            if best is None:
                break                                        # the lines disagree: stop here
            group = [nm for nm in keys if float(np.hypot(*(av[nm] - (av[best[1]] + av[best[2]]) / 2))) <= tol]
            used.update(group)
            out.append(np.mean([av[nm] for nm in group], axis=0))
            multi_end = k
        elif len(av) == 1:
            nm, q = next(iter(av.items()))
            if multi_end is not None:
                if (k - multi_end) * p.resample_m > p.extend_max_m or nm not in used:
                    break
                # keep the agreed path continuous: shift the lone line onto it
                out.append(q + (out[multi_end] - centres[nm][multi_end]))
            else:
                if k * p.resample_m > p.single_max_m:
                    break
                used.add(nm)
                out.append(q)
        else:
            break
    if len(out) < 3:
        return None, ""
    return np.asarray(out), "+".join(nm for nm in names if nm in used)


def trace_mid_range(image_bgr: np.ndarray, cam, road_L: float, road_sd: float,
                    lefts: list, rights: list, near_end: np.ndarray, near_heading: np.ndarray,
                    width: float, p: TraceParams | None = None,
                    why: dict | None = None) -> TraceResult | None:
    """Continue the road beyond the near-range scan by following the lines in the image.

    image_bgr: the full-resolution frame (only the band below the horizon is converted).
    road_L, road_sd: road colour model, CIELAB L (OpenCV 0-255 scale) mean and sd.
    lefts / rights: near-range boundary points (ground x, z) from the row scan.
    near_end: last near-range path point (x, z) - the path continues from here.
    near_heading: unit heading (x, z) of the near-range path at near_end.
    why: optional dict that receives the reason each line or the whole trace was dropped.
    """
    p = p or TraceParams()
    why = {} if why is None else why
    near_heading = _unit(np.asarray(near_heading, float))
    near_end = np.asarray(near_end, float)
    H, W = image_bgr.shape[:2]
    v_h = cam.horizon_row(H, W)
    _, v_stop = cam.ground_to_image(np.array([0.0]), np.array([p.stop_z_m]), W, H)
    v_stop = float(v_stop[0])
    if not np.isfinite(v_stop):
        why["all"] = "horizon"
        return None
    thr = max(p.dark_min, p.dark_sd * road_sd)
    v_top = int(max(0, np.floor(v_h)))
    _, v_bot = cam.ground_to_image(np.array([0.0]), np.array([p.seed_z[0]]), W, H)
    v_bot = int(min(H, np.ceil(float(v_bot[0])) + 2 * p.seed_search_px)) if np.isfinite(v_bot[0]) else H
    if v_bot <= v_top + 4:
        why["all"] = "band"
        return None
    dark = np.zeros((H, W), np.uint8)
    L = cv2.cvtColor(image_bgr[v_top:v_bot], cv2.COLOR_BGR2LAB)[..., 0]
    dark[v_top:v_bot] = L < (road_L - thr)

    def to_ground(uv):
        gx, gz = cam.image_to_ground(uv[:, 0], uv[:, 1], W, H)
        good = np.isfinite(gx) & np.isfinite(gz)
        if not good.all():                                   # stop at the first bad point
            k = int(np.argmin(good))
            gx, gz, uv = gx[:k], gz[:k], uv[:k]
        return np.stack([gx, gz], axis=1), uv

    centres, lines_px, lengths = {}, [], {}
    # --- edge lines, seeded by the near-range boundary points
    for side, bnd in (("left", lefts), ("right", rights)):
        b = _seed(bnd, p)
        if b is None:
            why[side] = "no seed"
            continue
        u, v = cam.ground_to_image(b[:, 0], b[:, 1], W, H)
        ok = np.isfinite(u) & np.isfinite(v)
        if ok.sum() < p.seed_min_points:
            why[side] = "seed projection"
            continue
        u, v = u[ok], v[ok]
        start_uv = np.array([u[-1], v[-1]])
        direction = _unit(np.array([u[-1] - u[0], v[-1] - v[0]]))
        if direction[1] >= 0:                   # must point up the image (away from the car)
            why[side] = "seed points down"
            continue
        normal = np.array([-direction[1], direction[0]])
        # the boundary is the road-side edge of the line: look outwards
        normal = normal * (np.sign(normal[0]) or 1.0) * (-1 if side == "left" else 1)
        c = _find_line_near(dark, start_uv + normal * 2, normal, p.seed_search_px)
        if c is None:
            why[side] = "no dark line at seed"
            continue
        uv = walk_line(dark, c, direction, v_h, v_stop, p)
        xz, uv = to_ground(uv)
        if len(xz) < 4:
            why[side] = f"walk {len(xz)}"
            continue
        gap = float(np.hypot(*(xz[0] - b[-1])))
        if gap > p.offset_tol_frac * width:
            why[side] = f"seam gap {gap:.3f}"
            continue
        seed_dir = _unit(b[-1] - b[0])
        d0 = _initial_dir(xz, p.cont_m)
        if d0 is None or _angle(d0, seed_dir) > p.edge_cont_deg:
            why[side] = "bends at the seam"          # not the line the boundary belongs to
            continue
        xz = _cut_turn(xz, seed_dir, p.max_turn_deg, p.tangent_win)
        uv = uv[: len(xz)]
        if len(xz) < 4:
            why[side] = "turns back at once"
            continue
        cen, off, err = _centre_from_line(xz, near_end, p)
        lo, hi = p.edge_off_frac[0] * width, p.edge_off_frac[1] * width
        signed = off if side == "left" else -off
        if err or not (lo <= signed <= hi):
            why[side] = err or f"offset {off:+.3f}"
            continue
        if _arc(xz) < p.min_line_m:
            why[side] = f"short line {_arc(xz):.3f}"
            continue
        centres[side] = cen
        lines_px.append((side, uv))
        lengths[side] = _arc(xz)
        why[side] = f"ok {_arc(xz):.2f} m"
    # --- dashed centre line, seeded where the near path ends (it follows the dashes)
    u, v = cam.ground_to_image(np.array([near_end[0], near_end[0] - 0.046 * near_heading[0]]),
                               np.array([near_end[1], near_end[1] - 0.046 * near_heading[1]]), W, H)
    if np.all(np.isfinite(u)) and np.all(np.isfinite(v)) and v[0] < v[1]:
        # the nearest dash to the seam; start along the dash itself (its long axis), not along
        # the near-range path, which is straight even where the road already bends
        found = _nearest_dash(dark, np.array([u[0], v[0]]), p.dash_seed_radius_px, p.dash_max_area)
        c = None
        if found is not None:
            c, direction = found
        if c is None:
            why["dash"] = "no dash at seam"
        else:
            uv = walk_line(dark, c, direction, v_h, v_stop, p, max_miss=p.dash_max_miss)
            xz, uv = to_ground(uv)
            d0 = _initial_dir(xz, p.cont_m) if len(xz) >= 2 else None
            if len(xz) < p.dash_min_steps:
                why["dash"] = f"walk {len(xz)}"
            elif d0 is None or _angle(d0, near_heading) > p.dash_cont_deg:
                why["dash"] = "bends at the seam"
            else:
                xz = _cut_turn(xz, near_heading, p.max_turn_deg, p.tangent_win)
                uv = uv[: len(xz)]
                cen, off, err = _centre_from_line(xz, near_end, p)
                if err or abs(off) > p.dash_off_frac * width:
                    why["dash"] = err or f"offset {off:+.3f}"
                elif _arc(xz) < p.min_line_m:
                    why["dash"] = f"short line {_arc(xz):.3f}"
                else:
                    centres["dash"] = cen
                    lines_px.append(("dash", uv))
                    lengths["dash"] = _arc(xz)
                    why["dash"] = f"ok {_arc(xz):.2f} m"
    else:
        why["dash"] = "seam projection"

    if not centres:
        why["all"] = "no line"
        return None
    path, used = _vote(centres, width, p)
    if path is None:
        why["all"] = "lines disagree"
        return None
    if "+" not in used and lengths.get(used, 0.0) < p.single_min_line_m:
        why["all"] = f"single short line {lengths.get(used, 0.0):.3f}"
        return None
    if _arc(path) < p.min_path_m:
        why["all"] = f"short {_arc(path):.3f}"
        return None
    if len(path) >= 5:                         # light smoothing (far points are noisy in z)
        k = np.ones(5) / 5
        sm = np.stack([np.convolve(path[:, 0], k, "same"), np.convolve(path[:, 1], k, "same")], 1)
        sm[:2], sm[-2:] = path[:2], path[-2:]
        path = sm
    # cut where the path has turned too far from its start (folds back / hairpin)
    t = _tangents(path, p.tangent_win)
    h0 = near_heading
    rel = np.degrees(np.arctan2(h0[0] * t[:, 1] - h0[1] * t[:, 0], t @ h0))
    over = np.nonzero(np.abs(rel) > p.max_turn_deg)[0]
    if len(over):
        path, t = path[: int(over[0])], t[: int(over[0])]
        if len(path) < 3 or _arc(path) < p.min_path_m:
            why["all"] = "folds back"
            return None
    turn = None                                # heading change relative to the car's axis
    for i in range(len(path)):
        dh = np.degrees(np.arctan2(-t[i, 0], t[i, 1]))
        if abs(dh) >= p.turn_deg:
            turn = (1 if dh < 0 else -1, float(np.hypot(*path[i])))
            break
    return TraceResult(path=path, turn=turn, lines_px=lines_px, used=used)
