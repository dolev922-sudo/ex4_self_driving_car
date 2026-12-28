"""Arc-selection ("tentacles") controller - PROPOSED, opt-in, under evaluation (D-054).

Every frame, roll out N constant-steering arcs of the calibrated vehicle model (asymmetric lock,
understeer at the planned speed) from the pose the car will have when the command acts, and test
each arc against the detector's BEV road region with the car's four body corners:

* a cell that is visible and not road (edge line, margin, the other leg of a hairpin beyond a
  line - the region is the seed-connected road) BLOCKS the arc;
* leaving the camera's view is UNKNOWN, not off-road: the arc ends there with partial credit.

Score = free distance (+ credit for an unknown end) + clearance from the road edges
- change from the previous command - offset from the dashed centre line (if seen).
Speed follows the chosen arc's free distance and curvature.

When no arc has enough free distance (the road left the view in a sharp turn), CONTINUE the last
turning arc at crawl speed (throttle >= ``cont_min_throttle``) until an arc with enough free
distance appears again; a commanded-yaw budget (not a timer) ends it in a latched LOST stop.

Only the BEV road grid from the classical detector is used (``LaneEstimate.road_grid``); never
simulator ground truth.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

from racelab.controllers.base import ControllerParams, ControlOutput, PathController
from racelab.core.types import Command


@dataclass
class ArcGains:
    n_arcs: int = 11
    l_max_m: float = 0.40            # roll-out length (rear axle arc length)
    l_step_m: float = 0.005
    d_follow_m: float = 0.08         # best effective free distance below this -> continuation
    d_release_m: float = 0.10        # continuation ends when an arc is this free again
    unknown_credit: float = 0.5      # fraction of the unseen rest of an arc credited
    w_clear: float = 1.0             # score per metre of mean clearance from the road edge
    w_prev: float = 0.03             # score per unit of steering change
    w_dash: float = 0.5              # score per metre of offset from the dashed centre line
    speed_k: float = 1.0             # v <= speed_k * (free distance - speed_margin)
    speed_margin_m: float = 0.04
    crawl_mps: float = 0.06
    cont_min_throttle: float = 0.0   # real car: 0.5 (stall at 0.46 at lock, run 10)
    yaw_budget_deg: float = 200.0    # continuation ends (latched LOST) after this commanded yaw
    wall_min_area_m2: float = 6e-4   # smaller non-road blobs (dashes) are not walls
    near_blind_m: float = 0.04       # camera z beyond the BEV start where "not visible" means unknown


class ArcController(PathController):
    name = "arc"
    complexity = 2

    def __init__(self, params: ControllerParams | None = None, gains: ArcGains | None = None) -> None:
        self.g = gains or ArcGains()
        super().__init__(params)

    def _reset_impl(self) -> None:
        self.arc_state = "FOLLOW"
        self._cont_s = 0.0
        self._cont_yaw = 0.0
        self._cont_t = None
        self._good_t = -1e9
        self.last_scores: list[tuple[float, float, float, bool]] = []   # (steering, d_eff, d, unknown)

    def _steer(self, x, z, v, t):                      # not used (arc selection replaces it)
        return 0.0, 0.0, None

    # ------------------------------------------------------------------ roll-out
    def _arcs(self, v: float) -> tuple[np.ndarray, np.ndarray]:
        m = self.p.model
        s = np.linspace(-1.0, 1.0, self.g.n_arcs)
        kap = np.array([math.tan(m.delta_for(float(si), v)) / m.wheelbase_m for si in s])
        return s, kap

    def evaluate(self, road_grid, t_cap: float, t: float, v: float, centre_line=None):
        """Per arc: steering, curvature, effective free distance, seen free distance, unknown end,
        clearance. Public for tests and replay diagnostics."""
        p, g, m = self.p, self.g, self.p.model
        mask, valid, x0, z0, cell = road_grid[:5]
        nz, nx = mask.shape
        mask = self._without_small_walls(mask, valid, cell)
        dt = cv2.distanceTransform((mask > 0).astype(np.uint8), cv2.DIST_L2, 3) * cell
        s_arr, kap = self._arcs(v)
        L = np.arange(g.l_step_m, g.l_max_m + 1e-9, g.l_step_m)
        dx, dz, dyaw = self._predict_motion(t_cap, t + p.actuator_latency_s) if p.compensate_latency else (0, 0, 0)
        c0, s0 = math.cos(dyaw), math.sin(dyaw)
        vp = getattr(self, "vehicle_footprint", (0.0316, 0.0656, 0.012))
        half, length, rear = vp[0] / 2, vp[1], vp[2]
        front = length - rear
        out = []
        for si, k in zip(s_arr, kap):
            phi = k * L
            if abs(k) < 1e-6:
                ax, az = np.zeros_like(L), L.copy()
            else:
                ax, az = (1 - np.cos(phi)) / k, np.sin(phi) / k
            hx, hz = np.sin(phi), np.cos(phi)              # heading (x right, z forward)
            nxr, nzr = np.cos(phi), -np.sin(phi)            # right normal
            corners = []
            for lon in (front, -rear):
                for lat in (-half, half):
                    corners.append((ax + lon * hx + lat * nxr, az + lon * hz + lat * nzr))
            corners.append((ax, az))
            stat = np.zeros(L.size, np.int8)                # 0 free, 1 blocked, 2 unknown
            clear = np.full(L.size, np.nan)
            for ci, (qx, qz) in enumerate(corners):
                # predicted rear-axle frame -> capture frame -> camera frame
                px = c0 * qx + s0 * qz + dx
                pz = -s0 * qx + c0 * qz + dz - m.camera_ahead_m
                j = np.round((px - x0) / cell).astype(int)
                i = np.round((pz - z0) / cell).astype(int)
                inside = (i >= 0) & (i < nz) & (j >= 0) & (j < nx)
                vis = np.zeros(L.size, bool)
                vis[inside] = valid[i[inside], j[inside]]
                road = np.zeros(L.size, bool)
                road[inside] = mask[i[inside], j[inside]] > 0
                blocked = vis & ~road
                stat = np.where(blocked, 1, stat)
                if ci == len(corners) - 1:
                    # only the arc centre leaving the view beyond the near blind wedge is UNKNOWN
                    unknown = ~vis & (pz > z0 + g.near_blind_m)
                    stat = np.where((stat == 0) & unknown, 2, stat)
                    cl = np.full(L.size, np.nan)
                    cl[inside & vis] = dt[i[inside & vis], j[inside & vis]]
                    clear = cl
            hit = np.flatnonzero(stat == 1)
            unk = np.flatnonzero(stat == 2)
            first_hit = hit[0] if hit.size else L.size
            first_unk = unk[0] if unk.size else L.size
            end = min(first_hit, first_unk)
            d = float(L[end - 1]) if end > 0 else 0.0
            ended_unknown = first_unk < first_hit
            d_eff = d + (g.unknown_credit * (g.l_max_m - d) if ended_unknown else 0.0)
            seen = clear[:end]
            cl_mean = float(np.nanmean(seen)) if np.isfinite(seen).any() else 0.0
            dash = 0.0
            if centre_line is not None:
                zc = 0.09 + m.camera_ahead_m                # centre_line x is given at camera z 0.09
                xa = float(np.interp(zc, az, ax)) if az[-1] > zc else float(ax[-1])
                dash = abs(xa - float(centre_line[0]))
            out.append((float(si), float(k), d_eff, d, ended_unknown, cl_mean, dash))
        return out

    def _without_small_walls(self, mask, valid, cell):
        """Visible non-road blobs smaller than ``wall_min_area_m2`` (dashes of the centre line,
        specks) are not walls; edge lines and what lies beyond them form large components."""
        wall = (valid & (mask == 0)).astype(np.uint8)
        n, lab, stats, _ = cv2.connectedComponentsWithStats(wall, connectivity=8)
        if n <= 1:
            return mask
        small = stats[:, cv2.CC_STAT_AREA] * cell * cell < self.g.wall_min_area_m2
        small[0] = False
        out = mask.copy()
        out[small[lab]] = 1
        return out

    # ------------------------------------------------------------------ main
    def step(self, x_cam, z_cam, confidence, t, frame_age_s=None, turn_hint=None, road_width=None,
             centre_line=None, road_grid=None) -> ControlOutput:
        p, g, m = self.p, self.g, self.p.model
        age = p.video_latency_s if frame_age_s is None else frame_age_s
        t_cap = t - age
        if self.arc_state == "LOST":
            return self._out(Command(self._last.steering, 0.0), t, "lost")
        if road_grid is None or confidence <= 0.0:
            res = []
        else:
            v_plan = max(g.crawl_mps, self._v_at_time(t))
            res = self.evaluate(road_grid, t_cap, t, v_plan, centre_line)
        self.last_scores = [(r[0], r[2], r[3], r[4]) for r in res]
        best = None
        if res:
            def score(r):
                return (r[2] + g.w_clear * r[5] - g.w_prev * abs(r[0] - self._last.steering)
                        - g.w_dash * r[6])
            best = max(res, key=score)
        good = best is not None and best[2] >= g.d_follow_m
        if self.arc_state == "TURN":
            if best is not None and best[2] >= g.d_release_m:
                self.arc_state = "FOLLOW"
            else:
                return self._continue(t)
        if good:
            self._good_t = t
        elif t - self._good_t <= p.hold_s:
            # one bad frame (noise, blur): keep the last command briefly, as Pure Pursuit's hold
            return self._out(self._last, t, "hold")
        if not good:
            if abs(self._last.steering) >= 0.3:
                self.arc_state, self._cont_s, self._cont_yaw, self._cont_t = "TURN", self._last.steering, 0.0, t
                return self._continue(t)
            self.arc_state = "LOST"
            return self._out(Command(self._last.steering, 0.0), t, "lost")
        si, k, d_eff, d, unk, _, _ = best
        v = min(p.v_cap_mps, max(g.crawl_mps, g.speed_k * (d_eff - g.speed_margin_m)),
                math.sqrt(p.a_lat_max / max(abs(k), 1e-6)))
        v = self._smooth_speed(max(g.crawl_mps, v), t)
        out = self._shape(Command(si, m.throttle_for(v, si)), t)
        self._record(t, out)
        return ControlOutput(out, None, None, k, v, "ok")

    def _continue(self, t: float) -> ControlOutput:
        p, g, m = self.p, self.g, self.p.model
        thr = max(g.cont_min_throttle, m.throttle_for(g.crawl_mps, self._cont_s))
        if self._cont_t is not None:
            v = m.speed_for(thr, self._cont_s)
            k = math.tan(m.delta_for(self._cont_s, v)) / m.wheelbase_m
            self._cont_yaw += v * k * max(0.0, t - self._cont_t)
        self._cont_t = t
        if abs(math.degrees(self._cont_yaw)) > g.yaw_budget_deg:
            self.arc_state = "LOST"
            return self._out(Command(self._last.steering, 0.0), t, "lost")
        return self._out(Command(self._cont_s, thr), t, "turn")

    def _out(self, cmd: Command, t: float, status: str) -> ControlOutput:
        out = self._shape(cmd, t)
        self._record(t, out)
        return ControlOutput(out, None, None, 0.0, 0.0, status)
