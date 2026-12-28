"""Classical, colour-agnostic road / centreline detector in bird's-eye view (D-006).

Why bird's-eye view: the lens is only ~32 mm above the floor, so the bottom image row
is a few cm in front of the car and only ~12 cm wide; road edges appear only in a thin
band near the horizon. On a metric ground grid the road has a constant width and the
painted markings a small constant width, so every threshold below is in metres.

Pipeline (per frame):
1. Inverse perspective mapping (IPM) of the frame onto a ground grid (x right, z fwd).
2. Self-supervised road appearance: a seed patch just ahead of the car is assumed to be
   road. A robust Lab Gaussian is fitted (markings trimmed), EMA-updated only while the
   seed agrees with the current model (protects against leaving the road).
3. Road mask = Mahalanobis distance < threshold; open/close; markings inside the road
   (lateral gaps narrower than ``marking_max_m`` between two road runs, or holes fully
   enclosed by road) count as road (D-010: lane = whole road width).
4. Row scan from near to far along z: the road run around the previous centre gives the
   left/right boundary; if one is missing, centre = other boundary ± width/2, where the
   road width (m) is learned online from rows with both boundaries.
5. Weighted quadratic fit x(z), temporal smoothing, confidence.

No fixed colours: only geometry + self-learned appearance.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np

from racelab.perception.camera import CameraModel
from racelab.perception.line_trace import TraceParams, trace_mid_range


@dataclass
class DetectorParams:
    work_width: int = 960               # image resolution used for the IPM lookup
    cell_m: float = 0.004976             # ground grid resolution (x0.65 scale fix 2026-12-21, KI-36)
    x_half_m: float = 0.3981
    z_min_m: float = 0.03981
    z_max_m: float = 0.5971
    seed_z: tuple[float, float] = (0.0444, 0.09033)
    seed_x_half_m: float = 0.0245
    blur_ksize: int = 5
    maha_threshold: float = 20.0        # squared Mahalanobis distance (3 dof)
    cov_reg: float = 6.0                # Lab units² added to the covariance diagonal
    model_alpha: float = 0.10
    seed_agree_min: float = 0.5
    seed_inlier_update: bool = False    # mats where lines/floor enter the seed patch (office mat,
                                        # KI-41): update only from pixels that already match
    seed_clean_min: float = 0.9         # ... when the seed agreement is below this
    split_line_max_m: float = 0.03062      # thin line inside the road that may be bridged (width-checked)
    marking_max_m: float = 0.0          # row-gap bridging (0 = off: it also bridges solid edge lines)
    close_m: float = 0.0                # morphological close (0 = off, same reason)
    dash_bridge_m: float = 0.0          # join dashed lines along the travel direction (0 = off)
    seed_component_auto_frames: int = 0
    # mid-range lines traced in the full-resolution image (D-044): the edge lines and the
    # dashed centre line are followed beyond the near-range scan, so a curve at medium range
    # bends the path and gives a turn cue (kind "line") instead of looking straight
    # KI-50 (opt-in): keep edge lines as walls on mats whose margin has the road colour.
    # Cells clearly darker than the learned road (relative to its own brightness and spread, no
    # fixed colour) are not road within ``line_wall_max_z_m``; enclosed non-road pieces longer than
    # ``fill_max_len_m`` that start in that range are lines, not dashes, and are not filled.
    line_walls: bool = False
    line_dark_k: float = 3.0            # darker than road L mean by k * road L std ...
    line_dark_min_dl: float = 12.0      # ... and by at least this many L units (OpenCV 0-255)
    line_wall_max_z_m: float = 0.35     # beyond this the BEV smears lines radially
    fill_max_len_m: float = 0.05        # dash length 0.03 m on the mats seen so far
    region_max_z_m: float = 0.0         # > 0: no road beyond this distance (smeared lines leak)
    line_trace: bool = False
    trace_turn_deg: float = 45.0
    trace_single_max_m: float = 0.2297
    trace_agree_frac: float = 0.35    # >0: dashed centre line seen this often -> seed_component (sim: worse, D-043)
    # ordered centre path by marching along the middle of the road region (R1-P5, finding E):
    # follows bends past 90 deg, which a path x(z) cannot describe
    centre_march: bool = False
    march_step_m: float = 0.012
    march_max_turn_deg: float = 45.0     # per step
    march_len_m: float = 0.40
    march_min_half_frac: float = 0.30    # stop where the corridor is narrower than this x half width
    march_max_half_frac: float = 1.6     # ... or wider (the region leaked past a faint line)
    march_conf_len_m: float = 0.15
    march_start_z_m: float = 0.12        # continue the edge-fitted path from here (if it reaches)       # march confidence = path length / this (capped at 1)
    seed_component: bool = False        # keep only road cells connected to the patch in front of
                                        # the car: solid lines / kerbs act as walls (KI-41)
    search_m: float = 0.03981              # re-acquire window around the previous centre
    max_misses: int = 6
    road_width_init_m: float | None = 0.14     # generic prior (SI); a mat's own width comes from
                                               # auto width or --road-width, never hard-coded
    width_tol: float = 0.45             # accept rows whose width is within ±45 % of prior
    # plausible road widths (pink mat 0.113-0.124 m measured; class mat open, KI-46); None = unbounded
    road_width_range_m: tuple[float, float] | None = (0.08, 0.30)
    # auto width (any road): learn the width from the first frames after reset, with no prior,
    # then track it within (0.7w, 1.5w). Inconsistent measurements -> fall back to the above.
    auto_width: bool = False
    # sharp-turn cue: a row whose road run reaches >= open_k * width beyond the expected edge on
    # one side (while the other side stays within open_other_k * width) "opens" to that side
    open_k: float = 1.5
    # dashed centre line (D-041): dark blobs enclosed by road near the road centre are dashes;
    # their cells join the centre points with this weight (0 = off). Only dashes within
    # dash_centre_tol * width of the road-centre estimate count, so a lane divider at the edge
    # of the tracked road is not mistaken for the centre.
    dash_weight: float = 3.0
    dash_min_cells: int = 3
    dash_min_px: int = 6                # image pixels (work resolution)
    dash_max_px: int = 4000
    dash_dark_min: float = 25.0         # Lab L below the road colour
    dash_max_len_m: float = 0.1225
    dash_centre_tol: float = 0.3
    dash_min_count: int = 2
    dash_memory_frames: int = 15        # keep the dashed-line offset this many frames
    dash_polarity: str = "dark"         # "dark" (black dashes) or "any" (also bright dashes)
    # dash chain (D-042): link dashes from the nearest one outward (gap <= dash_chain_gap_m,
    # heading change <= dash_chain_bend_deg per link). Where the chain heading passes
    # dash_turn_deg the road turns sharply: a turn cue (side, distance), and with
    # dash_chain_path the centre path follows the chain beyond the first dash.
    dash_chain_gap_m: float = 0.1072
    dash_chain_bend_deg: float = 60.0
    dash_chain_min: int = 3
    dash_turn_deg: float = 60.0
    dash_chain_path: bool = True
    dash_chain_extend_m: float = 0.1225   # continue the path past the last dash along its heading
    dash_confirm_frames: int = 3        # consecutive frames with dashes before they are used
    dash_max_offset: float = 0.2        # |dashed line - edge centre| <= this * width
    # stand-alone dash tracker (D-046, perception/dash_tracker.py): when its chain has at least
    # dash_track_min dashes and agrees with the road estimate (or there is none), its path is
    # the centre path and its turn is a cue of kind "chain"
    dash_track: bool = False
    dash_track_min: int = 3
    dash_track_agree: float = 0.6       # |dash path - road path| at z 0.12 <= this * width
    # dash tracker chaining (DashParams); defaults = the old behaviour
    dash_link_dir_weight: float = 0.5   # trust the dash positions over one dash's slant (0.85)
    dash_similar_len: float = 0.0       # linked dashes within this length factor (1.8); 0 = off
    dash_max_bend_deg: float = 50.0
    dash_split: bool = False            # split merged dash blobs (DashParams.split_thresholds)
    dash_near_close_px: int = 0         # find dashes right in front of the car (DashParams.near_close_px)
    dash_path_memory: bool = False      # chain start follows the previous path (DashParams.path_memory)
    dash_trust_frames: int = 0          # > 0: a chain tracked this many frames in a row is used even if
                                        # the road region disagrees (it leaks where the margin or the
                                        # infield has the road colour); needs dash_path_memory
    dash_short_chain: int = 0           # > 0: a chain tracked for dash_trust_frames may have only this
                                        # many dashes (U-turns) instead of dash_track_min
    dash_short_conf: float = 0.4        # confidence of such a short chain
    # > 0: for this many frames after the dash path was used, a frame without it is reported as "no
    # lane" instead of falling back to the road region: in a U-turn the dashes leave the view for a
    # moment and the region leaks over the edge line onto a margin of the same colour. The
    # controller then finishes the turn on its memory.
    dash_hold_frames: int = 0
    dash_side_colour: float = 0.0       # drop marks on a surface border (DashParams.side_colour_max)
    dash_side_light: float = 0.0        # ... by brightness, for a white mat (DashParams.side_light_min)
    dash_min_contrast: float = 0.0      # > 0: DashParams.min_contrast (link_contrast 0.4 of it): on a white mat faint
                                        # pencil lines beside the dashes were chained (standing car, 2026-12-24)
    dash_min_width_m: float = 0.0       # DashParams.min_width_m
    dash_back_fill: bool = False        # add dashes nearer than the chain's first (DashParams.back_fill)
    dash_path_memory_m: float = 0.0     # > 0: remember the shape of the dash path and move it with the
    dash_memory_tol_m: float = 0.0      # > 0: a chain found again must start this close to the remembered path
                                        # car, up to this distance driven without seeing it (path_memory.py)
    dash_path_yaw_gain: float = 1.0     # PathMemoryParams.yaw_gain
    dash_motion_edges: bool = False     # PathMemoryParams.edge_aware (speed measured right on a plain mat)
    dash_exit_keep: bool = False        # an unconfirmed chain cannot clear that side (DashParams.exit_keep)
    dash_surface_rel: float = 0.0       # drop marks on another ground (DashParams.surface_rel)
    dash_exit_frames: int = 0           # no new chain on the other side (DashParams.exit_side_frames)
    dash_min_aspect: float = 2.0        # a dash is elongated ...
    dash_max_angle_deg: float = 35.0    # ... along the road direction
    open_other_k: float = 0.35
    open_min_rows: int = 4
    auto_width_frames: int = 20         # frames with a good measurement (both edges, >= 5 rows)
    auto_width_max_frames: int = 90     # give up (fallback) after this many frames
    auto_width_max_spread: float = 0.15  # (q75 - q25) / median of the per-frame widths
    auto_width_limits_m: tuple[float, float] = (0.015, 0.40)
    min_points: int = 8
    track_gain: float = 0.6
    min_valid_conf: float = 0.25        # below -> estimate flagged invalid (orange in overlay)
    max_step_m: float = 0.01194          # centre jump between adjacent rows -> another road: stop
    outlier_m: float = 0.0199             # robust fit: residual beyond this is rejected
    ridge_quadratic: float = 0.5        # penalty on the (normalized) quadratic term


@dataclass
class LaneEstimate:
    valid: bool
    confidence: float
    center_xz: np.ndarray        # (N,2) ground (x, z) metres, near -> far
    center_px: np.ndarray        # (N,2) same points in ORIGINAL image pixels
    left_px: np.ndarray          # observed boundary points, original pixels
    right_px: np.ndarray
    road_width_m: float | None
    seed_ok: bool
    debug: dict = field(default_factory=dict)
    # sharp-turn cue (D-040): (+1 right / -1 left, ground z in metres where the road starts to
    # open to that side - one edge line ends while the other continues), or None
    turn_hint: tuple[int, float] | None = None
    # dashed centre line near the car (D-046, dash tracker): (x at z 0.09 m, heading deg + right,
    # dashes in the chain), or None
    centre_line: tuple[float, float, int] | None = None
    # remembered dash path (N,2) from the car onwards, moved with the car (path_memory.py). It is no
    # observation: ``valid`` stays False while the line itself is out of view
    memory_xz: np.ndarray | None = None
    travel_m: float | None = None        # distance driven so far, measured from the floor
    turned_rad: float | None = None      # heading change so far (+ = right), measured from the floor

    def controller_extra(self) -> dict:
        """Optional controller inputs, only those that exist (nothing when the memory is off)."""
        return {k: v for k, v in (("memory_xz", self.memory_xz), ("travel_m", self.travel_m),
                                 ("turned_rad", self.turned_rad)) if v is not None}
    # BEV road region for controllers that read it directly (arc controller, D-054):
    # (mask uint8 rows=z cols=x, valid bool same shape, x0, z0, cell) in camera ground metres
    road_grid: tuple | None = None


class ClassicalLaneDetector:
    def __init__(self, camera: CameraModel, params: DetectorParams | None = None) -> None:
        self.cam = camera
        self.p = params or DetectorParams()
        p = self.p
        self.xs = np.arange(-p.x_half_m, p.x_half_m + 1e-9, p.cell_m)
        self.zs = np.arange(p.z_min_m, p.z_max_m + 1e-9, p.cell_m)
        self._maps_for: tuple[int, int] | None = None
        self._mu: np.ndarray | None = None
        self._cov: np.ndarray | None = None
        self._turn_hint: tuple[int, float] | None = None
        self._dtrack = None
        if p.dash_track:
            from racelab.perception.dash_tracker import DashParams, DashTracker
            self._dtrack = DashTracker(camera, DashParams(link_dir_weight=p.dash_link_dir_weight,
                                                          similar_len_factor=p.dash_similar_len,
                                                          max_bend_deg=p.dash_max_bend_deg,
                                                          split_thresholds=(1.25, 1.5, 2.0, 2.5, 3.0, 4.0)
                                                          if p.dash_split else (),
                                                          near_close_px=p.dash_near_close_px,
                                                          path_memory=p.dash_path_memory,
                                                          min_chain_tracked=p.dash_short_chain,
                                                          exit_side_frames=p.dash_exit_frames,
                                                          exit_keep=p.dash_exit_keep,
                                                          surface_rel=p.dash_surface_rel,
                                                          memory_tol_m=p.dash_memory_tol_m,
                                                          side_colour_max=p.dash_side_colour,
                                                          side_light_min=p.dash_side_light,
                                                          back_fill=p.dash_back_fill,
                                                          min_width_m=p.dash_min_width_m,
                                                          **({"min_contrast": p.dash_min_contrast,
                                                              "link_contrast": 0.4 * p.dash_min_contrast}
                                                             if p.dash_min_contrast > 0 else {})))
        self._last_chain: list = []
        self._pmem = None
        if self.p.dash_path_memory_m > 0:
            from racelab.perception.path_memory import PathMemory, PathMemoryParams
            self._pmem = PathMemory(self.cam, PathMemoryParams(
                max_blind_m=self.p.dash_path_memory_m, yaw_gain=self.p.dash_path_yaw_gain, edge_aware=self.p.dash_motion_edges))
        self._dash_off: float | None = None
        self._dash_gap = 10 ** 6            # frames since the dash path was last used
        self._dash_t = 0
        self._dash_hits = 0
        self._dash_frames = 0
        self._dashes_used: list = []
        self._width = p.road_width_init_m
        self._range = p.road_width_range_m
        self._calib: list[float] | None = None
        self._calib_frames = 0
        self.width_calibration: dict | None = None   # result, for the UI / telemetry
        if p.auto_width:
            self._width, self._range, self._calib = None, None, []
        self._track: np.ndarray | None = None
        self._track_conf = 0.0

    def reset(self) -> None:
        self.__init__(self.cam, self.p)

    # ------------------------------------------------------------------ geometry
    def _build_maps(self, w: int, h: int) -> None:
        X, Z = np.meshgrid(self.xs, self.zs)            # rows = z (near first)
        u, v = self.cam.ground_to_image(X, Z, w, h)
        self._map_u = u.astype(np.float32)
        self._map_v = v.astype(np.float32)
        self._valid = (u >= 0) & (u <= w - 1) & (v >= 0) & (v <= h - 1)
        self._maps_for = (w, h)

    # ------------------------------------------------------------------ appearance
    @staticmethod
    def _robust(px: np.ndarray) -> np.ndarray:
        med = np.median(px, axis=0)
        mad = np.median(np.abs(px - med), axis=0) * 1.4826 + 1.0
        keep = np.all(np.abs(px - med) < 2.5 * mad, axis=1)
        return px[keep] if keep.sum() >= 20 else px

    @staticmethod
    def _maha(px: np.ndarray, mu: np.ndarray, cov: np.ndarray) -> np.ndarray:
        d = px - mu
        return np.einsum("ij,jk,ik->i", d, np.linalg.inv(cov), d)

    def _update_model(self, seed_px: np.ndarray) -> bool:
        p = self.p
        if len(seed_px) < 20:
            return False
        px = self._robust(seed_px)
        mu = px.mean(axis=0)
        cov = np.cov(px.T) + np.eye(3) * p.cov_reg
        if self._mu is None:
            self._mu, self._cov = mu, cov
            return True
        inl = self._maha(seed_px, self._mu, self._cov) < p.maha_threshold
        agree = float(inl.mean())
        if agree < p.seed_agree_min:
            return False
        if p.seed_inlier_update and agree < p.seed_clean_min and inl.sum() >= 20:
            # update from the pixels that look like the road already: a line or the floor
            # entering the seed patch must not widen the model (real run 2026-12-21: a black
            # edge line in the patch blew the L variance up 9x and the floor became "road")
            px = inl_px = seed_px[inl]
            mu = inl_px.mean(axis=0)
            cov = np.cov(inl_px.T) + np.eye(3) * p.cov_reg
        a = p.model_alpha
        self._mu = (1 - a) * self._mu + a * mu
        self._cov = (1 - a) * self._cov + a * cov
        return True

    # ------------------------------------------------------------------ detect
    def detect(self, image_bgr: np.ndarray) -> LaneEstimate:
        self._last_chain = []
        if self._pmem is not None:
            self._pmem.advance(image_bgr)
            if self._dtrack is not None:
                P = self._pmem.ahead()
                self._dtrack.memory = None if P is None else (P, self._pmem.blind_m)
        est = self._detect(image_bgr)
        if self._pmem is not None:
            p_first = self._pmem.p.first_frames
            ch, seen = est.debug.get("dash_track") if est.debug else None, None
            need = 2 if self._pmem.path is not None else p_first
            if ch and ch[1] and self._dtrack.tracked >= need and len(self._last_chain) >= 2:
                seen = np.array([(c.x, c.z) for c in self._last_chain])
            est.memory_xz = self._pmem.finish(seen)
            est.travel_m = self._pmem.travel_m
            est.turned_rad = self._pmem.turned_rad
        m = est.debug.get("mask") if est.debug else None
        if m is not None and getattr(self, "_valid", None) is not None and m.shape == self._valid.shape:
            dark = getattr(self, "_dark", None)
            est.road_grid = (m, self._valid, float(self.xs[0]), float(self.zs[0]), float(self.p.cell_m),
                             dark if dark is not None and dark.shape == m.shape else None)
        return est

    def _detect(self, image_bgr: np.ndarray) -> LaneEstimate:
        p = self.p
        H0, W0 = image_bgr.shape[:2]
        W = p.work_width
        H = int(round(H0 * W / W0))
        scale = W0 / W
        small = cv2.resize(image_bgr, (W, H), interpolation=cv2.INTER_AREA)
        small_raw = small
        if p.blur_ksize > 1:
            small = cv2.GaussianBlur(small, (p.blur_ksize, p.blur_ksize), 0)
        if self._maps_for != (W, H):
            self._build_maps(W, H)
        bev = cv2.remap(small, self._map_u, self._map_v, cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_CONSTANT)
        lab = cv2.cvtColor(bev, cv2.COLOR_BGR2LAB).astype(np.float32)
        valid = self._valid

        zi0, zi1 = np.searchsorted(self.zs, p.seed_z)
        xi0, xi1 = np.searchsorted(self.xs, [-p.seed_x_half_m, p.seed_x_half_m])
        seed_valid = valid[zi0:zi1, xi0:xi1]
        seed_px = lab[zi0:zi1, xi0:xi1][seed_valid]
        seed_ok = self._update_model(seed_px)
        nn_bev = self._road_probability_bev(small_raw)        # None for the classical detector
        if self._mu is None and nn_bev is None:
            return self._empty(seed_ok, scale, W0, H0)

        colour = None
        if self._mu is not None:
            d2 = np.full(valid.shape, np.inf, np.float32)
            d2[valid] = self._maha(lab[valid], self._mu, self._cov)
            colour = (d2 < p.maha_threshold).astype(np.uint8)
        mask = colour if nn_bev is None else self._fuse_masks(colour, seed_ok, nn_bev)
        self._dark = None
        if self._mu is not None:
            # line cells for the lane memory (D-055): clearly darker than the learned road,
            # relative to its own brightness and spread (no fixed colour)
            sl_ = float(np.sqrt(max(self._cov[0, 0], 1e-6)))
            thr_ = float(self._mu[0]) - max(p.line_dark_k * sl_, p.line_dark_min_dl)
            self._dark = (valid & (lab[..., 0] < thr_)).astype(np.uint8)
        if p.line_walls and self._mu is not None and mask is not None:
            sl = float(np.sqrt(max(self._cov[0, 0], 1e-6)))
            thr = float(self._mu[0]) - max(p.line_dark_k * sl, p.line_dark_min_dl)
            near = (self.zs <= p.line_wall_max_z_m)[:, None]
            mask = mask.copy()
            mask[valid & near & (lab[..., 0] < thr)] = 0
        if nn_bev is not None:
            seed_ok = True       # the colour seed is only a helper when a network is used
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        kc = int(round(p.close_m / p.cell_m))
        if kc >= 2:
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((kc | 1, kc | 1), np.uint8))
        mask = _fill_row_gaps(mask, int(round(p.marking_max_m / p.cell_m)))
        kb = int(round(p.dash_bridge_m / p.cell_m))
        if kb >= 2:
            # dashed centre line -> continuous line: close the non-road cells along z only, so
            # every row of a lane is bounded on both sides (real office mat, 2026-12-21)
            dark = ((mask == 0) & valid).astype(np.uint8)
            dark = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((kb | 1, 1), np.uint8))
            mask = (mask & (1 - dark)).astype(np.uint8)
        holes = mask.copy()
        if p.line_walls:
            mask = _fill_enclosed(mask, valid, max_len=int(round(p.fill_max_len_m / p.cell_m)),
                                  near_rows=int(np.searchsorted(self.zs, p.line_wall_max_z_m)))
        else:
            mask = _fill_enclosed(mask, valid)
        mask &= valid.astype(np.uint8)
        if p.region_max_z_m > 0:
            mask[self.zs > p.region_max_z_m, :] = 0
        dashes = self._find_dashes_image(small_raw) if (p.dash_weight > 0 and self._mu is not None) else []
        if p.seed_component or (p.seed_component_auto_frames > 0
                                and self._dash_frames >= p.seed_component_auto_frames):
            # only road reachable from the car without crossing a line (D-043): on a mat with
            # a dashed centre line the whole road is one region, and a pink margin or another
            # part of the track beyond an edge line is not
            mask = _seed_component(mask, zi0, zi1, xi0, xi1)
        seed_frac = float(mask[zi0:zi1, xi0:xi1][seed_valid].mean()) if seed_valid.any() else 0.0

        pts, lefts, rights, wts, both, rows_seen = self._scan(mask, valid)
        n_rows = len(self.zs)
        conf_rows = min(1.0, len(pts) / (0.5 * n_rows))
        conf_bnd = (both + 0.5 * sum(1 for w in wts if w == 0.5)) / max(1, len(pts))
        conf = conf_rows * (0.4 + 0.6 * conf_bnd) * min(1.0, seed_frac / 0.8) * (1.0 if seed_ok else 0.5)

        fitted = None
        z_far = None
        n_dash = 0
        if dashes and len(pts) >= 3:
            # keep the dashes that lie near the road centre found from the edges
            pa = np.asarray(pts)
            ref = np.polyfit(pa[:, 1], pa[:, 0], 1 if len(pts) < 6 else 2, w=np.asarray(wts))
            tol = p.dash_centre_tol * (self._width or 0.1)
            dref = np.polyder(ref)
            near = [d for d in dashes if abs(d[0] - np.polyval(ref, d[1])) < tol
                    and _along_road(d[2], float(np.polyval(dref, d[1])), p.dash_min_aspect,
                                    p.dash_max_angle_deg)]
            self._dashes_used = near if len(near) >= p.dash_min_count else []
            if len(near) >= p.dash_min_count:
                n_dash = len(near)
                # the dashed line need not be midway between the edge lines: measure its offset
                # from the edge-based centre and move the centre points onto it (remembered
                # for frames that miss the dashes)
                off = float(np.median([cx - np.polyval(ref, cz) for cx, cz, _ in near]))
                off = float(np.clip(off, -p.dash_max_offset * (self._width or 0.1),
                                    p.dash_max_offset * (self._width or 0.1)))
                self._dash_hits += 1
                self._dash_frames += 1
                if self._dash_hits >= p.dash_confirm_frames:
                    self._dash_off = off if self._dash_off is None else 0.6 * self._dash_off + 0.4 * off
                    self._dash_t = 0
                else:
                    n_dash = 0
            else:
                self._dash_hits = 0
        else:
            self._dash_hits = 0
        chain = self._dash_chain(dashes, self._dashes_used) if n_dash else []
        trace = None
        trace_why: dict = {}
        chain_turn = _chain_turn(chain, p.dash_turn_deg) if len(chain) >= p.dash_chain_min else None
        if chain_turn is not None:
            th = self._turn_hint
            if th is None or th[0] != chain_turn[0] or chain_turn[1] < th[1]:
                self._turn_hint = chain_turn
        if self._dash_off is not None:
            if n_dash == 0:
                self._dash_t += 1
                if self._dash_t > p.dash_memory_frames:
                    self._dash_off = None
            if self._dash_off is not None:
                pts = [(x_ + self._dash_off, z_) for x_, z_ in pts]
                if n_dash:
                    for cx, cz, cells in self._dashes_used:
                        for x_, z_ in cells:
                            pts.append((x_, z_))
                            wts.append(p.dash_weight / max(1, len(cells)) * 4)
        if len(pts) >= p.min_points:
            res = robust_quadratic_fit(np.asarray(pts), np.asarray(wts), p.ridge_quadratic,
                                       p.outlier_m)
            if res is not None:
                coef_fn, z_far = res
                fitted = coef_fn(self.zs)
        center_x = self._smooth(fitted, conf)
        if center_x is None and self._dtrack is not None:
            # no road fit: the dashed line alone can still give the path
            dres0 = self._dtrack.update(image_bgr)
            self._dres_pre = dres0
            if self._chain_usable(dres0):
                center_x = np.interp(self.zs, dres0.path[:, 1], dres0.path[:, 0]) \
                    if np.all(np.diff(dres0.path[:, 1]) > 0) else np.full(self.zs.shape, dres0.path[1, 0])
        march = None
        self._march_leak = False
        if p.centre_march:
            st_, near_ = None, None
            pa_ = np.asarray(pts) if len(pts) else np.zeros((0, 2))
            if len(pa_):
                z1 = p.march_start_z_m
                sel = pa_[(pa_[:, 1] >= z1 - 0.06) & (pa_[:, 1] <= z1 + 0.01)]
                if len(sel) >= 5 and np.ptp(sel[:, 1]) > 0.02:
                    # raw row-scan centres close to the car (before the global quadratic fit,
                    # which is already wrong at turn entries)
                    b, a0 = np.polyfit(sel[:, 1], sel[:, 0], 1)
                    st_ = (float(b * z1 + a0), float(z1), float(np.arctan(b)))
                    zn = self.zs[(self.zs >= sel[:, 1].min()) & (self.zs < z1)][::3]
                    near_ = np.stack([b * zn + a0, zn], 1)
            march = self._march_centre(mask, st_, near_ if st_ is not None else None)
            if march is None and st_ is not None:
                march = self._march_centre(mask)
        if march is not None:
            # a path that keeps a road-wide corridor is evidence in its own right; the row-count
            # confidence above is low in every sharp turn (few BEV rows contain road)
            m_len = float(np.sum(np.hypot(*np.diff(march, axis=0).T)))
            conf = max(conf, min(1.0, m_len / p.march_conf_len_m) * (1.0 if seed_ok else 0.5))
        if center_x is None and march is not None and conf >= p.min_valid_conf:
            center_x = np.full(self.zs.shape, float(march[0, 0]))   # placeholder: the march is the path
            fitted = center_x
        if center_x is None:
            return self._empty(seed_ok, scale, W0, H0, conf=self._track_conf,
                               debug={"mask": mask, "bev": bev, "seed_frac": seed_frac, "n_points": len(pts)})
        z_end = z_far if z_far is not None else self.p.z_min_m + 0.3 * (self.p.z_max_m - self.p.z_min_m)
        keep = self.zs <= z_end
        cxz = np.stack([center_x[keep], self.zs[keep]], axis=1)
        if p.line_trace and fitted is not None and conf >= p.min_valid_conf and self._mu is not None:
            tp = TraceParams(turn_deg=p.trace_turn_deg, single_max_m=p.trace_single_max_m,
                             agree_frac=p.trace_agree_frac)
            near = cxz[cxz[:, 1] <= tp.seed_z[1]]
            if len(near) >= 6:
                h = near[-1] - near[-6]
                if float(np.hypot(*h)) > 1e-6:
                    trace = trace_mid_range(image_bgr, self.cam, float(self._mu[0]),
                                            float(np.sqrt(self._cov[0, 0])), lefts, rights,
                                            near[-1], h, self._width or 0.07, tp, trace_why)
            if trace is not None:
                cxz = np.vstack([near, trace.path[1:]])
                if trace.turn is not None:
                    th = self._turn_hint
                    lt = (trace.turn[0], trace.turn[1], "line")
                    if th is None or th[0] != lt[0] or lt[1] < th[1]:
                        self._turn_hint = lt
        if trace is None and p.dash_chain_path and chain_turn is not None:
            # sharp turn ahead: the fitted path (x as a polynomial of z) cannot bend sideways;
            # follow the chain of dash centres beyond the first dash instead
            cz0 = chain[0][1]
            near_part = cxz[cxz[:, 1] < cz0]
            pts_c = np.array([[c[0], c[1]] for c in chain])
            seg = [near_part] if len(near_part) else []
            prev = near_part[-1] if len(near_part) else pts_c[0]
            if p.dash_chain_extend_m > 0:
                h = np.radians(chain[-1][2])
                pts_c = np.vstack([pts_c, pts_c[-1] + p.dash_chain_extend_m * np.array([np.sin(h), np.cos(h)])])
            for q in pts_c:
                n_ = max(1, int(np.hypot(*(q - prev)) / p.cell_m))
                seg.append(prev + (q - prev) * (np.arange(1, n_ + 1)[:, None] / n_))
                prev = q
            cxz = np.concatenate(seg, axis=0)
        dres, dash_used = None, False
        if self._dtrack is not None:
            dres = getattr(self, "_dres_pre", None) or self._dtrack.update(image_bgr)
            self._dres_pre = None
            self._last_chain = list(dres.chain)
            if self._chain_usable(dres):
                w = self._width or 0.07
                road_ok = fitted is not None and conf >= p.min_valid_conf
                agree = True
                if road_ok and len(cxz):
                    xr = float(np.interp(0.12, cxz[:, 1], cxz[:, 0]))
                    xd = float(np.interp(0.12, dres.path[:, 1], dres.path[:, 0])) \
                        if np.all(np.diff(dres.path[:, 1]) > 0) else float(dres.path[1, 0])
                    agree = abs(xr - xd) <= p.dash_track_agree * w
                    if p.dash_trust_frames > 0 and self._dtrack.tracked >= p.dash_trust_frames:
                        agree = True
                if agree:
                    dash_used = True
                    pts_d, seg, prev = dres.path, [], dres.path[0]
                    seg.append(prev[None])
                    for q in pts_d[1:]:
                        n_ = max(1, int(np.hypot(*(q - prev)) / p.cell_m))
                        seg.append(prev + (q - prev) * (np.arange(1, n_ + 1)[:, None] / n_))
                        prev = q
                    cxz = np.concatenate(seg, axis=0)
                    if dres.turn is not None:
                        dt_ = (dres.turn[0], dres.turn[1], "chain") if dres.arc is None else \
                            (dres.turn[0], dres.turn[1], "chain", dres.arc[1], dres.arc[2])
                        th = self._turn_hint
                        if th is None or th[0] != dt_[0] or dt_[1] < th[1]:
                            self._turn_hint = dt_
                    conf = max(conf, dres.confidence)
                    if len(dres.chain) < p.dash_track_min:
                        conf = max(conf, p.dash_short_conf)
        if march is not None:
            cxz = march
        self._dash_gap = 0 if dash_used else self._dash_gap + 1
        if not dash_used and self._dash_gap <= p.dash_hold_frames:
            fitted, conf = None, 0.0
            self._track_conf = 0.0
        u, v = self.cam.ground_to_image(cxz[:, 0], cxz[:, 1], W0, H0)
        c_px = np.stack([u, v], axis=1)

        def to_px(lst):
            if not lst:
                return np.zeros((0, 2))
            b = np.asarray(lst)
            uu, vv = self.cam.ground_to_image(b[:, 0], b[:, 1], W0, H0)
            return np.stack([uu, vv], axis=1)

        conf_out = conf if (fitted is not None or dash_used) else self._track_conf
        return LaneEstimate(
            valid=(fitted is not None or dash_used) and conf >= p.min_valid_conf, confidence=float(conf_out),
            center_xz=cxz, center_px=c_px, left_px=to_px(lefts), right_px=to_px(rights),
            road_width_m=self._width, seed_ok=seed_ok,
            debug={"mask": mask, "bev": bev, "seed_frac": seed_frac, "n_points": len(pts),
                   "both_rows": both, "rows_seen": rows_seen, "dashes": n_dash,
                   "chain": len(chain), "chain_turn": chain_turn,
                   "trace": None if trace is None else (trace.used, trace.turn),
                   "trace_why": trace_why,
                   "trace_px": [] if trace is None else trace.lines_px,
                   "dash_track": None if dres is None else (len(dres.chain), dash_used, dres.turn)},
            turn_hint=self._turn_hint, centre_line=self._centre_line(dres))

    def _chain_usable(self, dres) -> bool:
        """Enough dashes for a path; a chain tracked over frames may be shorter (dash_short_chain)."""
        p = self.p
        if dres.path is None:
            return False
        if len(dres.chain) >= p.dash_track_min:
            return True
        return (p.dash_short_chain > 0 and p.dash_trust_frames > 0
                and self._dtrack.tracked >= p.dash_trust_frames
                and len(dres.chain) >= p.dash_short_chain)

    def _march_centre(self, mask: np.ndarray, start: tuple[float, float, float] | None = None,
                      near: np.ndarray | None = None) -> np.ndarray | None:
        """Ordered centre path (x, z) along the ridge of the road region's distance transform.

        From the middle of the seed patch, step ``march_step_m`` at a time towards the point of
        the road region farthest from its edges, within +-``march_max_turn_deg`` of the current
        heading (small turns preferred). Stops where the corridor gets too narrow (road ends, view
        edge) or after ``march_len_m``. None if shorter than 3 steps."""
        p = self.p
        dt = cv2.distanceTransform(mask.astype(np.uint8), cv2.DIST_L2, 3)
        nz, nx = dt.shape
        x0, z0 = float(self.xs[0]), float(self.zs[0])
        c = p.cell_m
        half = 0.5 * (self._width or p.road_width_init_m)
        stop_dt = p.march_min_half_frac * half / c
        leak_dt = p.march_max_half_frac * half / c

        def dt_at(x, z):
            j, i = (x - x0) / c, (z - z0) / c
            if not (0 <= i < nz - 1 and 0 <= j < nx - 1):
                return -1.0
            i0, j0 = int(i), int(j)
            a, b = i - i0, j - j0
            return float((1 - a) * ((1 - b) * dt[i0, j0] + b * dt[i0, j0 + 1])
                         + a * ((1 - b) * dt[i0 + 1, j0] + b * dt[i0 + 1, j0 + 1]))

        if start is not None:
            # from the edge-fitted path (accurate near the car, where a centre dash touching the
            # view edge splits the region into two lanes)
            x, z, th = start
            if dt_at(x, z) < stop_dt:
                return None
            pts = [(float(q[0]), float(q[1])) for q in (near if near is not None else [])] + [(x, z)]
        else:
            zi0, zi1 = np.searchsorted(self.zs, p.seed_z)
            xi0, xi1 = np.searchsorted(self.xs, [-p.seed_x_half_m * 2, p.seed_x_half_m * 2])
            zi = (zi0 + zi1) // 2
            row = dt[zi, xi0:xi1]
            if row.size == 0 or row.max() < stop_dt:
                return None
            x, z = float(self.xs[xi0 + int(np.argmax(row))]), float(self.zs[zi])
            th = 0.0                               # heading from +z towards +x
            pts = [(x, z)]
        r = p.march_step_m
        phis = np.radians(np.arange(-p.march_max_turn_deg, p.march_max_turn_deg + 1e-9, 5.0))
        n = int(p.march_len_m / r)
        for _ in range(n):
            best, bphi = -1.0, 0.0
            for ph in phis:
                a = th + ph
                v = dt_at(x + r * np.sin(a), z + r * np.cos(a)) - 0.004 * abs(np.degrees(ph))
                if v > best:
                    best, bphi = v, ph
            if best > leak_dt:
                self._march_leak = True            # the region leaked: no trustworthy path here
                break
            if best < stop_dt:
                break
            th += bphi
            x, z = x + r * np.sin(th), z + r * np.cos(th)
            if z < 0.0:
                break
            pts.append((x, z))
        if len(pts) < 4:
            return None
        a = np.asarray(pts)
        if len(a) >= 5:                             # light smoothing (ragged mask edges)
            k = np.array([1, 2, 3, 2, 1], float) / 9
            sm = np.stack([np.convolve(np.pad(a[:, i], 2, mode="edge"), k, "valid") for i in (0, 1)], 1)
            sm[0] = a[0]
            a = sm
        seg = [a[:1]]
        for q0, q1 in zip(a[:-1], a[1:]):
            k = max(1, int(np.hypot(*(q1 - q0)) / c))
            seg.append(q0 + (q1 - q0) * (np.arange(1, k + 1)[:, None] / k))
        return np.concatenate(seg, axis=0)

    def _centre_line(self, dres) -> tuple[float, float, int] | None:
        if dres is None or dres.path is None or len(dres.chain) < 2:
            return None
        f = dres.chain[0]
        if f.z > 0.21:
            return None
        k = (f.z - 0.09) / max(f.az, 0.3)
        return (float(f.x - f.ax * k), float(np.degrees(np.arctan2(f.ax, f.az))), len(dres.chain))

    # hooks for the neural / hybrid detector (M6, perception/neural.py)
    def _road_probability_bev(self, small_bgr: np.ndarray) -> np.ndarray | None:
        return None

    def _fuse_masks(self, colour_mask, seed_ok: bool, nn_bev: np.ndarray) -> np.ndarray:
        return colour_mask

    def _empty(self, seed_ok, scale, W0, H0, conf=0.0, debug=None) -> LaneEstimate:
        z = np.zeros((0, 2))
        d = {"n_points": 0, "both_rows": 0}
        d.update(debug or {})
        dres, self._dres_pre = getattr(self, "_dres_pre", None), None
        return LaneEstimate(False, float(conf), z, z, z, z, self._width, seed_ok, d,
                            centre_line=self._centre_line(dres))

    def _scan(self, mask: np.ndarray, valid: np.ndarray):
        p = self.p
        nz, nx = mask.shape
        xs, zs = self.xs, self.zs
        x_prev = int(np.searchsorted(xs, 0.0))
        search = max(1, int(round(p.search_m / p.cell_m)))
        pts, lefts, rights, wts = [], [], [], []
        both, misses, rows_seen = 0, 0, 0
        widths: list[float] = []
        opens: list[tuple[float, int]] = []
        started = False
        last_zi = 0
        last_l: tuple[float, int] | None = None
        last_r: tuple[float, int] | None = None
        for zi in range(nz):
            row = mask[zi].astype(bool)
            vrow = valid[zi]
            if not vrow.any():
                continue
            rows_seen += 1
            if not row[x_prev]:
                lo = max(0, x_prev - search)
                cand = np.flatnonzero(row[lo:x_prev + search + 1])
                if cand.size == 0:
                    if started:
                        misses += 1
                        if misses > p.max_misses:
                            break
                    continue
                x_prev = int(lo + cand[np.argmin(np.abs(lo + cand - x_prev))])
            started = True
            misses = 0
            li, ri = _run_bounds(row, x_prev)
            li, ri = self._merge_split_road(row, vrow, li, ri)
            if self._width is not None:
                c_prev = xs[x_prev]
                exr = xs[ri] - (c_prev + self._width / 2)
                exl = (c_prev - self._width / 2) - xs[li]
                if exr > p.open_k * self._width and exl < p.open_other_k * self._width:
                    opens.append((zs[zi], 1))
                elif exl > p.open_k * self._width and exr < p.open_other_k * self._width:
                    opens.append((zs[zi], -1))
            # a boundary is real only if the cell beyond it is inside the camera view
            has_l = li > 0 and vrow[li - 1]
            has_r = ri < nx - 1 and vrow[ri + 1]
            xl, xr = xs[li], xs[ri]
            wdt = xr - xl
            if has_l and has_r:
                if self._width is not None and abs(wdt - self._width) > p.width_tol * self._width:
                    # implausible width: junction / merged area / partial occlusion.
                    if wdt > self._width:
                        # keep the side closer to the previous centre
                        c_prev = xs[x_prev]
                        if abs(xl - (c_prev - self._width / 2)) < abs(xr - (c_prev + self._width / 2)):
                            has_r = False
                        else:
                            has_l = False
                    else:
                        x_prev = int(np.clip((li + ri) // 2, 0, nx - 1))
                        continue
            # continuity: a boundary that moved sideways too far since it was last seen
            # belongs to something else (junction, adjacent road) -> ignore it
            tol = lambda last: p.max_step_m * max(1, zi - last[1]) + p.cell_m  # noqa: E731
            if has_l and last_l is not None and abs(xl - last_l[0]) > tol(last_l):
                has_l = False
            if has_r and last_r is not None and abs(xr - last_r[0]) > tol(last_r):
                has_r = False
            if not has_l and not has_r and (li > 0 or ri < nx - 1) and pts:
                misses += 1
                if misses > p.max_misses:
                    break
                continue
            if has_l:
                lefts.append((xl, zs[zi]))
                last_l = (xl, zi)
            if has_r:
                rights.append((xr, zs[zi]))
                last_r = (xr, zi)
            if has_l and has_r:
                c, w = (xl + xr) / 2, 1.0
                both += 1
                widths.append(wdt)
            elif has_l and self._width is not None:
                c, w = xl + self._width / 2, 0.5
            elif has_r and self._width is not None:
                c, w = xr - self._width / 2, 0.5
            else:
                # no boundary visible in this row (near rows: the view is narrower than
                # the road) -> no centre information; just keep following the road run
                x_prev = int(np.clip((li + ri) // 2, 0, nx - 1))
                continue
            pts.append((c, zs[zi]))
            wts.append(w)
            last_zi = zi
            x_prev = int(np.clip(np.searchsorted(xs, c), 0, nx - 1))
            if not row[x_prev]:
                x_prev = int(np.clip((li + ri) // 2, 0, nx - 1))
        if len(widths) >= 5:
            wm = float(np.median(widths))
            self._width = wm if self._width is None else 0.9 * self._width + 0.1 * wm
            if self._range is not None:
                # known road width: the tracker must not drift onto one lane or a merged area
                self._width = float(np.clip(self._width, *self._range))
        if self._calib is not None:
            self._calibrate_width(float(np.median(widths)) if len(widths) >= 5 else None)
        self._turn_hint = None
        for side in (1, -1):
            zz = [z for z, s in opens if s == side]
            if len(zz) >= p.open_min_rows and len(zz) > 2 * (len(opens) - len(zz)):
                self._turn_hint = (side, float(min(zz)))
        return pts, lefts, rights, wts, both, rows_seen

    def _find_dashes_image(self, small_bgr: np.ndarray) -> list:
        """Dark blobs surrounded by road colour in the camera image (far dashes survive here,
        unlike in the bird's-eye grid), projected to the ground: (x, z, [(x, z) points])."""
        p = self.p
        H, W = small_bgr.shape[:2]
        v0 = int(np.ceil(self.cam.horizon_row(H, W))) + 2
        if v0 >= H - 2:
            return []
        lab = cv2.cvtColor(small_bgr[v0:], cv2.COLOR_BGR2LAB)
        L = lab[..., 0]
        sd = float(np.sqrt(self._cov[0, 0]))
        thr = self._mu[0] - max(p.dash_dark_min, 4.0 * sd)
        dark = (L < thr)
        if p.dash_polarity == "any":
            dark |= L > self._mu[0] + max(p.dash_dark_min, 4.0 * sd)
        dark = dark.astype(np.uint8)
        n, lab_i, stats, _ = cv2.connectedComponentsWithStats(dark, connectivity=8)
        if n <= 1:
            return []
        icov = np.linalg.inv(self._cov)
        hh = L.shape[0]
        out = []
        for i in range(1, n):
            x, y, w, h, a = stats[i]
            if (a < p.dash_min_px or a > p.dash_max_px or x == 0 or y == 0 or x + w >= W
                    or y + h >= hh):
                continue
            sl = (slice(max(0, y - 2), y + h + 2), slice(max(0, x - 2), x + w + 2))
            blob = lab_i[sl] == i
            ring = cv2.dilate(blob.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool) & ~blob
            rp = lab[sl][ring].astype(np.float32) - self._mu
            if rp.size == 0 or (np.einsum("ij,jk,ik->i", rp, icov, rp) < p.maha_threshold).mean() < 0.7:
                continue          # not surrounded by road: an edge line meeting the floor, etc.
            yy, xx = np.nonzero(blob)
            gx, gz = self.cam.image_to_ground(xx + sl[1].start + 0.5, yy + sl[0].start + v0 + 0.5, W, H)
            ok = np.isfinite(gx) & np.isfinite(gz) & (gz > 0)
            if ok.sum() < 3:
                continue
            gx, gz = gx[ok], gz[ok]
            if max(np.ptp(gx), np.ptp(gz)) > p.dash_max_len_m or gz.mean() > p.z_max_m:
                continue          # too long for a dash (a solid line) or beyond the grid
            step = max(1, len(gx) // 12)
            out.append((float(gx.mean()), float(gz.mean()), list(zip(gx[::step], gz[::step]))))
        return out

    def _dash_chain(self, dashes: list, seeds: list) -> list:
        """Chain of dash centres from the nearest confirmed (near-centre) dash outward."""
        p = self.p
        if not seeds:
            return []
        start = min(seeds, key=lambda d: d[1])
        chain = [start]
        rest = [d for d in dashes if d is not start and not (d[0] == start[0] and d[1] == start[1])]
        heading = _dash_axis_heading(start[2], 0.0)
        while rest:
            cx, cz = chain[-1][0], chain[-1][1]
            best, best_d = None, None
            for d in rest:
                dx, dz = d[0] - cx, d[1] - cz
                dist = float(np.hypot(dx, dz))
                if dist < 1e-4 or dist > p.dash_chain_gap_m:
                    continue
                h = float(np.degrees(np.arctan2(dx, dz)))
                if abs(_ang_diff(h, heading)) > p.dash_chain_bend_deg:
                    continue
                if best_d is None or dist < best_d:
                    best, best_d, best_h = d, dist, h
            if best is None:
                break
            chain.append(best)
            heading = best_h
            rest = [d for d in rest if d is not best]
        return [(c[0], c[1]) + ((float(np.degrees(np.arctan2(c[0] - chain[i - 1][0], c[1] - chain[i - 1][1])))
                                 if i else _dash_axis_heading(c[2], 0.0)),) for i, c in enumerate(chain)]

    def _find_dashes(self, holes: np.ndarray, road: np.ndarray, valid: np.ndarray) -> list:
        """Dark blobs enclosed by road (before hole filling): (x, z, [(x, z) cells])."""
        p = self.p
        dark = ((holes == 0) & valid).astype(np.uint8)
        n, lab, stats, cent = cv2.connectedComponentsWithStats(dark, connectivity=8)
        if n <= 1:
            return []
        nz, nx = dark.shape
        max_len = p.dash_max_len_m / p.cell_m
        ring = cv2.dilate(dark, np.ones((3, 3), np.uint8))
        out = []
        for i in range(1, n):
            x, y, w, h, a = stats[i]
            if a < p.dash_min_cells or max(w, h) > max_len or x == 0 or y == 0 or x + w >= nx or y + h >= nz:
                continue
            sl = (slice(max(0, y - 1), y + h + 1), slice(max(0, x - 1), x + w + 1))
            blob = lab[sl] == i
            edge = (ring[sl] > 0) & ~blob
            if edge.sum() == 0 or road[sl][edge].mean() < 0.8 or not valid[sl][edge].all():
                continue          # not surrounded by road (an edge line, the floor, a corner)
            zz, xx = np.nonzero(blob)
            cells = list(zip(self.xs[xx + sl[1].start], self.zs[zz + sl[0].start]))
            out.append((float(self.xs[int(round(cent[i][0]))]), float(self.zs[int(round(cent[i][1]))]), cells))
        return out

    def _calibrate_width(self, wm: float | None) -> None:
        p = self.p
        self._calib_frames += 1
        if wm is not None:
            self._calib.append(wm)
        n = len(self._calib)
        if n < p.auto_width_frames and self._calib_frames < p.auto_width_max_frames:
            return
        res = {"frames": self._calib_frames, "samples": n, "ok": False}
        if n >= p.auto_width_frames // 2:
            q1, med, q3 = (float(v) for v in np.percentile(self._calib, [25, 50, 75]))
            spread = (q3 - q1) / med
            res.update(width_m=med, spread=spread)
            lo, hi = p.auto_width_limits_m
            res["ok"] = spread <= p.auto_width_max_spread and lo <= med <= hi
        if res["ok"]:
            self._width = res["width_m"]
            self._range = (0.7 * self._width, 1.5 * self._width)
        else:   # inconsistent (hands, turn, floor): use the configured prior
            self._width, self._range = p.road_width_init_m, p.road_width_range_m
        self.width_calibration = res
        self._calib = None

    def _merge_split_road(self, row: np.ndarray, vrow: np.ndarray, li: int, ri: int) -> tuple[int, int]:
        """Bridge thin in-road lines (centre markings) when the merged run has road width.

        Candidates: the run alone, or merged with the neighbouring run(s) across a gap of
        at most ``split_line_max_m``. The candidate whose width is closest to the learned
        road width wins (an edge line between two roads gives ~2x width -> not merged).
        Only fully observed runs (both ends inside the view) are compared.
        """
        p = self.p
        if self._width is None and not p.auto_width:
            return li, ri
        gmax = int(round(p.split_line_max_m / p.cell_m))
        nx = len(row)

        def left_nb(a: int):
            j = a - 1
            while j >= 0 and not row[j] and a - j <= gmax + 1:
                j -= 1
            return _run_bounds(row, j)[0] if j >= 0 and row[j] and 0 < a - j - 1 <= gmax else None

        def right_nb(b: int):
            j = b + 1
            while j < nx and not row[j] and j - b <= gmax + 1:
                j += 1
            return _run_bounds(row, j)[1] if j < nx and row[j] and 0 < j - b - 1 <= gmax else None

        ln, rn = left_nb(li), right_nb(ri)
        if self._width is None:
            # width unknown (auto-width calibration): a thin line with road runs of similar
            # width on both sides is a centre line -> measure the whole road, not one lane.
            # Only fully observed runs count (both ends inside the camera view).
            def seen(a, b):
                return a > 0 and vrow[a - 1] and b < nx - 1 and vrow[b + 1]
            w0 = ri - li + 1
            for nb, merged in ((ln, lambda a: (a, ri)), (rn, lambda b: (li, b))):
                if nb is None:
                    continue
                a, b = merged(nb)
                w_nb = (li - a) if nb == ln else (b - ri)
                w_nb -= gmax // 2
                if seen(a, b) and 0.6 <= w_nb / w0 <= 1.67:
                    return a, b
            return li, ri
        cands = [(li, ri)]
        if ln is not None:
            cands.append((ln, ri))
        if rn is not None:
            cands.append((li, rn))
        if ln is not None and rn is not None:
            cands.append((ln, rn))
        target = self._width / p.cell_m

        def score(c):
            a, b = c
            return abs((b - a) - target)

        best = min(cands, key=score)
        if best != (li, ri) and score(best) < p.width_tol * target and score(best) < score((li, ri)):
            return best
        return li, ri

    def _smooth(self, fitted: np.ndarray | None, conf: float) -> np.ndarray | None:
        if self._track is None:
            if fitted is None:
                return None
            self._track, self._track_conf = fitted.copy(), conf
            return self._track
        if fitted is None:
            self._track_conf *= 0.7          # hold, decaying confidence
            return self._track
        g = self.p.track_gain * min(1.0, 2 * conf / max(1e-3, self._track_conf + conf))
        self._track = (1 - g) * self._track + g * fitted
        self._track_conf = 0.7 * self._track_conf + 0.3 * conf
        return self._track


def _ang_diff(a: float, b: float) -> float:
    return (a - b + 180.0) % 360.0 - 180.0


def _dash_axis_heading(cells, ref_deg: float) -> float:
    """Long-axis direction of a dash in degrees (atan2(dx, dz)), the one nearer ref_deg."""
    a = np.asarray(cells, float)
    if len(a) < 2:
        return ref_deg
    a = a - a.mean(axis=0)
    w, v = np.linalg.eigh(np.cov(a.T) + 1e-12 * np.eye(2))
    h = float(np.degrees(np.arctan2(v[0, 1], v[1, 1])))
    return h if abs(_ang_diff(h, ref_deg)) <= 90 else _ang_diff(h + 180.0, 0.0)


def _chain_turn(chain: list, turn_deg: float):
    """(side, distance) of the first chain link whose heading passes turn_deg, else None."""
    for x, z, h in chain[1:]:
        if abs(h) >= turn_deg:
            return (1 if h > 0 else -1, float(np.hypot(x, z)), "chain")
    return None


def _along_road(cells, slope: float, min_aspect: float, max_angle_deg: float) -> bool:
    """Ground points of a blob: elongated (aspect >= min_aspect) and its long axis within
    max_angle_deg of the road direction dx/dz = slope."""
    a = np.asarray(cells, float)
    if len(a) < 3:
        return False
    a = a - a.mean(axis=0)
    w, v = np.linalg.eigh(np.cov(a.T) + 1e-12 * np.eye(2))
    if w[1] < min_aspect ** 2 * max(w[0], 1e-12):
        return False
    ax = v[:, 1]                                   # (dx, dz) of the long axis
    road = np.array([slope, 1.0]) / np.hypot(slope, 1.0)
    return abs(float(ax @ road)) >= np.cos(np.radians(max_angle_deg))


def _run_bounds(row: np.ndarray, i: int) -> tuple[int, int]:
    """[start, end] indices of the True run containing index i."""
    off_l = np.flatnonzero(~row[:i])
    off_r = np.flatnonzero(~row[i:])
    return (int(off_l[-1] + 1) if off_l.size else 0,
            int(i + off_r[0] - 1) if off_r.size else len(row) - 1)


def robust_quadratic_fit(pts: np.ndarray, w: np.ndarray, ridge: float, outlier_m: float,
                         iters: int = 3):
    """Weighted x(z) = a + b s + c s² fit (s = normalized z) with outlier rejection.

    Returns (callable z -> x, z_far of the inliers) or None.
    """
    z, x = pts[:, 1], pts[:, 0]
    z0, zs = float(z.min()), max(1e-6, float(np.ptp(z)))
    keep = np.ones(len(z), bool)
    coef = None
    for _ in range(iters):
        if keep.sum() < 5:
            return None
        s = (z[keep] - z0) / zs
        A = np.stack([np.ones_like(s), s, s * s], axis=1)
        W = w[keep]
        AtA = A.T @ (A * W[:, None]) + np.diag([0.0, 0.0, ridge * W.sum() / len(W)])
        coef = np.linalg.solve(AtA, A.T @ (W * x[keep]))
        sa = (z - z0) / zs
        r = np.abs(np.stack([np.ones_like(sa), sa, sa * sa], 1) @ coef - x)
        new = r <= outlier_m
        if (new == keep).all():
            break
        keep = new
    if coef is None or keep.sum() < 5:
        return None

    def fn(zq: np.ndarray, c=coef) -> np.ndarray:
        s = (np.asarray(zq) - z0) / zs
        return c[0] + c[1] * s + c[2] * s * s

    return fn, float(z[keep].max())


def _fill_row_gaps(mask: np.ndarray, max_gap: int) -> np.ndarray:
    """Bridge non-road gaps of at most ``max_gap`` cells between two road runs (per row)."""
    out = mask.copy()
    if max_gap <= 0:
        return out
    d = np.diff(out.astype(np.int8), axis=1)
    for zi in range(out.shape[0]):
        ends = np.flatnonzero(d[zi] == -1) + 1
        starts = np.flatnonzero(d[zi] == 1) + 1
        if ends.size == 0 or starts.size == 0:
            continue
        j = 0
        for e in ends:
            while j < starts.size and starts[j] <= e:
                j += 1
            if j == starts.size:
                break
            if starts[j] - e <= max_gap:
                out[zi, e:starts[j]] = 1
    return out


def _seed_component(mask: np.ndarray, zi0: int, zi1: int, xi0: int, xi1: int) -> np.ndarray:
    """Road cells 4-connected to the seed patch in front of the car.

    Same-coloured areas that are separated from the car's road by a solid line (the white
    margin outside an edge line, a neighbouring road, the floor beyond the mat edge) are
    dropped. Dashed lines do not separate (their gaps connect), so the whole road stays.
    If the seed patch holds no road cell, the mask is returned unchanged.
    """
    n, lab = cv2.connectedComponents(mask, connectivity=4)
    if n <= 2:
        return mask
    seed = lab[zi0:zi1, xi0:xi1]
    ids, counts = np.unique(seed[seed > 0], return_counts=True)
    if ids.size == 0:
        return mask
    keep = ids[counts >= max(1, int(0.1 * counts.max()))]
    return np.isin(lab, keep).astype(np.uint8)


def _fill_enclosed(mask: np.ndarray, valid: np.ndarray, max_len: int = 0,
                   near_rows: int = 0) -> np.ndarray:
    """Non-road blobs surrounded by road (not touching the grid edge or invalid area).

    With ``max_len`` > 0, blobs whose bounding box is longer than ``max_len`` cells and that start
    in the first ``near_rows`` rows are kept (edge-line pieces, KI-50); dashes are filled.
    """
    inv = ((mask == 0) | ~valid).astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(inv, connectivity=4)
    nz, nx = mask.shape
    out = mask.copy()
    invalid_labels = set(np.unique(lab[~valid]).tolist())
    for i in range(1, n):
        if i in invalid_labels:
            continue
        x, y, w, h, _a = stats[i]
        if x > 0 and y > 0 and x + w < nx and y + h < nz:
            if max_len > 0 and max(w, h) > max_len and y < near_rows:
                continue
            out[lab == i] = 1
    return out
