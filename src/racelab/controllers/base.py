"""Shared lateral/longitudinal control pipeline for path-following controllers (M4).

Every controller receives only what the real car has: the perceived centreline in the
camera ground frame, its confidence, the controller clock and an *estimated* frame age
(configured/measured latency, never simulator ground truth). The pipeline is:

1. confidence gate - a low-confidence path is replaced by the last good path for at most
   ``hold_s`` (moved by dead reckoning), then the car is stopped;
2. latency compensation - the path is moved into the pose the car is predicted to have
   when the new command acts (frame age + actuator latency), by integrating a nominal
   kinematic model over the controller's own command history (bounded deque);
3. controller-specific steering angle (``_steer``);
4. speed planner - curvature-limited speed, braking distance, confidence and latency caps;
5. normalized command mapping + rate limits.

Tight corners (class mat, KI-37): the 32 mm-high camera loses the road in hairpins. If
the last good path was bending away at its far end and the path is then lost, the
controller enters *corner mode*: full lock towards that side at a crawl, for at most
``corner_max_s``, until the road is seen again (status ``corner``). While such a turn is
visible ahead, the speed is capped at ``corner_entry_mps`` so the car arrives slowly - what
a driver does by hand.

Nominal-model parameters are calibration values with a status, not constants.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from racelab.core.types import Command


@dataclass
class NominalModel:
    """Controller-side vehicle model (dead reckoning + command mapping).

    Same physics as the simulator's ``VehicleParams`` (R1-P2): separate left/right full-lock
    angles, a throttle dead zone that rises towards full lock, understeer
    (delta_eff = delta / (1 + K v^2)). Build it from the experiment profile with
    ``NominalModel.from_vehicle`` so the controller and the simulator use the same numbers.
    Defaults (symmetric 25 deg, no understeer) keep older configurations unchanged."""

    wheelbase_m: float = 0.0416          # VERIFIED-USER
    steer_full_scale_deg: float = 25.0   # |delta| for |steering| = 1 when no side value is given
    v_max_mps: float = 0.83              # MANUFACTURER (~3 km/h)
    throttle_dead_zone: float = 0.08     # straight
    speed_tau_s: float = 0.2             # ASSUMPTION
    camera_ahead_m: float = 0.037        # PROVISIONAL (camera ahead of rear axle)
    steer_full_left_deg: float | None = None
    steer_full_right_deg: float | None = None
    throttle_dead_zone_lock: float | None = None
    understeer: float = 0.0

    @classmethod
    def from_vehicle(cls, vp, camera_ahead_m: float = 0.037) -> "NominalModel":
        """From a ``simulation.vehicle.VehicleParams`` (the profile's vehicle section)."""
        return cls(wheelbase_m=vp.wheelbase, steer_full_scale_deg=max(vp.steer_full_left_deg, vp.steer_full_right_deg),
                   v_max_mps=vp.v_max, throttle_dead_zone=vp.throttle_dead_zone,
                   speed_tau_s=vp.speed_tau_up, camera_ahead_m=camera_ahead_m,
                   steer_full_left_deg=vp.steer_full_left_deg, steer_full_right_deg=vp.steer_full_right_deg,
                   throttle_dead_zone_lock=vp.throttle_dead_zone_lock, understeer=vp.understeer)

    def _side_deg(self, right: bool) -> float:
        v = self.steer_full_right_deg if right else self.steer_full_left_deg
        return self.steer_full_scale_deg if v is None else v

    def dead_zone(self, steering: float = 0.0) -> float:
        dz = self.throttle_dead_zone
        if self.throttle_dead_zone_lock is not None:
            dz += (self.throttle_dead_zone_lock - dz) * min(1.0, abs(steering))
        return dz

    def throttle_for(self, v: float, steering: float = 0.0) -> float:
        if v <= 1e-3:
            return 0.0
        return min(1.0, self.dead_zone(steering) + (1 - self.throttle_dead_zone) * v / self.v_max_mps)

    def speed_for(self, throttle: float, steering: float = 0.0) -> float:
        dz = self.dead_zone(steering)
        return 0.0 if throttle <= dz else self.v_max_mps * (throttle - dz) / (1 - self.throttle_dead_zone)

    def steering_for(self, delta: float, v: float = 0.0) -> float:
        """Normalized command for an effective (geometric) wheel angle ``delta`` (+ = right) at speed v."""
        d = math.degrees(delta) * (1.0 + self.understeer * v * v)
        return max(-1.0, min(1.0, d / self._side_deg(d > 0)))

    def delta_for(self, steering: float, v: float = 0.0) -> float:
        """Effective wheel angle (rad, + = right) for a normalized command at speed v."""
        d = math.radians(steering * self._side_deg(steering > 0))
        return d / (1.0 + self.understeer * v * v)


@dataclass
class ControllerParams:
    model: NominalModel = field(default_factory=NominalModel)
    video_latency_s: float = 0.15        # MEASURED g2g median ≈ 0.148 s (PyAV, 2026-12-17)
    actuator_latency_s: float = 0.03     # ASSUMPTION
    compensate_latency: bool = True
    min_confidence: float = 0.25
    # explicit turn state machine (R1-P6): FOLLOW -> TURN -> FOLLOW / LOST, replaces the hint /
    # commit heuristics when on; arc-length target on the ordered path (R1-P5)
    fsm: bool = False
    fsm_turn_deg: float = 40.0           # heading change along the path that marks a sharp turn ...
    fsm_turn_window_m: float = 0.25      # ... within this arc length of the path
    fsm_side_memory_s: float = 1.5       # a turn side seen this recently may start TURN
    fsm_turn_max_s: float = 4.0          # TURN longer than this -> LOST (stop, no auto-resume)
    fsm_release_frames: int = 2          # consecutive credible paths that end TURN
    fsm_release_max_x0_frac: float = 0.6 # credible: path starts within this x road width of the car
    fsm_turn_mps: float = 0.06           # crawl speed while turning blind
    fsm_curve_window_m: float = 0.20     # speed from the sharpest curvature within this arc length
    hold_s: float = 0.35                 # how long a lost path may be followed blind
    hold_speed_factor: float = 0.6
    # speed planner
    v_cap_mps: float = 0.42              # overall cap (≈ throttle 0.5 at v_max 0.83)
    a_lat_max: float = 1.5               # ASSUMPTION (m/s²)
    a_brake: float = 1.5                 # ASSUMPTION (m/s²)
    latency_speed_k: float = 0.09        # v <= k / total latency (m); 0 = off
    conf_full_speed: float = 0.6
    conf_speed_floor: float = 0.5        # speed factor at confidence 0 (was 0: noisy conf -> jerky speed)
    speed_tau_up_s: float = 0.5          # low-pass on the planned speed (real run 2026-12-21: jerky)
    speed_tau_down_s: float = 0.15       # slowing down reacts faster than speeding up
    vis_speed_k: float = 1.5             # v <= k * (visible path length - vis_margin_m): slow
    vis_margin_m: float = 0.04           # down when the road ahead gets short (turn coming)
    # output shaping
    steer_rate_per_s: float = 6.0
    throttle_rate_per_s: float = 2.0
    history_s: float = 1.5
    # tight-corner behaviour (KI-37)
    corner_enable: bool = True
    corner_heading_deg: float = 8.0      # far-end path heading that counts as a turn (real run 2026-12-21: ~7-13 deg; sim hairpins larger)
    corner_memory_s: float = 0.5         # keep a detected turn this long through frames that miss it
    corner_speed_mps: float = 0.12       # crawl speed at full lock
    corner_min_throttle: float = 0.0     # >0: at least this throttle at full lock (the real car
                                         # stalled at lock with 0.46 and moved with 0.5, D-046)
    corner_max_s: float = 4.0            # then give up -> lost (stop)
    corner_entry_vis_m: float = 0.25     # a turn ending within this distance ...
    corner_entry_mps: float = 0.20       # ... caps the approach speed
    # sharp-turn cue from the detector (D-040: the road opens to one side ahead)
    hint_enable: bool = True
    hint_slow_m: float = 0.30            # opening closer than this (camera z): approach speed cap
    hint_trigger_m: float = 0.0          # >0: forced corner mode when the opening is this close (sim class mat: worse, D-040)
    hint_hold_s: float = 0.6             # keep turning this long after the opening left the view
    hint_cut_path: bool = False          # drop path points beyond the opening (sim: worse, D-040)
    # sharp turn seen on the dashed centre line (detector cue kind "chain", D-042)
    chain_memory_s: float = 1.5          # keep its side this long (road lost later -> turn that way)
    chain_trigger_m: float = 0.0         # >0: corner mode when the chain turn is this close
    # mid-range traced turn (kind "line", D-044): the bend starts beyond the normal lookahead,
    # so look this far along the path (rear axle, m) while such a turn is ahead (0 = off)
    turn_lookahead_m: float = 0.0
    # turn commitment (D-045): once a corner (full lock) starts, keep turning until the car is
    # back on a road - centred and aligned - instead of straightening as soon as any road is
    # seen (real U-turn, 2026-12-22: it straightened early and cut across). Timeout corner_max_s
    # -> stop (no auto-resume).
    commit_enable: bool = False
    commit_min_conf: float = 0.6
    commit_off_m: float = 0.02           # road centre this close to the car (camera z ~0.06 m)
    commit_head_deg: float = 25.0        # road heading this close to the car's axis
    # release on the dashed centre line only (D-046): a road seen across a U-turn passes the
    # path check half way round (sim + real 2026-12-22); the dashes there run across the view
    commit_release_dash: bool = False
    # turn-in from the bend's circle (D-046): a dash cue may carry the centre z of a circle fitted
    # to the bend; start the corner when that centre is arc_trigger_m ahead of the rear axle
    # (0 = abeam: a car turning with the road's radius then follows the road). Ego motion since
    # the frame was taken is predicted from the commands, so it works after the bend left view.
    arc_trigger: bool = False
    arc_trigger_m: float = 0.0
    # lane memory (D-055, opt-in, owner's design 2026-12-23): follow the centre rebuilt from any
    # labelled line (dashes, left or right edge) and the remembered road; replaces corner / commit.
    # When no line is seen at all: keep the last steering (crawl) until a line is seen again;
    # after lane_blind_yaw_deg of commanded turning or lane_blind_max_s -> stop (no auto-resume).
    lane_memory: bool = False
    lane_blind_yaw_deg: float = 200.0
    lane_blind_max_s: float = 4.0
    lane_blind_min_steer: float = 0.2    # below this the car was not turning: blind -> hold, then lost
    lane_v_cap_mps: float = 0.10         # oracle (pink_v2): valid laps up to 0.10 m/s on this mat
    arc_memory_s: float = 2.0
    commit_dash_off_m: float = 0.03      # dashed line within this of the car at z 0.06
    commit_hint_memory_s: float = 0.5    # commit only to a side a turn cue gave this recently;
                                         # a side guessed from the far end of a fading path does
                                         # not commit (run 2026-12-22 21:44: wrong side, 4 s lock)
    turn_lookahead_max_off_m: float = 0.015   # ... not when the path is this far towards the
                                              # turn side (car on the outside of the bend: the
                                              # normal lookahead corrects harder; on the inside,
                                              # e.g. entering a U-turn, the long one turns in)
    wide_entry_frac: float = 0.0         # approach a sharp turn this fraction of the half-width
    wide_entry_min_m: float = 0.10       # ... toward the outside, until the turn is this close
    wide_entry_sides: str = "both"       # "both", "left" or "right" (only for turns that way)
    # racing line (D-041): follow the smoothest path inside a corridor of +-racing_frac * half
    # the road width around the centre line (0 = off). Sharp turns: wide in, inside apex, wide
    # out; gentle turns: small deviation. The car starts the line from where it is.
    racing_frac: float = 0.0
    racing_points: int = 16
    racing_max_kappa: float = 4.0        # tighter visible curve (1/m) or a turn cue -> centre line
    racing_iters: int = 200


@dataclass(frozen=True)
class ControlOutput:
    command: Command
    path_xz: np.ndarray | None           # compensated path in the rear-axle frame (x right, z fwd)
    target_xz: tuple[float, float] | None
    curvature: float                     # 1/m, + = right (requested)
    v_ref: float
    status: str                          # ok | hold | lost


def _poly_curvature(x: np.ndarray, z: np.ndarray) -> np.ndarray:
    """Curvature (+ right) along x(z) from a weighted quadratic fit."""
    if x.size < 3:
        return np.zeros_like(z)
    c2, c1, _ = np.polyfit(z, x, 2)
    d1 = 2 * c2 * z + c1
    return 2 * c2 / (1 + d1 * d1) ** 1.5


class PathController:
    name = "base"
    complexity = 0   # ranking tie-break: simpler wins (PP < PID < MPC < AI)

    def __init__(self, params: ControllerParams | None = None) -> None:
        self.p = params or ControllerParams()
        self.reset()

    # ------------------------------------------------------------------ state
    def reset(self) -> None:
        self._hist: deque[tuple[float, Command]] = deque(maxlen=512)
        self._last = Command.stop()
        self._t_last: float | None = None
        self._v_hat = 0.0
        self._good: tuple[float, np.ndarray, np.ndarray] | None = None   # t, x, z (rear axle frame at t)
        self._turn_dir = 0          # -1 left / +1 right: far end of the last good path bends away
        self._corner_t0: float | None = None
        self._turn_t = -1e9
        self._hint: tuple[int, float] | None = None
        self._road_w: float | None = None
        self._hint_close_t = -1e9
        self._hint_dir = 0
        self._chain_t = -1e9
        self._chain_dir = 0
        self._commit_dir = 0
        self._commit_t0 = -1e9
        self._gave_up = False
        self._lane = None
        self._lm_tcap = None
        self._blind_t0 = None
        self._blind_yaw = 0.0
        self._blind_tl = None
        self._lane_lost = False
        self._cue_t = -1e9          # last time a turn cue (hint) set the turn side
        self._cue_dir = 0           # ... and that side
        self._arc: tuple[float, float, int] | None = None   # (t_cap, centre z rear axle, side)
        self._v_s: float | None = None
        self._v_t: float | None = None
        self._fsm_reset()
        self._reset_impl()

    def _reset_impl(self) -> None:
        pass

    # ------------------------------------------------------------------ state machine (R1-P6)
    def _fsm_reset(self) -> None:
        self.fsm_state = "FOLLOW"
        self._fsm_side, self._fsm_side_t = 0, -1e9
        self._fsm_t0 = -1e9
        self._fsm_ok_n = 0
        self._fsm_valid_t = -1e9

    @staticmethod
    def _arclen(x: np.ndarray, z: np.ndarray) -> np.ndarray:
        """Arc length along the ordered path, from the car (origin) to each point."""
        seg = np.hypot(np.diff(x), np.diff(z))
        return float(np.hypot(x[0], z[0])) + np.concatenate([[0.0], np.cumsum(seg)])

    def _path_turn(self, x: np.ndarray, z: np.ndarray) -> int:
        """+1/-1 if the path's heading changes by more than ``fsm_turn_deg`` to the right/left
        within ``fsm_turn_window_m``; else 0."""
        p = self.p
        if x.size < 4:
            return 0
        s = self._arclen(x, z)
        k = int(np.searchsorted(s, s[0] + p.fsm_turn_window_m))
        k = max(3, min(k, x.size - 1))
        h0 = math.atan2(x[min(2, k)] - x[0], z[min(2, k)] - z[0])
        h1 = math.atan2(x[k] - x[k - 2], z[k] - z[k - 2])
        dh = math.degrees(math.atan2(math.sin(h1 - h0), math.cos(h1 - h0)))
        return 0 if abs(dh) < p.fsm_turn_deg else (1 if dh > 0 else -1)

    def _fsm_speed(self, x: np.ndarray, z: np.ndarray, confidence: float) -> float:
        p = self.p
        v = p.v_cap_mps
        lat = p.video_latency_s + p.actuator_latency_s
        if p.latency_speed_k > 0 and lat > 0:
            v = min(v, p.latency_speed_k / lat)
        if x.size >= 5:
            s = self._arclen(x, z)
            h = np.unwrap(np.arctan2(np.gradient(x), np.gradient(z)))
            kap = np.abs(np.gradient(h) / np.maximum(np.gradient(s), 1e-4))
            win = s <= s[0] + p.fsm_curve_window_m
            if win.any():
                v = min(v, math.sqrt(p.a_lat_max / max(float(kap[win].max()), 1e-6)))
        f = min(1.0, confidence / p.conf_full_speed)
        v *= p.conf_speed_floor + (1.0 - p.conf_speed_floor) * f
        return max(p.fsm_turn_mps, v)

    def _step_fsm(self, x_cam, z_cam, confidence, t, frame_age_s, road_width) -> ControlOutput:
        p, m = self.p, self.p.model
        if not hasattr(self, "fsm_state"):
            self._fsm_reset()
        if road_width:
            self._road_w = float(road_width)
        age = p.video_latency_s if frame_age_s is None else frame_age_s
        t_cap = t - age
        x = np.asarray(x_cam, float)
        z = np.asarray(z_cam, float) + m.camera_ahead_m
        ok = np.isfinite(x) & np.isfinite(z)
        x, z = x[ok], z[ok]
        valid = confidence >= p.min_confidence and x.size >= 3
        if valid:
            if p.compensate_latency:
                x, z = self._transform(x, z, self._predict_motion(t_cap, t + p.actuator_latency_s))
            ahead = z > 0.0
            valid = ahead.sum() >= 3
            x, z = x[ahead], z[ahead]
        if valid:
            side = self._path_turn(x, z)
            if side != 0:
                self._fsm_side, self._fsm_side_t = side, t
        w = self._road_w or 0.12
        credible = valid and abs(float(x[0])) <= p.fsm_release_max_x0_frac * w

        st = self.fsm_state
        if st == "LOST":
            return self._fsm_out(Command(self._last.steering, 0.0), t, "lost")
        if st == "TURN":
            self._fsm_ok_n = self._fsm_ok_n + 1 if credible else 0
            if self._fsm_ok_n >= p.fsm_release_frames:
                self.fsm_state = st = "FOLLOW"                 # credible road again
            elif t - self._fsm_t0 > p.fsm_turn_max_s:
                self.fsm_state = "LOST"
                return self._fsm_out(Command(self._last.steering, 0.0), t, "lost")
            else:
                thr = m.throttle_for(p.fsm_turn_mps, float(self._fsm_side))
                return self._fsm_out(Command(float(self._fsm_side), thr), t, "turn")
        # FOLLOW
        if valid:
            self._fsm_valid_t = t
            self._good = (t, x, z)
        elif self._good is not None and t - self._fsm_valid_t <= p.hold_s:
            tg, xg, zg = self._good                            # brief loss: dead-reckon the last path
            x, z = self._transform(xg, zg, self._predict_motion(tg, t))
            keep = z > 0.0
            x, z = x[keep], z[keep]
            if x.size < 3:
                x = np.zeros(0)
        else:
            x = np.zeros(0)
        if x.size < 3:
            if self._fsm_side != 0 and t - self._fsm_side_t <= p.fsm_side_memory_s:
                self.fsm_state, self._fsm_t0, self._fsm_ok_n = "TURN", t, 0
                thr = m.throttle_for(p.fsm_turn_mps, float(self._fsm_side))
                return self._fsm_out(Command(float(self._fsm_side), thr), t, "turn")
            self.fsm_state = "LOST"
            return self._fsm_out(Command(self._last.steering, 0.0), t, "lost")
        v_now = self._v_at_time(t + p.actuator_latency_s)
        delta, kappa, target = self._steer(x, z, v_now, t)
        v_ref = self._smooth_speed(self._fsm_speed(x, z, confidence if valid else 0.0), t)
        st_ = m.steering_for(delta, v_ref)
        out = self._shape(Command(st_, m.throttle_for(v_ref, st_)), t)
        self._record(t, out)
        return ControlOutput(out, np.stack([x, z], 1), target, kappa, v_ref, "ok" if valid else "hold")

    def _fsm_out(self, cmd: Command, t: float, status: str) -> ControlOutput:
        out = self._shape(cmd, t)
        self._record(t, out)
        return ControlOutput(out, None, None, 0.0, 0.0, status)

    # ------------------------------------------------------------------ lane memory (D-055)
    def _step_lane(self, x_cam, z_cam, confidence, t, frame_age_s, road_width, road_grid) -> ControlOutput:
        from racelab.controllers.lane_memory import LaneMemory
        p, m = self.p, self.p.model
        if self._lane is None:
            self._lane = LaneMemory()
            # trust the detector's path at the same level as the ordinary controller does
            self._lane.p.det_min_conf = p.min_confidence
        if road_width:
            self._road_w = float(road_width)
        age = p.video_latency_s if frame_age_s is None else frame_age_s
        t_cap = t - age
        if self._lane_lost:
            out = self._shape(Command(self._last.steering, 0.0), t)
            self._record(t, out)
            return ControlOutput(out, None, None, 0.0, 0.0, "lost")
        if self._lm_tcap is not None:
            self._lane.move(self._predict_motion(self._lm_tcap, t_cap), self._transform)
        self._lm_tcap = t_cap
        x = np.asarray(x_cam, float)
        z = np.asarray(z_cam, float) + m.camera_ahead_m
        ok = np.isfinite(x) & np.isfinite(z)
        obs = self._lane.update(road_grid, self._road_w, x[ok], z[ok], confidence, m.camera_ahead_m)
        if obs is not None and obs.confidence > 0 and obs.x.size >= 3:
            self._blind_t0, self._blind_yaw, self._blind_tl = None, 0.0, None
            xs, zs = obs.x, obs.z
            if p.compensate_latency:
                xs, zs = self._transform(xs, zs, self._predict_motion(t_cap, t + p.actuator_latency_s))
            ahead = zs > 0.0
            if ahead.sum() >= 3:
                xs, zs = xs[ahead], zs[ahead]
                self._good = (t_cap, obs.x, obs.z - m.camera_ahead_m)
                self._hint = None
                v_now = self._v_at_time(t + p.actuator_latency_s)
                delta, kappa, target = self._steer(xs, zs, v_now, t)
                v_ref = self._smooth_speed(min(p.lane_v_cap_mps, self._plan_speed(xs, zs, obs.confidence, "ok")), t)
                st_ = m.steering_for(delta, v_ref)
                out = self._shape(Command(st_, m.throttle_for(v_ref, st_)), t)
                self._record(t, out)
                return ControlOutput(out, np.stack([xs, zs], 1), target, kappa, v_ref, "lane")
        # blind: no labelled line and no credible detector path
        if self._blind_t0 is None:
            self._blind_t0, self._blind_yaw, self._blind_tl = t, 0.0, t
        s = self._last.steering
        if abs(s) < p.lane_blind_min_steer:
            if t - self._blind_t0 <= p.hold_s:
                out = self._shape(self._last, t)
                self._record(t, out)
                return ControlOutput(out, None, None, 0.0, 0.0, "hold")
            self._lane_lost = True
        else:
            thr = max(p.corner_min_throttle, m.throttle_for(p.corner_speed_mps, s))
            v = m.speed_for(thr, s)
            self._blind_yaw += abs(v * math.tan(m.delta_for(s, v)) / m.wheelbase_m) * max(0.0, t - self._blind_tl)
            self._blind_tl = t
            if (math.degrees(self._blind_yaw) > p.lane_blind_yaw_deg
                    or t - self._blind_t0 > p.lane_blind_max_s):
                self._lane_lost = True
            else:
                out = self._shape(Command(s, thr), t)      # keep the turn's direction (owner's rule)
                self._record(t, out)
                return ControlOutput(out, None, None, 0.0, p.corner_speed_mps, "turn")
        out = self._shape(Command(s, 0.0), t)
        self._record(t, out)
        return ControlOutput(out, None, None, 0.0, 0.0, "lost")

    def _start_commit(self, t: float) -> None:
        if (self.p.commit_enable and self._commit_dir == 0 and self._turn_dir != 0
                and self._turn_dir == self._cue_dir
                and t - self._cue_t <= self.p.commit_hint_memory_s):
            self._commit_dir = self._turn_dir
            self._commit_t0 = self._corner_t0 if self._corner_t0 is not None else t

    def _back_on_road(self, x: np.ndarray, z_cam: np.ndarray, confidence: float) -> bool:
        """The car is over a road again: centred on it and pointing along it."""
        p = self.p
        if p.commit_release_dash:
            cl = self._centre_line
            if cl is None or cl[2] < 2 or abs(cl[0]) > p.commit_dash_off_m:
                return False
            # aligned, or already turned past it (the line now points to the other side)
            return abs(cl[1]) <= p.commit_head_deg or cl[1] * self._commit_dir < 0
        if confidence < p.commit_min_conf or x.size < 3:
            return False
        near = (z_cam >= 0.02) & (z_cam <= 0.10)
        if near.sum() < 3 or np.ptp(z_cam[near]) < 0.03:
            return False
        b, a = np.polyfit(z_cam[near], x[near], 1)
        x06 = a + b * 0.06
        head = math.degrees(math.atan(b))
        return abs(x06) <= p.commit_off_m and abs(head) <= p.commit_head_deg

    # ------------------------------------------------------------------ model
    def _speed_at(self, t: float) -> float:
        """Speed estimate at time t from the command history (first-order response)."""
        return self._v_hat

    def _predict_motion(self, t0: float, t1: float) -> tuple[float, float, float]:
        """Ego motion (dx right, dz fwd, dyaw + right) between t0 and t1 under the commands
        that act in that interval (each command acts ``actuator_latency`` after it was sent)."""
        m, p = self.p.model, self.p
        if t1 <= t0:
            return 0.0, 0.0, 0.0
        x = z = yaw = 0.0
        v = self._v_at_time(t0)
        dt = 0.01
        t = t0
        while t < t1 - 1e-9:
            h = min(dt, t1 - t)
            cmd = self._cmd_acting_at(t)
            v += (m.speed_for(cmd.throttle, cmd.steering) - v) * min(1.0, h / m.speed_tau_s)
            delta = m.delta_for(cmd.steering, v)
            # yaw + = right; forward along heading
            x += v * math.sin(yaw) * h
            z += v * math.cos(yaw) * h
            yaw += v / m.wheelbase_m * math.tan(delta) * h
            t += h
        del p
        return x, z, yaw

    def _cmd_acting_at(self, t: float) -> Command:
        ta = t - self.p.actuator_latency_s
        cmd = Command.stop()
        for tc, c in self._hist:
            if tc <= ta + 1e-9:
                cmd = c
            else:
                break
        return cmd

    def _v_at_time(self, t: float) -> float:
        """Integrate the nominal speed model over the history up to t."""
        m = self.p.model
        if not self._hist:
            return 0.0
        t_start = self._hist[0][0]
        v, tt = 0.0, t_start
        dt = 0.02
        while tt < t - 1e-9:
            h = min(dt, t - tt)
            c_ = self._cmd_acting_at(tt)
            v += (m.speed_for(c_.throttle, c_.steering) - v) * min(1.0, h / m.speed_tau_s)
            tt += h
        return v

    @staticmethod
    def _transform(x: np.ndarray, z: np.ndarray, motion: tuple[float, float, float]):
        """Express points given in the old rear-axle frame in the moved frame."""
        dx, dz, dyaw = motion
        px, pz = x - dx, z - dz
        c, s = math.cos(dyaw), math.sin(dyaw)
        # rotate by -dyaw (dyaw + = turned right)
        return c * px - s * pz, s * px + c * pz

    # ------------------------------------------------------------------ main
    def step(self, x_cam: np.ndarray, z_cam: np.ndarray, confidence: float, t: float,
             frame_age_s: float | None = None, turn_hint: tuple[int, float] | None = None,
             road_width: float | None = None,
             centre_line: tuple[float, float, int] | None = None,
             road_grid: tuple | None = None) -> ControlOutput:
        if self.p.fsm:
            return self._step_fsm(x_cam, z_cam, confidence, t, frame_age_s, road_width)
        if self.p.lane_memory:
            return self._step_lane(x_cam, z_cam, confidence, t, frame_age_s, road_width, road_grid)
        p, m = self.p, self.p.model
        self._centre_line = centre_line
        age = p.video_latency_s if frame_age_s is None else frame_age_s
        t_cap = t - age
        x = np.asarray(x_cam, float)
        z_c = np.asarray(z_cam, float)
        hint = turn_hint if (p.hint_enable and p.corner_enable and confidence >= p.min_confidence) else None
        self._hint = hint if hint is not None and hint[1] <= p.hint_slow_m else None
        if road_width:
            self._road_w = float(road_width)
        if self._hint is not None and p.hint_cut_path:
            # the road opens to one side at z_open: the path beyond is not the road -> cut it
            cut = z_c <= self._hint[1]
            if cut.sum() >= 3:
                x, z_c = x[cut], z_c[cut]
        kind = self._hint[2] if self._hint is not None and len(self._hint) > 2 else ""
        chain = kind == "chain"
        # a turn seen on the dashes or on the traced mid-range lines (D-044) keeps its side
        memo = kind in ("chain", "line")
        self._turn_look = 0.0
        if memo and p.turn_lookahead_m > 0 and x.size >= 3:
            k = int(np.argmin(np.abs(z_c - 0.06)))
            if self._hint[0] * float(x[k]) <= p.turn_lookahead_max_off_m:
                self._turn_look = p.turn_lookahead_m
        trig = p.chain_trigger_m if chain else p.hint_trigger_m
        if p.arc_trigger and chain:
            trig = -1.0                                   # the arc decides (below)
            if len(self._hint) >= 4 and self._commit_dir == 0:
                self._arc = (t_cap, float(self._hint[3]) + m.camera_ahead_m, int(self._hint[0]))
        close = self._hint is not None and self._hint[1] <= trig
        if p.arc_trigger and self._arc is not None:
            tc, zc, sd = self._arc
            rem = zc - self._predict_motion(tc, t + p.actuator_latency_s)[1]
            if t - tc > p.arc_memory_s or rem < -0.08 or self._commit_dir != 0:
                self._arc = None
            elif rem <= p.arc_trigger_m:
                close, self._arc = True, None
                self._hint_close_t, self._hint_dir = t, sd
                self._cue_t, self._cue_dir, self._turn_dir, self._turn_t = t, sd, sd, t
        if close:
            if self._hint is not None:
                self._hint_close_t, self._hint_dir = t, self._hint[0]
        elif self._hint_dir != 0 and t - self._hint_close_t <= p.hint_hold_s and (
                self._hint is None or self._hint[0] == self._hint_dir):
            close = True        # the opening passed below the view: finish the turn
        else:
            self._hint_dir = 0
        z = z_c + m.camera_ahead_m
        ok = np.isfinite(x) & np.isfinite(z)
        x, z = x[ok], z[ok]
        status = "ok"
        if self._gave_up or (p.commit_enable and self._commit_dir != 0
                             and t - self._commit_t0 > p.corner_max_s):
            self._gave_up = True                          # stop; only a reset (re-arm) resumes
            self._commit_dir = self._turn_dir = 0
            out = self._shape(Command(self._last.steering, 0.0), t)
            self._record(t, out)
            return ControlOutput(out, None, None, 0.0, 0.0, "lost")
        if p.commit_enable and self._commit_dir != 0:
            if self._back_on_road(x, z - m.camera_ahead_m, confidence):
                self._commit_dir = 0                      # back on the road: track it again
                close = False
                self._hint_dir = 0
            else:
                cmd = Command(float(self._commit_dir), max(p.corner_min_throttle, m.throttle_for(p.corner_speed_mps, 1.0)))
                out = self._shape(cmd, t)
                self._record(t, out)
                return ControlOutput(out, None, None, 0.0, p.corner_speed_mps, "commit")
        if confidence >= p.min_confidence and x.size >= 3 and not close:
            self._good = (t_cap, x, z)
            d = self._far_turn(x, z)
            if self._hint is not None:
                d = self._hint[0]
                self._cue_t, self._cue_dir = t, d
                if memo:
                    self._chain_t, self._chain_dir = t, d
            if d != 0:
                self._turn_dir, self._turn_t = d, t
            elif (self._chain_dir != 0 and t - self._chain_t <= p.chain_memory_s
                  and float(np.hypot(x, z).max()) < p.corner_entry_vis_m):
                self._turn_dir = self._chain_dir      # sharp turn seen on the dashes: keep its side
            elif (float(np.hypot(x, z).max()) >= p.corner_entry_vis_m
                  or t - self._turn_t > p.corner_memory_s):
                self._turn_dir = 0
            if self._chain_dir != 0 and (t - self._chain_t > p.chain_memory_s or (
                    not memo and float(np.hypot(x, z).max()) >= p.corner_entry_vis_m)):
                self._chain_dir = 0             # timed out, or the road ahead is long again
            self._corner_t0 = None
        elif close and (self._corner_t0 is None or t - self._corner_t0 <= p.corner_max_s):
            self._turn_dir, self._turn_t = self._hint_dir, t
            if self._corner_t0 is None:
                self._corner_t0 = t
            self._start_commit(t)
            cmd = Command(float(self._turn_dir), max(p.corner_min_throttle, m.throttle_for(p.corner_speed_mps, 1.0)))
            out = self._shape(cmd, t)
            self._record(t, out)
            return ControlOutput(out, None, None, 0.0, p.corner_speed_mps, "corner")
        elif p.corner_enable and self._turn_dir != 0:
            if self._corner_t0 is None:
                self._corner_t0 = t
            if t - self._corner_t0 <= p.corner_max_s:
                self._start_commit(t)
                cmd = Command(float(self._turn_dir), max(p.corner_min_throttle, m.throttle_for(p.corner_speed_mps, 1.0)))
                out = self._shape(cmd, t)
                self._record(t, out)
                return ControlOutput(out, None, None, 0.0, p.corner_speed_mps, "corner")
            status = "lost"
        elif self._good is not None and t - self._good[0] - age <= p.hold_s:
            t_cap, x, z = self._good
            status = "hold"
        else:
            status = "lost"
        if status == "lost" and self._corner_t0 is not None and p.corner_enable:
            self._turn_dir = 0      # corner timed out: stop, no auto-resume of corner mode
        if status == "lost":
            out = self._shape(Command(self._last.steering, 0.0), t)
            self._record(t, out)
            return ControlOutput(out, None, None, 0.0, 0.0, "lost")
        if p.compensate_latency:
            motion = self._predict_motion(t_cap, t + p.actuator_latency_s)
            x, z = self._transform(x, z, motion)
        ahead = z > 0.0
        if ahead.sum() < 3:
            out = self._shape(Command(self._last.steering, 0.0), t)
            self._record(t, out)
            return ControlOutput(out, None, None, 0.0, 0.0, "lost")
        x, z = x[ahead], z[ahead]
        if (p.wide_entry_frac > 0 and self._hint is not None and self._road_w
                and self._hint[1] >= p.wide_entry_min_m
                and (p.wide_entry_sides == "both"
                     or (p.wide_entry_sides == "left") == (self._hint[0] < 0))):
            # sharp turn ahead: keep to the outside so the turn has room (weak steering side)
            x = x - self._hint[0] * p.wide_entry_frac * self._road_w / 2
        if (p.racing_frac > 0 and self._road_w and x.size >= 4 and self._hint is None
                and self._turn_dir == 0
                and float(np.abs(_poly_curvature(x, z)).max()) < p.racing_max_kappa):
            # pure pursuit already cuts corners: in hairpins the inside line would leave the road
            x = racing_line(x, z, p.racing_frac * self._road_w / 2, p.racing_points, p.racing_iters)
        v_now = self._v_at_time(t + p.actuator_latency_s)
        delta, kappa, target = self._steer(x, z, v_now, t)
        v_ref = self._smooth_speed(self._plan_speed(x, z, confidence if status == "ok" else 0.0, status), t)
        st_ = m.steering_for(delta, v_ref)
        cmd = Command(st_, m.throttle_for(v_ref, st_))
        out = self._shape(cmd, t)
        self._record(t, out)
        return ControlOutput(out, np.stack([x, z], 1), target, kappa, v_ref, status)

    def _smooth_speed(self, v: float, t: float) -> float:
        """First-order low-pass on the planned speed; separate up/down time constants."""
        if self._v_s is None or self._v_t is None:
            self._v_s, self._v_t = v, t
            return v
        dt = max(0.0, t - self._v_t)
        tau = self.p.speed_tau_up_s if v > self._v_s else self.p.speed_tau_down_s
        a = 1.0 if tau <= 0 else min(1.0, dt / tau)
        self._v_s += a * (v - self._v_s)
        self._v_t = t
        return self._v_s

    def _record(self, t: float, cmd: Command) -> None:
        """Provisional entry (the request). ``note_applied`` replaces it with what was sent."""
        self._hist.append((t, cmd))
        while self._hist and self._hist[0][0] < t - self.p.history_s:
            self._hist.popleft()

    def note_applied(self, t: float, cmd: Command) -> None:
        """The command the safety supervisor approved and the car / simulator will execute
        (throttle cap, stops, manual driving). Ego-motion prediction must use this, never the
        request (R1-P3, finding B). Replaces the request recorded at the same time ``t``."""
        if self._hist and abs(self._hist[-1][0] - t) < 1e-9:
            self._hist[-1] = (t, cmd)
        elif not self._hist or t > self._hist[-1][0]:
            self._record(t, cmd)

    def _far_turn(self, x: np.ndarray, z: np.ndarray) -> int:
        """-1/+1 if the visible path is short (< ``corner_entry_vis_m``) and its far end heads
        more than ``corner_heading_deg`` left/right; else 0."""
        if x.size < 3 or float(np.hypot(x, z).max()) > self.p.corner_entry_vis_m:
            return 0            # the road is visible far ahead: an ordinary curve, not a hairpin
        a, b, c = fit_path(x, z)
        zf = float(z.max())
        head = math.degrees(math.atan(b + 2 * c * zf))
        if abs(head) < self.p.corner_heading_deg:
            return 0
        return 1 if head > 0 else -1

    def _plan_speed(self, x: np.ndarray, z: np.ndarray, confidence: float, status: str) -> float:
        p = self.p
        v = p.v_cap_mps
        if p.corner_enable and self._turn_dir != 0 and x.size and float(np.hypot(x, z).max()) < p.corner_entry_vis_m:
            v = min(v, p.corner_entry_mps)
        if self._hint is not None:
            v = min(v, p.corner_entry_mps)
        lat = p.video_latency_s + p.actuator_latency_s
        if p.latency_speed_k > 0 and lat > 0:
            v = min(v, p.latency_speed_k / lat)
        kap = np.abs(_poly_curvature(x, z))
        dist = np.hypot(x, z)
        if p.vis_speed_k > 0 and dist.size:
            v = min(v, max(p.corner_entry_mps, p.vis_speed_k * (float(dist.max()) - p.vis_margin_m)))
        v_curve = np.sqrt(p.a_lat_max / np.maximum(kap, 1e-6))
        # reach the curve speed at each point with a_brake from now
        v_allow = np.sqrt(v_curve ** 2 + 2 * p.a_brake * np.maximum(0.0, dist - 0.05))
        v = min(v, float(v_curve[0]) if v_curve.size else v, float(v_allow.min()) if v_allow.size else v)
        if status == "hold":
            v *= p.hold_speed_factor
        else:
            f = min(1.0, confidence / p.conf_full_speed)
            v *= p.conf_speed_floor + (1.0 - p.conf_speed_floor) * f
        return max(0.0, v)

    def _shape(self, cmd: Command, t: float) -> Command:
        if self._t_last is None:
            self._t_last, self._last = t, cmd
            return cmd
        dt = max(0.0, t - self._t_last)
        ds = self.p.steer_rate_per_s * dt
        dthr = self.p.throttle_rate_per_s * dt
        s = self._last.steering + max(-ds, min(ds, cmd.steering - self._last.steering))
        thr = cmd.throttle if cmd.throttle < self._last.throttle else min(cmd.throttle, self._last.throttle + dthr)
        self._last, self._t_last = Command(s, thr), t
        return self._last

    # ------------------------------------------------------------------ override
    def _steer(self, x: np.ndarray, z: np.ndarray, v: float, t: float):
        """Return (delta rad + right, requested curvature, target point or None)."""
        raise NotImplementedError


def racing_line(x: np.ndarray, z: np.ndarray, half: float, n: int = 16, iters: int = 200) -> np.ndarray:
    """Smoothest path (least squared second differences) with |x_rl - x| <= half, starting at
    the car (x = 0 at z = 0) and ending on the centre line at the far end. Returns x_rl at z.

    Min-curvature within a corridor gives the classic out-in-out line through sharp turns and
    a small deviation in gentle ones. Projected Jacobi iterations on n resampled points."""
    order = np.argsort(z)
    zs, xs = z[order], x[order]
    zq = np.linspace(zs[0], zs[-1], n)
    xc = np.interp(zq, zs, xs)
    zz = np.concatenate([[0.0], zq])
    lo = np.concatenate([[0.0], xc - half])
    hi = np.concatenate([[0.0], xc + half])
    y = np.concatenate([[0.0], xc])
    gl, gr = zz[1:-1] - zz[:-2], zz[2:] - zz[1:-1]
    for _ in range(iters):
        # point i on the straight line between its neighbours (uneven spacing), then clamp
        mid = (y[:-2] * gr + y[2:] * gl) / (gl + gr)
        y[1:-1] = np.clip(0.5 * y[1:-1] + 0.5 * mid, lo[1:-1], hi[1:-1])
        y[-1] = xc[-1]
    return np.clip(np.interp(z, zz, y), x - half, x + half)


def point_at_arclength(x: np.ndarray, z: np.ndarray, L: float) -> tuple[float, float] | None:
    """Target at arc length L along an ordered path (near -> far), measured from the car (R1-P5,
    finding E): on a hairpin the point L away in a straight line can lie across the turn."""
    if x.size < 2:
        return None
    s = float(np.hypot(x[0], z[0])) + np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(z)))])
    if s[-1] <= L:
        return float(x[-1]), float(z[-1])
    i = int(np.searchsorted(s, L))
    if i == 0:
        return float(x[0]), float(z[0])
    f = (L - s[i - 1]) / max(1e-9, s[i] - s[i - 1])
    return float(x[i - 1] + f * (x[i] - x[i - 1])), float(z[i - 1] + f * (z[i] - z[i - 1]))


def point_at_distance(x: np.ndarray, z: np.ndarray, L: float) -> tuple[float, float] | None:
    d = np.hypot(x, z)
    order = np.argsort(d)
    x, z, d = x[order], z[order], d[order]
    if d.size < 2:
        return None
    if d[-1] <= L:
        return float(x[-1]), float(z[-1])
    i = int(np.searchsorted(d, L))
    if i == 0:
        return float(x[0]), float(z[0])
    f = (L - d[i - 1]) / max(1e-9, d[i] - d[i - 1])
    return float(x[i - 1] + f * (x[i] - x[i - 1])), float(z[i - 1] + f * (z[i] - z[i - 1]))


def fit_path(x: np.ndarray, z: np.ndarray) -> tuple[float, float, float]:
    """Quadratic x(z) = a + b z + c z² (rear-axle frame)."""
    if x.size >= 3:
        c, b, a = np.polyfit(z, x, 2)
    else:
        b, a = np.polyfit(z, x, 1)
        c = 0.0
    return float(a), float(b), float(c)
