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
from dataclasses import dataclass, field, replace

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
    understeer_right: float | None = None    # to the right, when it differs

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

    def _side_k(self, right: bool) -> float:
        return self.understeer_right if right and self.understeer_right is not None else self.understeer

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
        d = math.degrees(delta) * (1.0 + self._side_k(delta > 0) * v * v)
        return max(-1.0, min(1.0, d / self._side_deg(d > 0)))

    def delta_for(self, steering: float, v: float = 0.0) -> float:
        """Effective wheel angle (rad, + = right) for a normalized command at speed v."""
        d = math.radians(steering * self._side_deg(steering > 0))
        return d / (1.0 + self._side_k(steering > 0) * v * v)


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
    # the far end of a short, bent path must not overrule the side the dashes showed within
    # chain_memory_s (run 20261223_180515, 13.4 s: full left in a right bend)
    chain_side_lock: bool = False
    # > 0: a path that heads this far to one side within path_bend_m of the car is a turn to that
    # side. Measured along the path, so it also works when the line runs across the view, where the
    # fit x(z) of _far_turn is meaningless: the side was lost and the steering let go as soon as the
    # dashes left the view (run 20261223_184709, 3.7 s). Also switches the turn look-ahead on.
    path_bend_deg: float = 0.0
    path_bend_m: float = 0.20
    # > 0: look-ahead for turns towards the side that steers clearly less (from the vehicle model's
    # two locks, not a fixed side). The turn starts earlier, because the wide radius cannot make up
    # for a late start: the car drifted out of the left bend and met the next U-turn on its inside
    # line (run 20261223_184954, 11-16 s). A bend that way is also searched this far along the path.
    weak_turn_lookahead_m: float = 0.0
    # check turn_lookahead_max_off_m at the first path point 6 cm ahead ALONG the path. Without it
    # the point nearest to z = 6 cm is used, which in a U-turn can lie on the far leg and switches
    # the look-ahead off (run 20261223_183656, 6.5 s). Opt-in: it also changes the steering on the
    # easy track, whose profile was driven (3 laps) without it.
    turn_look_along_path: bool = False
    # > 0: a bend to the weak side counts from this heading on (else path_bend_deg)
    weak_bend_deg: float = 0.0
    # > 0: hold this measured speed on the straights by trimming the throttle. The same throttle gave
    # 0.12-0.21 m/s depending on the battery. The trim is learned only while driving straight and
    # kept in the turns (raising it there ran wide in left bends, simulator), and the supervisor's throttle cap still holds.
    speed_hold_mps: float = 0.0
    # Bend plan (owner, 2026-12-24: measure the bend, then compute steering and speed for it). The line's
    # curvature gives the steering (plus a correction for offset and heading), and the speed: as fast as
    # the steering lock still leaves a reserve at that radius, reached by braking in time. 0 = off.
    bend_plan: int = 0
    bend_v_max_mps: float = 0.20          # on straights
    # > bend_v_max_mps: speed where the line is straight (curvature over 10 cm below bend_straight_k), with
    # braking in time for whatever follows; bend_v_max_mps then holds for bends only (owner, 2026-12-24)
    bend_v_straight_mps: float = 0.0
    bend_straight_k: float = 1.2
    bend_v_min_mps: float = 0.10
    bend_reserve: float = 1.10            # curvature the lock must still reach / curvature of the line
    bend_a_lat: float = 0.5               # m/s2, ASSUMPTION
    bend_steer_lag_s: float = 0.17        # steering lag not in actuator_latency_s (measured 0.35 s with video)
    bend_window_m: float = 0.05           # curvature is averaged over this much line
    bend_fb_m: float = 0.12               # correction: as a pure pursuit with this look-ahead
    bend_trim_max: float = 0.05           # throttle found while driving, separately for bends
    bend_trim_ki: float = 0.25            # ... per (m/s) and second
    bend_kp: float = 0.05                 # throttle per (m/s) of speed error, at once (0.12 made the speed swing)
    bend_kp_up: float = 0.0               # > 0: instead of bend_kp while the car is slower than planned (leaving a bend)
    bend_trim_start: float = 0.0          # throttle correction to start with on straights ...
    bend_trim_start_bend: float = 0.0     # ... and in bends
    # > v_cap_mps: speed on straights (owner, 2026-12-24: faster without driving worse). Bends keep their
    # speed: the car may only go as fast as it can still slow down to v_cap_mps before the first bend
    # of the line in view, or before the end of the view. Needs confidence 1 and the car on its line.
    speed_straight_mps: float = 0.0
    bend_end_mps: float = 0.0             # > 0: speed the car must be able to reach at the end of the view (else bend_v_min_mps)
    # > 0: steer for the line averaged over this length: the car starts to turn earlier, passes a little inside
    # (about curvature * length^2 / 24) and needs less lock; the speed still follows the real line (owner, 2026-12-27)
    bend_early_m: float = 0.0
    # 1: the speed measured from the floor corrects the model's speed wherever it is used: how far the car moved since
    # the frame was taken, when the wheels react, extra lock against understeer. By the throttle alone a car with a weak
    # battery seems faster than it is and turns in too early, one with a full battery too late (simulator, 2026-12-27)
    measured_speed: int = 0
    # Turbo (owner, 2026-12-27): > 0 = drive the widest arc that keeps the car's side this far from the edge of the
    # road, and plan the speed for that arc instead of for the dashes. Replaces bend_early_m when the road width is known.
    turbo_margin_m: float = 0.0
    turbo_now_reserve: float = 1.0        # as bend_reserve, for the arc being steered right now
    turbo_early_max_m: float = 0.24       # longest averaging length
    turbo_car_half_m: float = 0.0158      # half the car's width (VERIFIED-USER 31.6 mm)
    # Straight push (owner, 2026-12-27): > 0 = top speed while ALL of the line in view is straight; from the first sign of
    # a bend the normal plan holds again
    push_top_mps: float = 0.0
    push_brake_mps2: float = 0.20         # slowing assumed for whatever comes after the end of the view
    push_reach_s: float = 0.25            # throttle so that the speed is reached in this time
    push_view_m: float = 0.25             # at least this much line in view
    push_max_deg: float = 12.0            # the line heads at most this far from the car's own heading
    push_ease_k: float = 0.0              # > 0: throttle taken off per (m/s) faster than planned (instead of bend_kp)
    # Smart Turbo (D-078, owner 2026-12-27): 1 = learn the lap while driving (track_map.py); from the third lap on every
    # place has its own speed, better after each clean pass. Without a map, or when it does not fit: as Turbo
    smart: int = 0
    smart_top_mps: float = 0.60
    smart_up: float = 0.06                # factor on Turbo's speed added at a place after a clean pass ...
    smart_down: float = 0.10              # ... and taken off after a wide one
    smart_steer_k: float = 40.0           # steering learnt per metre of repeated sideways error (1/m per m), each pass
    smart_steer_max: float = 4.0          # 1/m, at most
    smart_steer_keep: float = 1.0         # part kept from lap to lap
    smart_gain_max: float = 1.3
    # bolder planning on a lap that is known; 0 = as without the map (bend_a_lat, bend_reserve, bend_end_mps, ...)
    smart_a_lat: float = 0.0
    smart_reserve: float = 0.0
    smart_end_mps: float = 0.0
    smart_v_min_mps: float = 0.0
    smart_kp_up: float = 0.0
    smart_plan_react_s: float = 0.0       # instead of speed_react_s
    smart_brake_margin_m: float = 0.0     # instead of speed_brake_margin_m
    # > 0: once fully bold, wherever the car is slower than planned (leaving a bend) ask for the throttle that would close
    # the gap in this time; the plan itself already slows down for what follows
    smart_push_reach_s: float = 0.0
    smart_react_s: float = 0.20           # command to speed: use the place reached by then
    smart_min_throttle: float = 0.38      # easing off never goes below this (no throttle cuts, owner)
    # > 0: in a bend never steer less than the arc from the car to the line this far ahead. When the bend starts between
    # the car and the first dash in view, the correction for the car's own heading works against the bend
    # (runs 20261227_161947, _164336, _171003: 0.1-0.3 of the lock where 0.6-0.8 was needed)
    bend_arc_m: float = 0.0
    # > 0: steering to the right as measured from the drives (lock, loss of lock with speed) instead of the vehicle model's
    bend_right_lock_deg: float = 0.0
    bend_right_understeer: float = 0.0
    speed_bend_deg: float = 20.0          # the line's heading away from the car's: here the bend starts
    speed_brake_mps2: float = 0.10        # slowing down by less throttle only; ASSUMPTION
    speed_brake_margin_m: float = 0.08    # slowed down this far before the bend
    speed_react_s: float = 0.30           # video latency + actuator delay
    speed_hold_ki: float = 0.25           # throttle per (m/s) and second
    speed_hold_max_trim: float = 0.03
    # > 0: turn planning (owner's idea: know the turn before it leaves the view). Every frame the
    # turn at full lock is computed ahead with the car's radius, measured speed and delays; full lock
    # starts when starting later would bring the car closer than this to the outside of the line.
    # Measured on four real U-turns: at the one that failed it asks for the turn 0.5 s earlier.
    turn_plan_margin_m: float = 0.0
    turn_plan_deg: float = 60.0           # only for bends of at least this much
    # > 0: a planned turn that is under way goes on until less than this is left to turn (0 = until
    # turn_plan_deg). Half-way through a weak left bend the lock was eased to 0.87 while still running
    # wide: radius 0.30 instead of 0.19 m (run 20261224_153155, 16.0-17.3 s)
    turn_plan_keep_deg: float = 0.0
    # > 0: measured full-lock curvature (1/m) used by the planner instead of the vehicle model's. The
    # model turned tighter to the left than the car does, so left turns started late.
    turn_plan_k_left: float = 0.0
    turn_plan_k_right: float = 0.0
    turn_plan_weak_deg: float = 0.0       # > 0: turn_plan_deg for the side with the smaller curvature
    turn_plan_weak_margin_m: float = 0.0  # > 0: turn_plan_margin_m for that side
    # > 0: predict this long (s) instead of 2.2 s for the weak side. A left bend at the car's radius takes ~4 s, so its end
    # was never reached and the turn started ~6 cm late (run 20261224_154933)
    turn_plan_horizon_s: float = 0.0
    # > 0: can the car make the bend ahead (owner's idea)? Several start times and lane positions are
    # simulated with the measured steering; the best one has the smallest largest offset from the line in
    # the bend. If keeping to the line ends further off than this (m), the car keeps to the outside of the
    # bend first (up to turn_check_shift_m). For the weak side this also picks the moment of full lock.
    turn_check_m: float = 0.0
    turn_check_shift_m: float = 0.03
    # > 0: margin for a strong-side turn under way (else turn_plan_margin_m). Eased in the middle of a
    # U-turn the car drifted out and left it on the wrong side for the next bend (runs 20261224_153155 / 154933)
    turn_plan_hold_margin_m: float = 0.0
    # > 0: the line went out of view while it was more than this to the side AWAY from the next bend: steer
    # back towards the line, not into that bend (run 20261224_164426, leaving U-turn 1); 0 = off
    rejoin_off_m: float = 0.0
    rejoin_s: float = 0.6
    # > 0 (needs turn_check_m): a strong-side turn entered from more than this INSIDE its line also starts when
    # the check says so, at any distance (runs 20261224_170744 / 170959, U-turn 2: too early, then too late)
    turn_check_inside_m: float = 0.0
    # > 0: the car is (almost) standing although it should drive: raise the throttle slowly by up to this much
    stall_boost: float = 0.0
    stall_mps: float = 0.03
    stall_boost_per_s: float = 0.04
    turn_plan_reach_m: float = 0.08       # the line starts further than this on the other side: go to it
                                          # first, do not turn yet
    turn_plan_min_mps: float = 0.12       # the car slows at full lock and speeds up again before the next
                                          # turn: never plan with less than this
    turn_plan_from_deg: float = 30.0
    turn_plan_delay_s: float = 0.15       # command -> first motion seen in the video, PROVISIONAL (run
    turn_plan_tau_s: float = 0.20         # 20261224_141743) and the steering's own time constant
    turn_plan_lock_speed: float = 0.6     # speed at full lock / on the straight, PROVISIONAL
    # remembered road shape (LaneEstimate.memory_xz): 0 = ignore, 1 = follow it while the line is out
    # of view (instead of blind full lock), 2 = always follow it (seen part + remembered far part),
    # 3 = as 2 while dashes are in view, full lock when they are not: on real drives the remembered
    # path is good for ~1 s (1 cm) and then straightens the car too early (run 20261224_141414)
    memory_mode: int = 0
    memory_lookahead_m: float = 0.12    # target distance along that path (arc length)
    # > v_cap_mps: speed while the path in view is long and straight (faster on the straights, bends
    # at the normal speed); needs memory_mode 2
    memory_straight_mps: float = 0.0
    memory_straight_m: float = 0.22       # this much path must be known ...
    memory_straight_deg: float = 20.0     # ... and turn by less than this
    memory_weak_lookahead_m: float = 0.0  # > 0: ... while the next bend goes to the weaker steering side
    # > 0: look-ahead for exit_lookahead_s after a blind turn. The normal short one swung the car
    # back to the line too hard: 15 deg too far, right before a bend to the other (weak) side
    # (run 20261224_141743, 12-13 s)
    exit_lookahead_m: float = 0.0
    exit_lookahead_s: float = 1.5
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
        self._p_new: ControllerParams | None = None      # Smart Turbo: parameters while the lap is not known
        self.reset()

    # ------------------------------------------------------------------ state
    def reset(self) -> None:
        self._hist: deque[tuple[float, Command]] = deque(maxlen=512)
        self._last = Command.stop()
        self._t_last: float | None = None
        self._v_hat = 0.0
        self._good: tuple[float, np.ndarray, np.ndarray] | None = None   # t, x, z (rear axle frame at t)
        self._wide, self._wide_t = 0.0, -1e9      # wanted shift to the right (+) / left (-) before a bend
        self._check = None                        # diagnostics: (offset on the line, best offset, wait s, shift m)
        self._going, self._going_t = 0, -1e9      # side and time of the planned turn under way
        self._turn_dir = 0          # -1 left / +1 right: far end of the last good path bends away
        self._stall_t, self._boost = None, 0.0
        self._corner_t0: float | None = None
        self._travel: deque[tuple[float, float]] = deque(maxlen=20)
        self._trim = 0.0
        self._map = None
        if self.p.smart:
            from racelab.controllers.track_map import TrackMap, TrackMapParams
            self._map = TrackMap(TrackMapParams(up=self.p.smart_up, down=self.p.smart_down, steer_k=self.p.smart_steer_k,
                                                steer_max=self.p.smart_steer_max, steer_keep=self.p.smart_steer_keep,
                                                gain_max=self.p.smart_gain_max))
            self._p_new = self.p if self._p_new is None else self._p_new
            q = self._p_new
            bold = {"bend_a_lat": q.smart_a_lat, "bend_reserve": q.smart_reserve, "bend_end_mps": q.smart_end_mps,
                    "bend_v_min_mps": q.smart_v_min_mps, "bend_kp_up": q.smart_kp_up,
                    "speed_react_s": q.smart_plan_react_s, "speed_brake_margin_m": q.smart_brake_margin_m}
            self._bold = {k: v for k, v in bold.items() if v > 0}
            self._p_known, self._bold_now = q, 0.0
            self.p = q
        self._map_age = 0.0
        self._map_in: tuple[float, float] | None = None
        self._arc_len: float | None = None
        self._v_scale, self._scale_t = 1.0, None
        self._trims = [self.p.bend_trim_start if self.p.bend_plan else 0.0,
                       self.p.bend_trim_start_bend if self.p.bend_plan else 0.0]                           # bend_plan: straights, bends
        self._goals: deque[tuple[float, float]] = deque(maxlen=60)
        self._trim_slow = 0.0                              # as last learned at the normal speed
        self._goal: tuple[float, float] | None = None     # (time, speed the hold aims at)
        self._goal_seen, self._goal_t = self.p.speed_hold_mps, -1e9
        self._plan_out = self._plan_in = -1.0
        self._corner_end = -1e9     # last time a blind turn ended with a path in view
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
            v += (self._v_scale * m.speed_for(cmd.throttle, cmd.steering) - v) * min(1.0, h / m.speed_tau_s)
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
            v += (self._v_scale * m.speed_for(c_.throttle, c_.steering) - v) * min(1.0, h / m.speed_tau_s)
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
             road_grid: tuple | None = None, memory_xz: np.ndarray | None = None,
             travel_m: float | None = None, turned_rad: float | None = None) -> ControlOutput:
        if self._map is not None:
            if self._map.bold != self._bold_now:
                q, b = self._p_new, self._map.bold
                self._bold_now = b
                self._p_known = replace(q, **{k: getattr(q, k) + b * (v - getattr(q, k)) for k, v in self._bold.items()})
            self.p = self._p_known if self._map.ok else self._p_new
        if self.p.fsm:
            return self._step_fsm(x_cam, z_cam, confidence, t, frame_age_s, road_width)
        if self.p.lane_memory:
            return self._step_lane(x_cam, z_cam, confidence, t, frame_age_s, road_width, road_grid)
        p = self.p
        if p.bend_right_lock_deg > 0 and p.model.understeer_right is None:
            p.model = replace(p.model, steer_full_right_deg=p.bend_right_lock_deg, understeer_right=p.bend_right_understeer)
        m = p.model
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
        self._turn_look = self._arc_look = 0.0
        self._straight = False
        self._plan_out = self._plan_in = -1.0
        self._plan_side = 0            # diagnostics: side chosen by the turn planner this frame
        if travel_m is not None:
            self._note_travel(t_cap, travel_m)
            self._map_in = None if turned_rad is None else (travel_m, turned_rad)
            self._map_age = max(0.0, t - t_cap)
            self._bend_trim(t) if p.bend_plan else self._update_trim(t)
        mem = memory_xz if p.memory_mode > 0 and memory_xz is not None and len(memory_xz) >= 4 else None
        bend = self._path_bend(x, z_c) if p.path_bend_deg > 0 and confidence >= p.min_confidence else 0
        side = bend or (self._hint[0] if memo else 0)
        if confidence >= p.min_confidence and self._corner_t0 is not None:
            self._corner_end = t
        if p.exit_lookahead_m > 0 and t - self._corner_end <= p.exit_lookahead_s:
            self._turn_look = p.exit_lookahead_m
        look = p.turn_lookahead_m
        if side and p.weak_turn_lookahead_m > 0 and side == self._weak_side():
            look = max(look, p.weak_turn_lookahead_m)
        if side and look > 0 and x.size >= 3:
            ahead = np.nonzero(z_c >= 0.06)[0] if p.turn_look_along_path else np.zeros(0, int)
            k = int(ahead[0]) if ahead.size else int(np.argmin(np.abs(z_c - 0.06)))
            if side * float(x[k]) <= p.turn_lookahead_max_off_m:
                self._turn_look = look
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
        if mem is not None and p.memory_mode in (1, 2) and (confidence < p.min_confidence or x.size < 3):
            # the line is out of view: drive on along the remembered shape
            x, z = np.asarray(mem[:, 0], float), np.asarray(mem[:, 1], float) + m.camera_ahead_m
            status = "memory"
            d = self._path_bend(x, z - m.camera_ahead_m) if p.path_bend_deg > 0 else 0
            if d != 0:
                self._turn_dir, self._turn_t = d, t      # when the memory ends: finish the turn
                bend = d
            if self._corner_t0 is None:
                self._corner_t0 = t
            self._arc_look = self._memory_look(bend)
        elif confidence >= p.min_confidence and x.size >= 3 and not close:
            self._good = (t_cap, x, z)
            d = self._far_turn(x, z)
            if p.chain_side_lock and self._chain_dir != 0 and t - self._chain_t <= p.chain_memory_s \
                    and d == -self._chain_dir:
                d = self._chain_dir
            if self._hint is not None:
                d = self._hint[0]
                self._cue_t, self._cue_dir = t, d
                if memo:
                    self._chain_t, self._chain_dir = t, d
            if bend:
                d = bend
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
            if mem is not None and p.memory_mode >= 2:
                x, z = np.asarray(mem[:, 0], float), np.asarray(mem[:, 1], float) + m.camera_ahead_m
                self._arc_look = self._memory_look(
                    self._path_bend(x, z - m.camera_ahead_m) if p.path_bend_deg > 0 else bend)
                self._straight = p.memory_straight_mps > p.v_cap_mps and self._path_straight(x, z)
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
                cmd = Command(self._known_steer(float(self._rejoin_side(t) or self._turn_dir), t), max(p.corner_min_throttle, m.throttle_for(p.corner_speed_mps, 1.0)))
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
        x_plan, z_plan = x, z
        if p.turn_check_m > 0 and x.size >= 4:
            x, z = self._to_outside(x, z, t_cap)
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
        shape = self._bend_shape(x, z) if p.bend_plan and status == "ok" else None
        trim_k = self._note_map(shape if confidence >= 0.35 else None, x, z, v_now)
        if shape is not None:
            v_, xe, ze = v_now if p.measured_speed else max(v_now, self._ground_speed() or 0.0), x, z
            turbo = p.turbo_margin_m > 0 and bool(self._road_w)
            if turbo:
                xe, ze = self._widest_arc(x, z, shape)
            elif p.bend_early_m > 0:
                xe, ze = self._early_line(x, z, shape, p.bend_early_m)
            driven = self._bend_shape(xe, ze) or shape
            delta, kappa, target = self._bend_steer(xe, ze, v_, driven)
            if p.bend_arc_m > 0:
                kappa = self._bend_arc(x, z, v_, shape, kappa)
            delta = math.atan(m.wheelbase_m * (kappa + trim_k))    # the learnt part does not count for the speed
        else:
            delta, kappa, target = self._steer(x, z, v_now, t)
        v_plan = self._plan_speed(x, z, p.min_confidence if status == "memory" else confidence if status == "ok" else 0.0, status)
        if p.speed_straight_mps > p.v_cap_mps and status == "ok" and confidence >= 0.99 and v_plan >= p.v_cap_mps - 1e-6:
            v_plan = max(v_plan, self._approach_speed(x, z, v_now))
        if shape is not None and confidence >= 0.55:
            v_plan = self._bend_plan_speed(driven if turbo else shape, max(v_now, self._ground_speed() or 0.0))
            if turbo and abs(kappa) > 2.0:                 # off the line: no faster than the way back to it allows
                v_plan = min(v_plan, self.bend_speed(kappa, p.turbo_now_reserve))
        push = self._straight_push(shape, x, z, v_now) if shape is not None and confidence >= 0.75 else 0.0
        if push > v_plan:
            v_ref = self._v_s = push                           # no slow rise on a clear straight
            self._v_t = t
        else:
            push = 0.0
            v_ref = self._smooth_speed(v_plan, t)
        smart, eager = None, False
        if self._map is not None and shape is not None and turbo and confidence >= 0.55:
            smart = self._map.speed_gain(v_now * (self._map_age + p.smart_react_s))
        if smart is not None:                                  # Turbo's speed times what this place has shown to bear
            v_ref = max(p.bend_v_min_mps, min(max(v_ref, p.smart_top_mps), smart * v_ref))
            eager = p.smart_push_reach_s > 0 and self._map.bold >= 1.0
            push = push or (v_ref if smart > 1.02 or eager else 0.0)
        self._goals.append((t, v_ref))
        self._goal = (t, v_ref) if v_ref > p.v_cap_mps + 0.005 else (t, p.speed_hold_mps)
        if status == "memory":
            v_ref = p.corner_speed_mps
        elif self._straight:
            v_ref = p.memory_straight_mps
        # a faster car needs more lock for the same bend: use the speed it really has
        v_lock = max(v_ref, min(0.30, self._ground_speed() or 0.0)) if shape is not None else v_ref
        if shape is not None and p.measured_speed and self._ground_speed() is not None:
            v_lock = min(0.30, self._ground_speed())       # ... also when it is slower than planned (weak battery)
        st_ = m.steering_for(delta, v_lock)
        if p.turn_plan_margin_m > 0 and status in ("ok", "memory"):
            px, pz = (x_plan, z_plan) if memory_xz is None or len(memory_xz) < 4 else (
                np.asarray(memory_xz[:, 0], float), np.asarray(memory_xz[:, 1], float) + m.camera_ahead_m)
            side = self._turn_now(px, pz, t_cap)
            if side and self._against_view(side, x_cam, z_cam, confidence):
                side = 0                       # never turn against the bend that is in view
            self._plan_side = side
            if side:
                self._going, self._going_t = side, t_cap
                st_ = float(side)
                status = "turn" if status == "ok" else status      # "memory" keeps its safety time limit
                v_ref = min(v_ref, p.corner_speed_mps)
        v_thr = v_ref
        if push and v_now < v_ref:                             # first-order car: ask for more until it is there
            v_thr = v_now + (v_ref - v_now) * max(1.0, m.speed_tau_s / (p.smart_push_reach_s if eager else p.push_reach_s))
        cmd = Command(st_, m.throttle_for(v_thr, st_))
        if smart is not None and smart < 0.98 and v_now > v_ref + 0.02:      # ease off, but never cut the throttle
            v_thr = v_now + (v_ref - v_now) * max(1.0, m.speed_tau_s / p.push_reach_s)
            cmd = Command(st_, max(p.smart_min_throttle, m.throttle_for(max(0.01, v_thr), st_)))
        if self._plan_side:
            # as in a blind corner: never less than what moves the car at full lock
            cmd = Command(st_, max(cmd.throttle, p.corner_min_throttle, m.throttle_for(p.corner_speed_mps, 1.0)))
        out = self._shape(cmd, t)
        self._record(t, out)
        return ControlOutput(out, np.stack([x, z], 1), target, kappa, v_ref, status)

    def _bend_shape(self, x: np.ndarray, z: np.ndarray):
        """(arc length from the car, heading, curvature) every cm along the line; + = right."""
        s = self._arclen(x, z)
        n = int((s[-1] - s[0]) / 0.01) + 1
        if x.size < 4 or n < 8:
            return None
        q = s[0] + 0.01 * np.arange(n)
        half = min(0.02, 0.005 * (n - 1))
        a, b = np.clip(q - half, s[0], s[-1]), np.clip(q + half, s[0], s[-1])
        h = np.unwrap(np.arctan2(np.interp(b, s, x) - np.interp(a, s, x), np.interp(b, s, z) - np.interp(a, s, z)))
        w = max(2, int(round(self.p.bend_window_m / 0.01)))
        i = np.arange(n)
        lo, hi = np.clip(i - w // 2, 0, n - 1 - min(w, n - 1)), np.clip(i - w // 2, 0, n - 1 - min(w, n - 1)) + min(w, n - 1)
        return q, h, (h[hi] - h[lo]) / (0.01 * (hi - lo))

    def _bend_arc(self, x: np.ndarray, z: np.ndarray, v: float, shape, kappa: float) -> float:
        """``kappa``, or the sharper arc to the line ``bend_arc_m`` ahead of where the wheels react, if it leads into the bend."""
        q, h, _ = shape
        near = h[q <= q[0] + 0.15]
        turn = float(near[np.argmax(np.abs(near))])              # the way the line heads soon, seen from the car
        if abs(turn) < math.radians(25.0):
            return kappa
        z = z - v * self.p.bend_steer_lag_s
        d = np.hypot(x, z)
        i = np.nonzero((d >= self.p.bend_arc_m) & (z > 0))[0]
        if i.size == 0:
            return kappa
        arc = 2.0 * float(x[i[0]]) / float(d[i[0]]) ** 2
        return arc if arc * turn > 0 and arc * math.copysign(1.0, turn) > kappa * math.copysign(1.0, turn) else kappa

    def _known_steer(self, guess: float, t: float) -> float:
        """Line out of view: ``guess`` is full lock to the side of the last bend. Where the place is known and there
        is no sharp bend to that side around, steer for the road on the map instead."""
        if self._map is None:
            return guess
        v = self._v_at_time(t)
        k = self._map.bend(v * (self._map_age + self.p.actuator_latency_s))
        if k is None or self._map.bends_to(guess, ahead_m=0.10 + v * self._map_age):
            return guess
        return self.p.model.steering_for(math.atan(self.p.model.wheelbase_m * k), v)

    def track_state(self) -> str | None:
        """Smart Turbo: "learning", "known" or "lost" (driving as Turbo until the place is found again)."""
        return None if self._map is None else "learning" if not self._map.length else "known" if self._map.ok else "lost"

    def _note_map(self, shape, x: np.ndarray, z: np.ndarray, v_now: float) -> float:
        """Tell the map about this frame; returns the steering (1/m) learnt for this place."""
        if self._map is None or self._map_in is None:
            return 0.0
        e = None
        if shape is not None:                                  # the line beside the car, back along its first arc
            q, h, k = shape
            e = float(x[0] - z[0] * math.tan(max(-1.0, min(1.0, h[0] - 0.5 * k[0] * q[0]))))
        self._map.note(*self._map_in, e)
        self._map_in = None
        return self._map.steer_trim(v_now * (self._map_age + self.p.actuator_latency_s))

    def _straight_push(self, shape, x: np.ndarray, z: np.ndarray, v_now: float) -> float:
        """Speed for a line that is straight as far as it can be seen; 0 = not the case."""
        p = self.p
        q, h, _ = shape
        if (p.push_top_mps <= 0 or q[-1] < p.push_view_m or abs(self._last.steering) > 0.45
                or float(np.abs(h).max()) > math.radians(p.push_max_deg) or abs(float(x[0])) > 0.025):
            return 0.0
        d = max(0.0, float(q[-1]) - p.speed_brake_margin_m - p.speed_react_s * v_now)
        return min(p.push_top_mps, math.sqrt((p.bend_end_mps or p.bend_v_min_mps) ** 2 + 2 * p.push_brake_mps2 * d))

    def _widest_arc(self, x: np.ndarray, z: np.ndarray, shape) -> tuple[np.ndarray, np.ndarray]:
        """The line averaged over as much length as the road allows: the gentlest bend, so the fastest."""
        p = self.p
        room = max(0.0, 0.5 * float(self._road_w) - p.turbo_car_half_m - p.turbo_margin_m)
        L = p.turbo_early_max_m
        xe, ze = self._early_line(x, z, shape, L)
        off = float(np.hypot(xe[:, None] - x[None, :], ze[:, None] - z[None, :]).min(axis=1).max())
        if off > room:                                             # how far inside it runs grows with length^2
            L *= math.sqrt(room / off)
        self._arc_len = L if self._arc_len is None else self._arc_len + 0.3 * (L - self._arc_len)      # no jumps
        if self._arc_len < 0.02:
            return x, z
        return self._early_line(x, z, shape, self._arc_len)

    def _early_line(self, x: np.ndarray, z: np.ndarray, shape, length: float) -> tuple[np.ndarray, np.ndarray]:
        """The line averaged over ``length``. Towards the car it goes on with the bend it starts with."""
        q, h, k = shape
        n = max(1, int(round(length / 0.02)))
        s = self._arclen(x, z)
        X, Z = np.interp(q, s, x), np.interp(q, s, z)
        back = h[0] - k[0] * 0.01 * (np.arange(n) + 0.5)
        bx, bz = X[0] - 0.01 * np.cumsum(np.sin(back)), Z[0] - 0.01 * np.cumsum(np.cos(back))
        on = 0.01 * np.arange(1, n + 1)
        X = np.concatenate([bx[::-1], X, X[-1] + on * math.sin(h[-1])])
        Z = np.concatenate([bz[::-1], Z, Z[-1] + on * math.cos(h[-1])])
        w = np.ones(2 * n + 1) / (2 * n + 1)
        return np.convolve(X, w, "valid"), np.convolve(Z, w, "valid")

    def _bend_steer(self, x: np.ndarray, z: np.ndarray, v: float, shape) -> tuple[float, float, tuple]:
        p, m = self.p, self.p.model
        q, h, k = shape
        i = min(len(q) - 1, int(max(0.0, v * p.bend_steer_lag_s - q[0]) / 0.01))
        # where the line passes the car: back from its first point along a circle
        hc = float(h[0] - k[0] * q[0])
        e = float(x[0] - z[0] * math.tan(max(-1.0, min(1.0, h[0] - 0.5 * k[0] * q[0]))))
        fb = 2.0 * e / p.bend_fb_m ** 2 + 2.0 * hc / p.bend_fb_m
        kappa = float(k[i]) + max(-8.0, min(8.0, fb))
        s, j = self._arclen(x, z), min(len(q) - 1, i + 5)
        return math.atan(m.wheelbase_m * kappa), kappa, (float(np.interp(q[j], s, x)), float(np.interp(q[j], s, z)))

    def bend_speed(self, k: float, reserve: float | None = None) -> float:
        """Fastest speed for a line of curvature ``k`` (1/m, + = right)."""
        p, m = self.p, self.p.model
        a = abs(k)
        if a < 0.5:
            return p.bend_v_max_mps
        v = math.sqrt(p.bend_a_lat / a)
        need = math.degrees(math.atan(m.wheelbase_m * a * (reserve or p.bend_reserve)))
        spare = m._side_deg(k > 0) / need - 1.0                    # understeer uses it up with v^2
        us = m._side_k(k > 0)
        if us > 0:
            v = min(v, math.sqrt(max(0.0, spare) / us))
        return max(p.bend_v_min_mps, min(p.bend_v_max_mps, v))

    def _bend_plan_speed(self, shape, v_now: float) -> float:
        p = self.p
        q, _, k = shape
        d = np.maximum(0.0, q - p.speed_brake_margin_m - p.speed_react_s * v_now)
        lim = np.array([self.bend_speed(float(c)) for c in k])
        top = p.bend_v_max_mps
        if p.bend_v_straight_mps > top:
            top = p.bend_v_straight_mps
            wide = np.convolve(np.pad(k, 5, "edge"), np.ones(11) / 11, "valid")
            lim[np.abs(wide) < p.bend_straight_k] = top
            if abs(self._last.steering) > 0.45:              # still turning: speed up only after the bend
                lim[0] = min(float(lim[0]), p.bend_v_max_mps)
        v = float(np.sqrt(lim ** 2 + 2 * p.speed_brake_mps2 * d).min())
        # beyond the end of the view anything may come: be able to slow down to a right-angle bend
        end = math.sqrt((p.bend_end_mps or p.bend_v_min_mps) ** 2 + 2 * p.speed_brake_mps2 * float(d[-1]))
        return max(p.bend_v_min_mps, min(v, end, top))

    def _bend_trim(self, t: float) -> None:
        """Learn the throttle that holds the planned speed, separately for straights and bends."""
        p = self.p
        v = self._ground_speed()
        goal = next((g for tg, g in reversed(self._goals) if tg <= t - 0.4), None)      # the car needs time
        recent = [c for tc, c in self._hist if tc >= t - 0.5]
        if v is None or v < 0.03 or goal is None or not recent or min(c.throttle for c in recent) <= 0:
            return
        dt = min(0.2, self._travel[-1][0] - self._travel[-2][0])
        st = [abs(c.steering) for c in recent]
        i = 1 if min(st) > 0.3 else 0 if max(st) < 0.3 else None
        if i is not None:
            step = p.bend_trim_ki * (goal - v) * dt
            for j, share in ((i, 1.0), (1 - i, 0.5)):              # a fuller battery shows in both
                self._trims[j] = max(-p.bend_trim_max, min(p.bend_trim_max, self._trims[j] + share * step))

    def _approach_speed(self, x: np.ndarray, z: np.ndarray, v_now: float) -> float:
        """Highest speed from which the car still slows down to ``v_cap_mps`` before the next bend."""
        p = self.p
        s = self._arclen(x, z)
        L = float(s[-1] - s[0])
        if x.size < 4 or L < 0.08 or abs(float(x[int(np.argmin(np.hypot(x, z)))])) > 0.03:
            return 0.0
        e = np.arange(0.04, L + 1e-9, 0.01)                 # headings over 4 cm of line
        dx = np.interp(s[0] + e, s, x) - np.interp(s[0] + e - 0.04, s, x)
        dz = np.interp(s[0] + e, s, z) - np.interp(s[0] + e - 0.04, s, z)
        bend = np.nonzero(np.abs(np.degrees(np.arctan2(dx, dz))) >= p.speed_bend_deg)[0]
        d = float(np.hypot(x[0], z[0])) + (float(e[bend[0]]) - 0.04 if bend.size else L)
        v = self._ground_speed()
        d -= p.speed_brake_margin_m + p.speed_react_s * max(v_now, v or 0.0)
        return min(p.speed_straight_mps, math.sqrt(p.v_cap_mps ** 2 + 2 * p.speed_brake_mps2 * max(0.0, d)))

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

    def _rejoin_side(self, t: float) -> int:
        """Side of the line seen last, if it is well off on the side away from the remembered bend."""
        p = self.p
        if p.rejoin_off_m <= 0 or self._good is None or t - self._good[0] > p.rejoin_s + p.video_latency_s:
            return 0
        x, z = self._transform(self._good[1], self._good[2], self._predict_motion(self._good[0], t))
        off = float(x[int(np.argmin(np.hypot(x, z)))])
        return (1 if off > 0 else -1) if -off * self._turn_dir > p.rejoin_off_m else 0

    def _path_bend(self, x: np.ndarray, z: np.ndarray) -> int:
        """-1/+1 if the path (ordered from the car) heads ``path_bend_deg`` or more to the left/right
        somewhere in its first ``path_bend_m``; else 0. Headings are over 4 cm of path."""
        ok = np.isfinite(x) & np.isfinite(z)
        x, z = x[ok], z[ok]
        if x.size < 3:
            return 0
        s = np.r_[0.0, np.cumsum(np.hypot(np.diff(x), np.diff(z)))]
        reach = max(self.p.path_bend_m, self.p.weak_turn_lookahead_m)
        e = np.arange(0.04, min(float(s[-1]), reach) + 1e-9, 0.01)
        if not e.size:
            return 0
        dx = np.interp(e, s, x) - np.interp(e - 0.04, s, x)
        dz = np.interp(e, s, z) - np.interp(e - 0.04, s, z)
        h = np.degrees(np.arctan2(dx, dz))
        weak = self._weak_side()
        lim = np.where(np.sign(h) == weak, self.p.weak_bend_deg or self.p.path_bend_deg, self.p.path_bend_deg)
        i = np.nonzero(np.abs(h) >= lim)[0]
        if not i.size:
            return 0
        side = 1 if h[i[0]] > 0 else -1
        if e[i[0]] > self.p.path_bend_m and side != self._weak_side():
            return 0
        return side

    def _note_travel(self, t: float, s: float) -> None:
        if self._travel and (t <= self._travel[-1][0] or s < self._travel[-1][1]):
            self._travel.clear()
        self._travel.append((t, s))
        if self.p.measured_speed:
            self._scale_speed()

    def _update_trim(self, t: float) -> None:
        p = self.p
        if p.speed_hold_mps <= 0 or len(self._travel) < 2:
            return
        dt = min(0.2, self._travel[-1][0] - self._travel[-2][0])
        recent = [c for tc, c in self._hist if tc >= t - 0.8]
        v = self._ground_speed()
        lim = p.speed_hold_max_trim
        goal = self._goal[1] if p.speed_straight_mps > 0 and self._goal else p.speed_hold_mps
        if abs(goal - self._goal_seen) > 0.02:
            self._goal_seen, self._goal_t = goal, t           # the car needs time to reach a new speed
        if t - self._goal_t < 0.8:
            return
        if v is None or v < 0.05 or not recent or self._hist[0][0] > t - 0.8:
            return
        if min(c.throttle for c in recent) <= 0 or max(abs(c.steering) for c in recent) > 0.45:
            return                                          # not steady: starting, stopped or turning
        self._trim = max(-lim, min(lim, self._trim + p.speed_hold_ki * (goal - v) * dt))
        if goal <= p.speed_hold_mps + 0.005:
            self._trim_slow = self._trim

    def _scale_speed(self) -> None:
        """Real speed / model speed, slowly followed; both over the same stretch of time."""
        v = self._ground_speed()
        if v is None:
            return
        a, b = self._travel[0][0], self._travel[-1][0]
        model = float(np.mean([self._v_at_time(a + f * (b - a)) for f in (0.0, 0.5, 1.0)]))
        if v < 0.05 or model < 0.05:                       # starting, stopping or stuck: says nothing about the model
            return
        want = max(0.4, min(2.0, self._v_scale * v / model))
        self._v_scale += min(1.0, (b - self._scale_t) / 0.4 if self._scale_t is not None else 0.0) * (want - self._v_scale)
        self._scale_t = b

    def _ground_speed(self) -> float | None:
        q = self._travel
        if len(q) < 5 or q[-1][0] - q[0][0] < 0.12:
            return None
        return (q[-1][1] - q[0][1]) / (q[-1][0] - q[0][0])

    def _turn_now(self, x: np.ndarray, z: np.ndarray, t_cap: float) -> int:
        """+1 / -1: full lock must start now to follow the bend ahead; 0 = not yet, or no bend."""
        p, m = self.p, self.p.model
        if x.size < 4:
            return 0
        s = self._arclen(x, z)
        L = s[-1] - s[0]
        n = int(L / 0.01) + 1
        if n < 6:
            return 0
        q = s[0] + np.linspace(0.0, L, n)
        P = np.stack([np.interp(q, s, x), np.interp(q, s, z)], 1)
        d = P[2:] - P[:-2]
        U = d / np.maximum(np.hypot(*d.T), 1e-9)[:, None]
        h = np.unwrap(np.arctan2(U[:, 0], U[:, 1]))
        v = self._ground_speed()
        v = float(np.clip(v if v is not None else self._v_at_time(t_cap), p.turn_plan_min_mps, 0.5))
        k_side = {sg: abs(math.tan(m.delta_for(float(sg), v))) / m.wheelbase_m for sg in (1, -1)}
        k_side = {1: p.turn_plan_k_right or k_side[1], -1: p.turn_plan_k_left or k_side[-1]}
        weak = -1 if k_side[-1] < k_side[1] else 1
        far = np.abs(h) >= math.radians(p.turn_plan_deg)
        if p.turn_plan_weak_deg > 0:
            far |= weak * h >= math.radians(p.turn_plan_weak_deg)
        far = np.nonzero(far)[0]
        going = self._going if 0 <= t_cap - self._going_t < 0.3 else 0
        if not far.size and going and p.turn_plan_keep_deg > 0:
            far = np.nonzero(going * h >= math.radians(p.turn_plan_keep_deg))[0]
        if not far.size:
            return 0
        side = 1 if h[far[0]] > 0 else -1
        inside = side != weak and p.turn_check_m > 0 < p.turn_check_inside_m < -side * P[0, 0]
        if side * P[0, 0] < -p.turn_plan_reach_m and not (inside or (p.turn_check_m > 0 and side == weak)):
            return 0
        # only the bend counts: an offset on the straight before it is not running wide
        j0 = int(np.nonzero(side * h >= math.radians(p.turn_plan_from_deg))[0][0])
        # wheels at the time of the frame, then the commands still under way, then full lock
        hist = [(tc, c.steering) for tc, c in self._hist]
        cmd_at = lambda ts: next((c for tc, c in reversed(hist) if tc <= ts), 0.0)      # noqa: E731
        dt, wheel = 0.02, 0.0
        a = 1.0 - math.exp(-dt / max(1e-3, p.turn_plan_tau_s))
        # delays count from the frame as seen (video latency included), hence the video shift
        lag = p.turn_plan_delay_s - p.video_latency_s
        for i in range(30, 0, -1):
            wheel += (cmd_at(t_cap - i * dt - lag) - wheel) * a
        t_new, wheel0 = p.turn_plan_delay_s, wheel
        cx = cz = yaw = 0.0
        out = inn = -1.0
        long = p.turn_plan_horizon_s > 0 and side == weak
        for i in range(int(round(p.turn_plan_horizon_s / dt)) if long else 110):
            tt = i * dt
            c = float(side) if tt >= t_new else cmd_at(t_cap + tt - lag)
            wheel += (c - wheel) * a
            vv = v * (1.0 - (1.0 - p.turn_plan_lock_speed) * abs(wheel))
            yaw += vv * wheel * k_side[1 if wheel > 0 else -1] * dt
            cx += vv * math.sin(yaw) * dt
            cz += vv * math.cos(yaw) * dt
            if side * yaw > math.radians(150):
                break
            if i % 3 == 0:
                w = P[1:-1] - (cx, cz)
                j = int(np.argmin((w ** 2).sum(1)))
                if j0 <= j < len(w) - 1 and j > 0:
                    lat = -(U[j, 1] * w[j, 0] - U[j, 0] * w[j, 1])       # + = car right of the line
                    out, inn = max(out, -side * lat), max(inn, side * lat)
        self._plan_out, self._plan_in = out, inn
        if p.turn_check_m > 0 and going != side:
            now = self._check_turn(P[1:-1], U, j0, side, v, k_side, wheel0, cmd_at, t_cap, lag)
            if side == weak and now is not None:
                return side if now else 0
            if inside and now is False:
                return 0                       # the check may only delay a strong-side turn, never bring it forward
        elif p.turn_check_m > 0 and side == weak:
            return side if out > -1.0 and out >= inn - 0.03 else 0       # under way: until clearly inside
        margin = p.turn_plan_weak_margin_m if side == weak and p.turn_plan_weak_margin_m > 0 else p.turn_plan_margin_m
        if going == side and side != weak and p.turn_plan_hold_margin_m > 0:
            margin = p.turn_plan_hold_margin_m
        return side if out >= -margin else 0

    def _check_turn(self, P, U, j0, side, v, k_side, wheel0, cmd_at, t_cap, lag) -> bool | None:
        """Simulate starting full lock after different waits, meanwhile on the line or to its outside.
        Sets the wanted shift; returns True when full lock should start now (None: cannot tell)."""
        p = self.p
        waits, shifts = np.array([0.0, 0.15, 0.3, 0.5, 0.75, 1.1, 1.6]), np.array([0.0, p.turn_check_shift_m])
        W, E = (a.ravel() for a in np.meshgrid(waits, shifts))
        n, dt, look = len(W), 0.04, max(p.memory_lookahead_m, 0.08)
        a = 1.0 - math.exp(-dt / max(1e-3, p.turn_plan_tau_s))
        ks = np.array([k_side[-1], k_side[1]])
        ds = float(np.hypot(*(P[1] - P[0])))
        ahead = max(1, int(round(look / ds)))
        N = np.stack([U[:, 1], -U[:, 0]], 1)                      # unit normals to the right of the line
        k = np.arange(n)
        X, Z, yaw, wh = (np.full(n, q) for q in (0.0, 0.0, 0.0, wheel0))
        out, inn, cmd = np.full(n, -1.0), np.full(n, -1.0), np.zeros(n)
        t_end = p.turn_plan_horizon_s if p.turn_plan_horizon_s > 0 else 2.2
        for i in range(int(t_end / dt)):
            tt = i * dt
            alive = side * yaw <= math.radians(150)
            if not alive.any():
                break
            if i % 2 == 0:
                w = P[None] - np.stack([X, Z], 1)[:, None]
                j = np.argmin((w ** 2).sum(2), 1)
                lat = -(U[j, 1] * w[k, j, 0] - U[j, 0] * w[k, j, 1])
                lat0 = lat[0] if i == 0 else lat0
                ok = alive & (j >= j0) & (j < len(P) - 1) & (j > 0)
                out = np.where(ok, np.maximum(out, -side * lat), out)
                inn = np.where(ok, np.maximum(inn, side * lat), inn)
                g = np.minimum(j + ahead, len(P) - 1)
                q = P[g] - side * E[:, None] * N[g] - np.stack([X, Z], 1)
                xr = np.cos(yaw) * q[:, 0] - np.sin(yaw) * q[:, 1]
                kap = 2 * xr / np.maximum((q ** 2).sum(1), 1e-6)
                cmd = np.clip(kap / np.where(kap > 0, ks[1], ks[0]), -1.0, 1.0)
            if tt < p.turn_plan_delay_s:
                c = np.full(n, cmd_at(t_cap + tt - lag))
            else:
                lock = tt >= p.turn_plan_delay_s + W
                if k_side[side] > k_side[-side]:                  # strong side: need not be held to the end
                    lock &= side * lat < 0.01
                c = np.where(lock, float(side), cmd)
            wh += (c - wh) * a
            vv = v * (1.0 - (1.0 - p.turn_plan_lock_speed) * np.abs(wh))
            yaw += vv * wh * np.where(wh > 0, ks[1], ks[0]) * dt
            X += vv * np.sin(yaw) * dt
            Z += vv * np.cos(yaw) * dt
        cost = np.where(out > -1.0, np.maximum(out, inn), 9.0)
        on, off = cost[:len(waits)], cost[len(waits):]          # on the line, to its outside
        if on.min() > 1.0 and off.min() > 1.0:
            return None
        b = int(np.argmin(cost))
        wide = on.min() > p.turn_check_m and off.min() < on.min() - 0.002
        self._wide, self._wide_t = (-side * p.turn_check_shift_m if wide else 0.0), t_cap
        self._check = (float(on.min()), float(cost.min()), float(W[b]), float(E[b]))
        if k_side[side] > k_side[-side] and side * lat0 > 0.01:
            # inside the line the simulated lock waits for the line anyway: start only if that is clearly better
            return bool(cost[W == 0].min() < cost[W == waits[-1]].min() - 0.002)
        # start now unless waiting is clearly better
        return bool(cost[W == 0].min() <= cost.min() + 0.002)

    def _to_outside(self, x: np.ndarray, z: np.ndarray, t_cap: float) -> tuple[np.ndarray, np.ndarray]:
        """The path moved sideways by the shift _check_turn asked for a moment ago."""
        if self._wide == 0.0 or not 0 <= t_cap - self._wide_t < 0.3:
            return x, z
        dx, dz = np.gradient(x), np.gradient(z)
        n = np.maximum(np.hypot(dx, dz), 1e-9)
        return x + self._wide * dz / n, z - self._wide * dx / n

    def _against_view(self, side: int, x_cam, z_cam, confidence: float) -> bool:
        """True when the detector's own path (what the camera sees now) first bends >= 30 deg the
        other way, or, with no path in view, the turn being finished goes the other way."""
        x, z = np.asarray(x_cam, float), np.asarray(z_cam, float)
        ok = np.isfinite(x) & np.isfinite(z)
        if confidence < self.p.min_confidence or ok.sum() < 3:
            return self._turn_dir == -side
        s = self._arclen(x[ok], z[ok])
        q = np.arange(s[0], s[-1], 0.02)
        if q.size < 3:
            return self._turn_dir == -side
        h = np.degrees(np.arctan2(np.diff(np.interp(q, s, x[ok])), np.diff(np.interp(q, s, z[ok]))))
        bent = np.nonzero(np.abs(h) >= 30.0)[0]
        return bool(bent.size and np.sign(h[bent[0]]) == -side)

    def _path_straight(self, x: np.ndarray, z: np.ndarray) -> bool:
        s = self._arclen(x, z)
        if s[-1] < self.p.memory_straight_m:
            return False
        q = np.linspace(0.0, self.p.memory_straight_m, 6)
        h = np.degrees(np.arctan2(np.diff(np.interp(q, s, x)), np.diff(np.interp(q, s, z))))
        return float(np.abs(h).max()) < self.p.memory_straight_deg

    def _memory_look(self, bend: int) -> float:
        p = self.p
        if p.memory_weak_lookahead_m > 0 and bend != 0 and bend == self._weak_side():
            return max(p.memory_lookahead_m, p.memory_weak_lookahead_m)
        return p.memory_lookahead_m

    def _weak_side(self) -> int:
        """-1/+1: the side whose steering lock is clearly (20 %) smaller; 0 if they are alike."""
        left, right = self.p.model._side_deg(False), self.p.model._side_deg(True)
        if left < 0.8 * right:
            return -1
        return 1 if right < 0.8 * left else 0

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
        # a trim downwards, learned on the straight, would stop the car at full lock (more friction)
        trim = self._trim
        if self.p.bend_plan:
            w = max(0.0, min(1.0, (abs(cmd.steering) - 0.15) / 0.25))
            trim = (1.0 - w) * self._trims[0] + w * self._trims[1]
            v = self._ground_speed()
            if v is not None and v >= 0.05 and self._goals and t - self._goals[-1][0] < 0.3:
                miss = max(-0.15, min(0.15, self._goals[-1][1] - v))
                k = self.p.bend_kp_up if miss > 0 else self.p.push_ease_k
                trim += (k if k > 0 else self.p.bend_kp) * miss
        if self.p.speed_straight_mps > 0 and self._goal and self._goal[1] <= self.p.speed_hold_mps + 0.005:
            trim = min(trim, max(0.0, self._trim_slow))    # throttle added on a fast straight stays there
        if abs(cmd.steering) >= 0.8:
            trim = max(0.0, trim)
        if self.p.stall_boost > 0:
            trim += self._stall(cmd, t)
        if trim and cmd.throttle > 0:
            cmd = Command(cmd.steering, max(0.0, min(1.0, cmd.throttle + trim)))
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

    def _stall(self, cmd: Command, t: float) -> float:
        """Extra throttle while the car hardly moves; goes back down once it drives."""
        p = self.p
        v = self._ground_speed()
        dt = 0.0 if self._t_last is None else min(0.2, max(0.0, t - self._t_last))
        if cmd.throttle <= 0 or v is None:
            self._stall_t, self._boost = None, 0.0           # stopped, or no idea of the speed: nothing extra
            return 0.0
        if v >= p.stall_mps:
            self._stall_t = None
            self._boost = max(0.0, self._boost - 5 * p.stall_boost_per_s * dt)     # quickly: too fast runs wide
        else:
            self._stall_t = t if self._stall_t is None else self._stall_t
            if t - self._stall_t > 0.5:                      # not the normal start or a short dip
                self._boost = min(p.stall_boost, self._boost + p.stall_boost_per_s * dt)
        return self._boost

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
