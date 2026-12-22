"""Small-car kinematic bicycle model with actuator dynamics (rear-axle reference).

Every parameter carries a status in ``VehicleParams.status``; only the wheelbase and the
footprint are owner measurements. Steering limits are NOT hard-coded: the normalized
command maps to an angle through separate left/right full-scale values (asymmetry is a
parameter, randomised in robustness tests).
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

from racelab.core.types import Command


@dataclass
class VehicleParams:
    wheelbase: float = 0.0416
    length: float = 0.0656
    width: float = 0.0316
    rear_overhang: float = 0.012        # rear axle -> rear bumper
    steer_full_left_deg: float = 25.0   # |delta| at steering = -1
    steer_full_right_deg: float = 25.0  # |delta| at steering = +1
    steer_offset_deg: float = 0.0       # trim error (+ = drifts right)
    steer_tau: float = 0.04             # first-order servo lag (s)
    steer_rate_max: float = 8.0         # rad/s
    v_max: float = 0.83                 # m/s at throttle 1
    throttle_dead_zone: float = 0.08    # normalized throttle below which the car stands
    throttle_dead_zone_lock: float | None = None   # the same at full lock (tyre scrub); linear in |steer|
    speed_tau_up: float = 0.25          # s
    speed_tau_down: float = 0.12        # s (drag + motor braking)
    understeer: float = 0.4             # delta_eff = delta / (1 + K v²)
    actuator_latency: float = 0.03      # s, command -> actuator (Wi-Fi + firmware)
    status: dict = field(default_factory=lambda: {
        "wheelbase/length/width": "VERIFIED-USER",
        "rear_overhang": "ASSUMPTION",
        "steer_full_*_deg": "PROVISIONAL (owner video: -8..+25 deg change; not limits)",
        "steer_tau/steer_rate_max": "ASSUMPTION",
        "v_max": "MANUFACTURER (~3 km/h)",
        "throttle_dead_zone/speed_tau/understeer": "ASSUMPTION",
        "actuator_latency": "ASSUMPTION (to be measured, M1 stand test)",
    })


def xk6401_measured(left_lock_deg: float = 18.0) -> VehicleParams:
    """The real car on the pink mat (2026-12-22), SI units (recovery R1).

    Sources: overhead floor video with a ruler (HARDWARE_FACTS 5.1), the owner's manual laps
    (``recordings/races/20261222_213446_car``, lap 2.96 m in 19.7 s) and the autonomous runs, all
    with ``--throttle-raw-max 170`` and steering centre raw 108. Yaw rates are image angles (do
    not depend on the camera height); speeds from dash motion were re-scaled to the measured lens
    height (x1.531). PROVISIONAL throughout.

    ``left_lock_deg``: the two left-lock estimates disagree - overhead low-speed arcs R_rear
    0.19-0.22 m give ~12 deg, the pink-mat yaw-rate ratio (37 vs 56 deg/s, same runs) gives
    ~18 deg. Feasibility checks should use both (KI-43).
    """
    return VehicleParams(
        wheelbase=0.0416, length=0.0656, width=0.0316, rear_overhang=0.012,
        # right: overhead arcs R_rear 0.07-0.09 m at crawl -> ~27 deg; the manual U-turns
        # (~41 deg/s at lock, throttle 0.5) fit with the understeer below
        steer_full_left_deg=left_lock_deg, steer_full_right_deg=27.0,
        steer_offset_deg=0.0,                 # centre raw 108 drives straight
        v_max=1.54,                           # linear fit through ~0.18 m/s at throttle 0.47; valid <~0.55 only
        throttle_dead_zone=0.40,              # moves at 0.44 on a straight (live runs)
        throttle_dead_zone_lock=0.47,         # stalled at 0.46 at full lock once, moves at 0.5
        understeer=30.0,                      # s^2/m^2: right R ~0.08 m crawling, ~0.15 m at ~0.18 m/s
        actuator_latency=0.03,
        status={
            "geometry": "VERIFIED-USER",
            "steer_full_right_deg": "PROVISIONAL: overhead arcs; U-turn yaw rate fits",
            "steer_full_left_deg": "UNKNOWN between ~12 (overhead arcs) and ~18 (yaw-rate ratio)",
            "v_max/dead zones": "PROVISIONAL: dash-motion speed 0.15-0.21 m/s at 0.44-0.5, stall at 0.46 at lock",
            "understeer": "PROVISIONAL: crawl vs racing-speed turn radius",
        })


@dataclass
class VehicleState:
    x: float = 0.0       # rear axle, world (m)
    y: float = 0.0
    yaw: float = 0.0     # rad, CCW from +X
    v: float = 0.0       # m/s forward
    delta: float = 0.0   # rad, + = right (front wheels)


class Vehicle:
    def __init__(self, params: VehicleParams | None = None) -> None:
        self.p = params or VehicleParams()
        self.state = VehicleState()
        self.t = 0.0
        self._cmd_queue: deque[tuple[float, Command]] = deque(maxlen=10_000)
        self._applied = Command.stop()

    def reset(self, x: float, y: float, yaw: float, v: float = 0.0) -> None:
        self.state = VehicleState(x, y, yaw, v, 0.0)
        self.t = 0.0
        self._cmd_queue.clear()
        self._applied = Command.stop()

    def command(self, cmd: Command) -> None:
        """Submit a command at the current sim time; it acts after ``actuator_latency``."""
        self._cmd_queue.append((self.t, cmd))

    def steer_angle(self, s: float) -> float:
        p = self.p
        s = max(-1.0, min(1.0, s))
        full = p.steer_full_right_deg if s >= 0 else p.steer_full_left_deg
        return math.radians(s * full + p.steer_offset_deg)

    def step(self, dt: float) -> VehicleState:
        p, st = self.p, self.state
        while self._cmd_queue and self._cmd_queue[0][0] <= self.t - p.actuator_latency + 1e-12:
            self._applied = self._cmd_queue.popleft()[1]
        cmd = self._applied
        if not cmd.is_finite():
            cmd = Command.stop()
        # steering servo: first-order lag with rate limit
        target = self.steer_angle(cmd.steering)
        rate = (target - st.delta) / max(p.steer_tau, 1e-6)
        rate = max(-p.steer_rate_max, min(p.steer_rate_max, rate))
        st.delta += rate * dt
        # speed: dead-zone then first-order towards the commanded speed
        thr = max(0.0, min(1.0, cmd.throttle))
        dz = p.throttle_dead_zone
        if p.throttle_dead_zone_lock is not None:
            dz += (p.throttle_dead_zone_lock - dz) * min(1.0, abs(cmd.steering))
        v_target = 0.0 if thr <= dz else p.v_max * (thr - dz) / (1 - p.throttle_dead_zone)
        tau = p.speed_tau_up if v_target > st.v else p.speed_tau_down
        st.v += (v_target - st.v) * min(1.0, dt / tau)
        # kinematic bicycle (delta + = right turn = negative yaw rate)
        d_eff = st.delta / (1.0 + p.understeer * st.v * st.v)
        st.x += st.v * math.cos(st.yaw) * dt
        st.y += st.v * math.sin(st.yaw) * dt
        st.yaw -= st.v / p.wheelbase * math.tan(d_eff) * dt
        self.t += dt
        return st

    def footprint(self) -> list[tuple[float, float]]:
        """World coordinates of the 4 body corners."""
        p, st = self.p, self.state
        c, s = math.cos(st.yaw), math.sin(st.yaw)
        back, front = -p.rear_overhang, p.length - p.rear_overhang
        out = []
        for lon in (back, front):
            for lat in (-p.width / 2, p.width / 2):
                # lat + = right: right vector = (sin, -cos)
                out.append((st.x + lon * c + lat * s, st.y + lon * s - lat * c))
        return out
