"""What the measured car can do (D-067): minimum radius per side AND speed, steering lag, body.

All numbers come from the ``draw_drive`` profile; nothing about the car is hard-coded here.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, fields
from pathlib import Path

import numpy as np

from racelab.drawdrive.path import Pose
from racelab.simulation.vehicle import VehicleParams

DEFAULT_PROFILE = "configs/profiles/draw_drive.json"


@dataclass(frozen=True)
class DrawParams:
    area_m: tuple[float, float] = (1.5, 0.8)
    v_min_mps: float = 0.12
    v_cap_mps: float = 0.12
    radius_margin: float = 1.2          # green needs this many times the minimum radius
    body_margin_m: float = 0.02
    start_pos_tol_m: float = 0.015
    start_heading_tol_deg: float = 10.0
    min_length_m: float = 0.10
    accel_mps2: float = 0.30
    brake_mps2: float = 0.09
    max_path_error_m: float = 0.03      # simulated drive further from the path than this = missed
    overhead_latency_s: float = 0.15


@dataclass(frozen=True)
class CarLimits:
    vehicle: VehicleParams
    params: DrawParams

    @classmethod
    def load(cls, profile: str | Path = DEFAULT_PROFILE) -> "CarLimits":
        from racelab.profile import Profile
        p = Profile.load(profile)
        d = p.data.get("draw_drive", {})
        known = {f.name for f in fields(DrawParams)}
        unknown = set(d) - known - {"status"}
        if unknown:
            raise ValueError(f"unknown draw_drive keys in profile: {sorted(unknown)}")
        kw = {k: (tuple(v) if isinstance(v, list) else v) for k, v in d.items() if k in known}
        return cls(p.vehicle_params(), DrawParams(**kw))

    # ------------------------------------------------------------------ steering
    def _lock_rad(self, left: bool) -> float:
        v = self.vehicle
        deg = v.steer_full_left_deg - v.steer_offset_deg if left else v.steer_full_right_deg + v.steer_offset_deg
        return math.radians(deg)

    def max_curvature(self, left: bool, v: float) -> float:
        """Tightest curvature (1/m, positive) at speed v: understeer shrinks the lock."""
        vp = self.vehicle
        return math.tan(self._lock_rad(left) / (1.0 + vp.understeer * v * v)) / vp.wheelbase

    def min_radius(self, left: bool, v: float | None = None) -> float:
        return 1.0 / self.max_curvature(left, self.params.v_min_mps if v is None else v)

    def curve_speed(self, kappa: np.ndarray, margin: float) -> np.ndarray:
        """Fastest speed at which the lock still covers ``margin`` x the needed wheel angle."""
        vp = self.vehicle
        k = np.asarray(kappa, float)
        need = np.arctan(vp.wheelbase * np.abs(k)) * margin
        lock = np.where(k > 0, self._lock_rad(True), self._lock_rad(False))
        with np.errstate(divide="ignore"):
            q = np.where(need > 1e-9, lock / np.maximum(need, 1e-9) - 1.0, np.inf)
        return np.sqrt(np.maximum(0.0, q) / max(vp.understeer, 1e-9))

    @property
    def lag_s(self) -> float:
        return self.vehicle.steer_tau

    # ------------------------------------------------------------------ body
    def corners(self, x, y, yaw) -> np.ndarray:
        """(N,4,2) body corners for rear-axle poses."""
        vp = self.vehicle
        x, y, yaw = (np.atleast_1d(np.asarray(v, float)) for v in (x, y, yaw))
        lon = np.array([-vp.rear_overhang, -vp.rear_overhang, vp.length - vp.rear_overhang, vp.length - vp.rear_overhang])
        lat = np.array([-1.0, 1.0, 1.0, -1.0]) * vp.width / 2         # + = left
        c, s = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
        return np.stack([x[:, None] + lon * c - lat * s, y[:, None] + lon * s + lat * c], axis=-1)

    def room(self, x, y, yaw, area: tuple[float, float]) -> np.ndarray:
        """Distance of the nearest body corner to the edge of the area (negative = outside)."""
        c = self.corners(x, y, yaw)
        w, h = area
        return np.minimum.reduce([c[..., 0], w - c[..., 0], c[..., 1], h - c[..., 1]]).min(axis=1)

    def start_pose(self, area: tuple[float, float]) -> Pose:
        return Pose(0.12, area[1] / 2, 0.0)
