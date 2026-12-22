"""Versioned experiment profiles (R1-P2): one file for the real car and the simulator.

A profile (``configs/profiles/*.json``) holds the camera calibration file, the car's raw
settings (steering centre, raw throttle at 1.0), the vehicle dynamics (simulator AND controller
model), latency, the throttle cap, perception options and the controller with its parameters.
Command-line flags may still override single values; the effective result is saved with every
run (``Profile.effective()``).
"""

from __future__ import annotations

import copy
import dataclasses
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


@dataclasses.dataclass
class Profile:
    data: dict
    path: Path | None = None

    @classmethod
    def load(cls, path: str | Path) -> "Profile":
        p = Path(path)
        if not p.is_absolute() and not p.exists():
            p = ROOT / p
        d = json.loads(p.read_text(encoding="utf-8"))
        for key in ("name", "vehicle", "controller"):
            if key not in d:
                raise ValueError(f"profile {p} has no '{key}'")
        return cls(d, p)

    # ------------------------------------------------------------------ parts
    @property
    def name(self) -> str:
        return self.data["name"]

    def camera(self):
        from racelab.perception.camera import CameraModel
        cam = self.data.get("camera", "configs/camera/xk6401_provisional.json")
        p = Path(cam)
        return CameraModel.load(p if p.is_absolute() else ROOT / p)

    def vehicle_params(self, **override):
        from racelab.simulation.vehicle import VehicleParams
        fields = {f.name for f in dataclasses.fields(VehicleParams)}
        v = {k: val for k, val in self.data["vehicle"].items() if k in fields}
        unknown = set(self.data["vehicle"]) - fields
        if unknown:
            raise ValueError(f"unknown vehicle keys in profile: {sorted(unknown)}")
        v.update(override)
        return VehicleParams(**v)

    def controller_model(self, camera_ahead_m: float | None = None):
        from racelab.controllers.base import NominalModel
        ahead = camera_ahead_m if camera_ahead_m is not None else self.camera().camera_ahead_of_rear_axle_m
        return NominalModel.from_vehicle(self.vehicle_params(), ahead)

    def car(self) -> dict:
        return dict(self.data.get("car", {}))

    def video_latency_s(self) -> float:
        return float(self.data.get("latency", {}).get("video_s", 0.15))

    def max_throttle(self) -> float:
        return float(self.data.get("safety", {}).get("max_throttle", 0.3))

    def perception(self) -> dict:
        return copy.deepcopy(self.data.get("perception", {}))

    def controller_name(self) -> str:
        return self.data["controller"]["name"]

    def controller_params(self) -> dict:
        return dict(self.data["controller"].get("params", {}))

    def controller_gains(self) -> dict:
        return dict(self.data["controller"].get("gains", {}))

    def effective(self, **overrides) -> dict:
        """The profile plus the command-line overrides actually applied, for the run record."""
        d = copy.deepcopy(self.data)
        d["_source"] = str(self.path) if self.path else None
        d["_overrides"] = {k: v for k, v in overrides.items() if v not in (None, [], {})}
        return d
