"""Versioned actuator calibration profile: normalized command -> raw bytes.

Steering and throttle are monotone piecewise-linear tables loaded from JSON
(configs/vehicles/*.json). Nothing here is hard-coded: the provisional profile only
encodes the current *observations* (HARDWARE_FACTS §5) and is marked as such.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

from racelab.core.types import Command

SCHEMA_VERSION = 1


class CalibrationError(ValueError):
    pass


@dataclass(frozen=True)
class PiecewiseMap:
    """Monotone piecewise-linear map from a normalized value to a raw byte."""

    points: tuple[tuple[float, int], ...]

    def __post_init__(self) -> None:
        if len(self.points) < 2:
            raise CalibrationError("need at least two points")
        xs = [p[0] for p in self.points]
        ys = [p[1] for p in self.points]
        if any(b <= a for a, b in zip(xs, xs[1:])):
            raise CalibrationError(f"normalized inputs must be strictly increasing: {xs}")
        inc = all(b > a for a, b in zip(ys, ys[1:]))
        dec = all(b < a for a, b in zip(ys, ys[1:]))
        if not (inc or dec):
            raise CalibrationError(f"raw outputs must be strictly monotone: {ys}")
        if any(not 0 <= y <= 255 for y in ys):
            raise CalibrationError(f"raw outputs must be in 0..255: {ys}")

    @property
    def x_min(self) -> float:
        return self.points[0][0]

    @property
    def x_max(self) -> float:
        return self.points[-1][0]

    def __call__(self, x: float) -> int:
        if not math.isfinite(x):
            raise CalibrationError("non-finite input")
        x = min(max(x, self.x_min), self.x_max)
        for (x0, y0), (x1, y1) in zip(self.points, self.points[1:]):
            if x <= x1:
                return int(round(y0 + (y1 - y0) * (x - x0) / (x1 - x0)))
        return self.points[-1][1]  # pragma: no cover


@dataclass(frozen=True)
class ActuatorProfile:
    name: str
    status: str                 # VERIFIED / PROVISIONAL / ASSUMPTION
    steering: PiecewiseMap      # domain must include [-1, 1] and 0
    steering_dead_band: float   # |s| below this -> centre
    throttle: PiecewiseMap      # domain [0, 1]; f(0) must be the stop byte
    throttle_stop_raw: int
    notes: str = ""
    source: dict = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.steering.x_min > -1 or self.steering.x_max < 1:
            raise CalibrationError("steering map must cover [-1, 1]")
        if not any(x == 0 for x, _ in self.steering.points):
            raise CalibrationError("steering map needs an explicit centre point at 0")
        if self.throttle.x_min != 0 or self.throttle.x_max < 1:
            raise CalibrationError("throttle map must cover [0, 1]")
        if self.throttle(0.0) != self.throttle_stop_raw:
            raise CalibrationError("throttle(0) must equal throttle_stop_raw")
        if not 0 <= self.steering_dead_band < 1:
            raise CalibrationError("steering_dead_band must be in [0, 1)")

    @property
    def steering_center_raw(self) -> int:
        return self.steering(0.0)

    def steering_raw(self, s: float) -> int:
        if abs(s) < self.steering_dead_band:
            s = 0.0
        return self.steering(s)

    def throttle_raw(self, t: float) -> int:
        if not math.isfinite(t) or t <= 0.0:
            return self.throttle_stop_raw
        return self.throttle(t)

    def to_raw(self, cmd: Command) -> tuple[int, int]:
        return self.steering_raw(cmd.steering), self.throttle_raw(cmd.throttle)

    # ---- persistence -------------------------------------------------------
    @classmethod
    def from_dict(cls, d: dict) -> "ActuatorProfile":
        if d.get("schema_version") != SCHEMA_VERSION:
            raise CalibrationError(f"unsupported schema_version {d.get('schema_version')!r}")
        try:
            return cls(
                name=d["name"],
                status=d["status"],
                steering=PiecewiseMap(tuple((float(x), int(y)) for x, y in d["steering"]["points"])),
                steering_dead_band=float(d["steering"].get("dead_band", 0.0)),
                throttle=PiecewiseMap(tuple((float(x), int(y)) for x, y in d["throttle"]["points"])),
                throttle_stop_raw=int(d["throttle"]["stop_raw"]),
                notes=d.get("notes", ""),
                source=d.get("source", {}),
            )
        except KeyError as e:
            raise CalibrationError(f"missing key {e}") from e

    @classmethod
    def load(cls, path: str | Path) -> "ActuatorProfile":
        return cls.from_dict(json.loads(Path(path).read_text(encoding="utf-8")))
