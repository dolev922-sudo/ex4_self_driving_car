"""Flat-ground camera model (PROVISIONAL until checkerboard calibration).

Frames
------
vehicle/ground: x right, y down, z forward (m); origin at the camera's ground projection.
camera:         optical axis pitched *up* by ``pitch`` (derived from the horizon row).

Projection models
-----------------
pinhole      r = f tan(theta)
equidistant  r = f theta          (common model for wide-angle/fisheye FPV lenses)
f is derived from the horizontal FOV over the full image width. Principal point = image
centre (ASSUMPTION).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class CameraModel:
    height_m: float
    hfov_deg: float
    horizon_frac: float
    camera_ahead_of_rear_axle_m: float = 0.0
    model: str = "equidistant"
    name: str = "camera"
    status: str = "PROVISIONAL"

    def __post_init__(self) -> None:
        if self.model not in ("pinhole", "equidistant"):
            raise ValueError(f"unknown camera model {self.model!r}")

    @classmethod
    def load(cls, path: str | Path) -> "CameraModel":
        d = json.loads(Path(path).read_text(encoding="utf-8"))
        if d.get("schema_version") != 1:
            raise ValueError("unsupported camera schema_version")
        return cls(float(d["height_m"]), float(d["hfov_deg"]), float(d["horizon_frac"]),
                   float(d.get("camera_ahead_of_rear_axle_m", 0.0)), d.get("model", "equidistant"),
                   d.get("name", "camera"), d.get("status", "PROVISIONAL"))

    # ------------------------------------------------------------------ intrinsics
    def focal_px(self, width: int) -> float:
        half = math.radians(self.hfov_deg) / 2
        if self.model == "pinhole":
            return (width / 2) / math.tan(half)
        return (width / 2) / half

    def pitch_rad(self, width: int, height: int) -> float:
        """Upward pitch so that the horizon falls on ``horizon_frac * height``."""
        f = self.focal_px(width)
        dv = self.horizon_frac * height - height / 2
        return math.atan(dv / f) if self.model == "pinhole" else dv / f

    def horizon_row(self, height: int, width: int | None = None) -> float:
        return self.horizon_frac * height

    # ------------------------------------------------------------------ projection
    def ground_to_image(self, x, z, width: int, height: int):
        """Ground point (x right, z forward) -> pixel (u, v). Points behind -> NaN."""
        x = np.asarray(x, dtype=np.float64)
        z = np.asarray(z, dtype=np.float64)
        f = self.focal_px(width)
        ph = self.pitch_rad(width, height)
        cp, sp = math.cos(ph), math.sin(ph)
        h = self.height_m
        xc = x
        yc = h * cp + z * sp
        zc = -h * sp + z * cp
        cx, cy = width / 2, height / 2
        with np.errstate(divide="ignore", invalid="ignore"):
            if self.model == "pinhole":
                u = np.where(zc > 1e-9, cx + f * xc / zc, np.nan)
                v = np.where(zc > 1e-9, cy + f * yc / zc, np.nan)
            else:
                rho = np.hypot(xc, yc)
                theta = np.arctan2(rho, zc)
                r = f * theta
                scale = np.where(rho > 1e-12, r / rho, 0.0)
                u = cx + xc * scale
                v = cy + yc * scale
        return u, v

    def image_to_ground(self, u, v, width: int, height: int):
        """Pixel -> ground (x, z). Rays at/above the horizon -> NaN."""
        u = np.asarray(u, dtype=np.float64)
        v = np.asarray(v, dtype=np.float64)
        f = self.focal_px(width)
        ph = self.pitch_rad(width, height)
        cp, sp = math.cos(ph), math.sin(ph)
        du, dv = u - width / 2, v - height / 2
        if self.model == "pinhole":
            dx, dy, dz = du / f, dv / f, np.ones_like(du)
        else:
            r = np.hypot(du, dv)
            theta = r / f
            with np.errstate(divide="ignore", invalid="ignore"):
                s = np.where(r > 1e-12, np.sin(theta) / r, 1.0 / f)
            dx, dy, dz = du * s, dv * s, np.cos(theta)
        vx = dx
        vy = dy * cp - dz * sp
        vz = dy * sp + dz * cp
        with np.errstate(divide="ignore", invalid="ignore"):
            t = np.where(vy > 1e-9, self.height_m / vy, np.nan)
        return t * vx, t * vz
