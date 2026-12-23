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
fisheye_kb   OpenCV fisheye (Kannala-Brandt): r_d = theta (1 + k1 theta^2 + k2 theta^4 + k3 theta^6
             + k4 theta^8), u = fx * r_d * x/rho + cx. K and D come from a checkerboard
             calibration (``intrinsics_file``), scaled to the requested image size. Opt-in (D-056).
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
    # fisheye_kb only: K = (fx, fy, cx, cy) and D = (k1..k4) at calib_size = (width, height)
    K: tuple | None = None
    D: tuple | None = None
    calib_size: tuple | None = None

    def __post_init__(self) -> None:
        if self.model not in ("pinhole", "equidistant", "fisheye_kb"):
            raise ValueError(f"unknown camera model {self.model!r}")
        if self.model == "fisheye_kb" and (self.K is None or self.D is None or self.calib_size is None):
            raise ValueError("fisheye_kb needs K, D and calib_size")

    @classmethod
    def load(cls, path: str | Path) -> "CameraModel":
        d = json.loads(Path(path).read_text(encoding="utf-8"))
        if d.get("schema_version") != 1:
            raise ValueError("unsupported camera schema_version")
        K = D = size = None
        if d.get("intrinsics_file"):
            f = Path(d["intrinsics_file"])
            if not f.is_absolute():
                f = Path(path).parent / f.name if (Path(path).parent / f.name).exists() else f
            k = json.loads(f.read_text(encoding="utf-8"))
            m = k["K"]
            K = (float(m[0][0]), float(m[1][1]), float(m[0][2]), float(m[1][2]))
            D = tuple(float(v) for v in k["D"])
            size = (int(k["image_size"][0]), int(k["image_size"][1]))
        return cls(float(d["height_m"]), float(d["hfov_deg"]), float(d["horizon_frac"]),
                   float(d.get("camera_ahead_of_rear_axle_m", 0.0)), d.get("model", "equidistant"),
                   d.get("name", "camera"), d.get("status", "PROVISIONAL"), K, D, size)

    def with_fisheye(self, intrinsics_file: str | Path) -> "CameraModel":
        """The same pose (height, horizon row, offsets) with a calibrated fisheye lens."""
        k = json.loads(Path(intrinsics_file).read_text(encoding="utf-8"))
        m = k["K"]
        return CameraModel(self.height_m, float(k.get("fov_deg", {}).get("horizontal", self.hfov_deg)),
                           self.horizon_frac, self.camera_ahead_of_rear_axle_m, "fisheye_kb",
                           self.name + "_fisheye", self.status,
                           (float(m[0][0]), float(m[1][1]), float(m[0][2]), float(m[1][2])),
                           tuple(float(v) for v in k["D"]), (int(k["image_size"][0]), int(k["image_size"][1])))

    # ------------------------------------------------------------------ fisheye_kb helpers
    def _kb(self, width: int, height: int) -> tuple[float, float, float, float]:
        sx, sy = width / self.calib_size[0], height / self.calib_size[1]
        fx, fy, cx, cy = self.K
        return fx * sx, fy * sy, (cx + 0.5) * sx - 0.5, (cy + 0.5) * sy - 0.5

    def _kb_distort(self, theta):
        k1, k2, k3, k4 = self.D
        t2 = theta * theta
        return theta * (1 + t2 * (k1 + t2 * (k2 + t2 * (k3 + t2 * k4))))

    def _kb_undistort(self, rd):
        """Invert r_d(theta) by Newton's method (monotonic over the calibrated field)."""
        k1, k2, k3, k4 = self.D
        th = np.array(rd, dtype=np.float64, copy=True)
        for _ in range(20):
            t2 = th * th
            f = th * (1 + t2 * (k1 + t2 * (k2 + t2 * (k3 + t2 * k4)))) - rd
            df = 1 + t2 * (3 * k1 + t2 * (5 * k2 + t2 * (7 * k3 + t2 * 9 * k4)))
            th = th - f / df
        return th

    # ------------------------------------------------------------------ intrinsics
    def focal_px(self, width: int) -> float:
        if self.model == "fisheye_kb":
            return self.K[0] * width / self.calib_size[0]
        half = math.radians(self.hfov_deg) / 2
        if self.model == "pinhole":
            return (width / 2) / math.tan(half)
        return (width / 2) / half

    def pitch_rad(self, width: int, height: int) -> float:
        """Upward pitch so that the horizon falls on ``horizon_frac * height``."""
        if self.model == "fisheye_kb":
            fx, fy, cx, cy = self._kb(width, height)
            yd = (self.horizon_frac * height - cy) / fy           # on the principal column
            th = float(self._kb_undistort(np.array(abs(yd))))
            return math.copysign(th, yd)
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
        if self.model == "fisheye_kb":
            fx, fy, kcx, kcy = self._kb(width, height)
            rho = np.hypot(xc, yc)
            rd = self._kb_distort(np.arctan2(rho, zc))
            with np.errstate(divide="ignore", invalid="ignore"):
                scale = np.where(rho > 1e-12, rd / rho, 0.0)
            return kcx + fx * xc * scale, kcy + fy * yc * scale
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
        ph = self.pitch_rad(width, height)
        cp, sp = math.cos(ph), math.sin(ph)
        if self.model == "fisheye_kb":
            fx, fy, kcx, kcy = self._kb(width, height)
            a, b = (u - kcx) / fx, (v - kcy) / fy
            rd = np.hypot(a, b)
            theta = self._kb_undistort(rd)
            with np.errstate(divide="ignore", invalid="ignore"):
                s = np.where(rd > 1e-12, np.sin(theta) / rd, 1.0)
            dx, dy, dz = a * s, b * s, np.cos(theta)
            vx = dx
            vy = dy * cp - dz * sp
            vz = dy * sp + dz * cp
            with np.errstate(divide="ignore", invalid="ignore"):
                t = np.where(vy > 1e-9, self.height_m / vy, np.nan)
            return t * vx, t * vz
        f = self.focal_px(width)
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
