"""Synthetic FPV frames with known ground truth (test helper, not product code).

A flat ground texture (road band with edge lines and a dashed centreline, arbitrary
colours) is rendered through the camera model, pixel by pixel via image_to_ground.
"""

from __future__ import annotations

import numpy as np

from racelab.perception.camera import CameraModel


def render(cam: CameraModel, w: int = 640, h: int = 360, offset_m: float = 0.0,
           heading_rad: float = 0.0, road_w: float = 0.14, road=(60, 60, 60),
           ground=(40, 140, 40), line=(255, 255, 255), center_line=(255, 255, 255),
           edge_w: float = 0.008, dash_len: float = 0.02, dash_gap: float = 0.02,
           noise: float = 4.0, seed: int = 0, sky=(200, 200, 200)) -> np.ndarray:
    """Road centre at lateral ``offset_m`` (x right) with yaw ``heading_rad``."""
    u, v = np.meshgrid(np.arange(w) + 0.5, np.arange(h) + 0.5)
    x, z = cam.image_to_ground(u, v, w, h)
    img = np.empty((h, w, 3), np.float32)
    img[:] = sky
    g = np.isfinite(z) & (z > 0)
    # road frame: lateral distance from the road centreline
    c, s = np.cos(heading_rad), np.sin(heading_rad)
    xr = (x - offset_m) * c - z * s
    along = (x - offset_m) * s + z * c
    d = np.abs(xr)
    img[g] = ground
    on_road = g & (d <= road_w / 2)
    img[on_road] = road
    edge = g & (d > road_w / 2 - edge_w) & (d <= road_w / 2)
    img[edge] = line
    dash = g & (d < 0.0033) & (np.mod(along, dash_len + dash_gap) < dash_len)
    img[dash] = center_line
    rng = np.random.default_rng(seed)
    img += rng.normal(0, noise, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)[:, :, ::-1].copy()  # RGB tuples -> BGR
