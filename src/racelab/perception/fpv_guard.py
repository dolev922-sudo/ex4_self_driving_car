"""Is something right in front of the car? The car's own camera can only stop the drive (D-066).

The strip of floor 4-15 cm ahead of the bumper is looked at from above (flat-ground camera model).
A patch of at least 15 x 15 mm that differs from the rest of the strip, or from the floor learned
at Start, counts as an object. Points outside the drive area are ignored: the floor may change
there. It looks straight ahead and cannot see something in the floor's own colour. All limits are
ASSUMPTION.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

from racelab.perception.camera import CameraModel

CELL = 0.002


@dataclass(frozen=True)
class GuardParams:
    near_m: float = 0.04                # ahead of the bumper
    far_m: float = 0.15
    half_width_m: float = 0.024         # half the car plus 8 mm
    min_size_m: float = 0.015
    diff_strip: float = 16.0            # Lab distance to the middle colour of the strip
    diff_floor: float = 45.0            # Lab distance to the floor learned at Start
    learn_frames: int = 5


class FpvGuard:
    def __init__(self, camera: CameraModel, bumper_ahead_of_axle_m: float, params: GuardParams | None = None) -> None:
        self.p = p = params or GuardParams()
        self.cam = camera
        self.ahead = camera.camera_ahead_of_rear_axle_m
        z0 = bumper_ahead_of_axle_m - self.ahead
        z = np.arange(z0 + p.far_m, z0 + p.near_m - 1e-9, -CELL)
        x = np.arange(-p.half_width_m, p.half_width_m + 1e-9, CELL)
        self.x, self.z = (g.astype(np.float32) for g in np.meshgrid(x, z))
        self._maps: tuple | None = None
        n = int(round(p.min_size_m / CELL)) - 1             # blur costs about one cell
        self.kernel = np.ones((n, n), np.uint8)
        self.reset()

    def reset(self) -> None:
        self._learn: list[np.ndarray] = []
        self.floor: np.ndarray | None = None

    def _strip(self, image: np.ndarray) -> np.ndarray:
        h, w = image.shape[:2]
        if self._maps is None or self._maps[0] != (w, h):
            u, v = self.cam.ground_to_image(self.x, self.z, w, h)
            self._maps = ((w, h), (u - 0.5).astype(np.float32), (v - 0.5).astype(np.float32))
        s = cv2.remap(image, self._maps[1], self._maps[2], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        return cv2.cvtColor(cv2.GaussianBlur(s, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)

    def blocked(self, image: np.ndarray, pose: tuple[float, float, float], area: tuple[float, float]) -> bool:
        """``pose`` = rear axle x, y, yaw when the picture was taken."""
        lab = self._strip(image)
        mid = np.median(lab.reshape(-1, 3), axis=0)
        if self.floor is None:
            self._learn.append(mid)
            if len(self._learn) >= self.p.learn_frames:
                self.floor = np.median(self._learn, axis=0)
        w = np.array([0.6, 1.0, 1.0], np.float32)           # brightness changes with the exposure
        odd = np.linalg.norm((lab - mid) * w, axis=2) > self.p.diff_strip
        if self.floor is not None:
            odd |= np.linalg.norm((lab - self.floor) * w, axis=2) > self.p.diff_floor
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        f = self.ahead + self.z
        fx, fy = x + f * c + self.x * s, y + f * s - self.x * c
        odd &= (fx > 0) & (fx < area[0]) & (fy > 0) & (fy < area[1])
        return bool(cv2.erode(odd.astype(np.uint8), self.kernel, borderValue=0).any())
