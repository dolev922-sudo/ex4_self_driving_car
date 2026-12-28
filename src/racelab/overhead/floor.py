"""Floor calibration: image pixel <-> metres on the floor, with correction for the marker height."""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

from racelab.overhead.markers import MarkerLayout, detect, detector, square


class CalibrationError(RuntimeError):
    pass


def _apply(H: np.ndarray, p: np.ndarray) -> np.ndarray:
    p = np.asarray(p, float).reshape(-1, 2)
    q = p @ H[:, :2].T + H[:, 2]
    return q[:, :2] / q[:, 2:]


@dataclass(frozen=True)
class FloorMap:
    H: np.ndarray                       # image -> floor (m)
    nadir: tuple[float, float]          # floor point straight below the camera
    height_m: float
    residual_mm: float                  # largest corner error of the fit

    def to_floor(self, px, height_m: float = 0.0) -> np.ndarray:
        """Floor position of points seen at ``px`` that are ``height_m`` above the floor."""
        p = _apply(self.H, px)
        n = np.asarray(self.nadir)
        return n + (p - n) * (1.0 - height_m / self.height_m)

    def seen_at(self, xy, height_m: float) -> np.ndarray:
        """Where a point ``height_m`` above ``xy`` appears in a view that is flattened to the floor."""
        n = np.asarray(self.nadir)
        return n + (np.asarray(xy, float) - n) / (1.0 - height_m / self.height_m)

    def to_image(self, xy) -> np.ndarray:
        return _apply(np.linalg.inv(self.H), xy)

    def view(self, area: tuple[float, float], pad: float, width: int) -> tuple[np.ndarray, tuple[int, int]]:
        """Warp (image -> straight top view of the area plus ``pad`` on every side) and its size."""
        s = width / (area[0] + 2 * pad)
        h = int(round((area[1] + 2 * pad) * s))
        S = np.array([[s, 0, pad * s - 0.5], [0, -s, (area[1] + pad) * s - 0.5], [0, 0, 1.0]])
        return S @ self.H, (width, h)


def calibrate(images: list[np.ndarray], area: tuple[float, float], layout: MarkerLayout,
              hfov_deg: float = 70.0, max_residual_mm: float = 5.0) -> FloorMap:
    """From grey images of the empty scene: all four corner markers must be visible."""
    det, seen = detector(), {i: [] for i in layout.corner_ids}
    for g in images:
        for i, c in detect(det, g).items():
            if i in seen:
                seen[i].append(c)
    missing = [i for i, v in seen.items() if not v]
    if missing:
        raise CalibrationError(f"corner markers not visible: {missing}")
    centres = layout.corner_centres(area)
    px = np.concatenate([np.median(seen[i], axis=0) for i in layout.corner_ids])
    xy = np.concatenate([square(centres[i], layout.corner_marker_m) for i in layout.corner_ids])
    H, _ = cv2.findHomography(px, xy)
    res = 1000 * float(np.hypot(*(_apply(H, px) - xy).T).max())
    if res > max_residual_mm:
        raise CalibrationError(f"floor calibration does not fit: {res:.1f} mm")
    # camera position, needed only for the marker height: a rough view angle is enough
    h, w = images[0].shape
    f = (w / 2) / math.tan(math.radians(hfov_deg) / 2)
    K = np.array([[f, 0, w / 2 - 0.5], [0, f, h / 2 - 0.5], [0, 0, 1.0]])
    ok, rv, tv = cv2.solvePnP(np.column_stack([xy, np.zeros(len(xy))]), px, K, None, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        raise CalibrationError("camera position not found")
    c = (-cv2.Rodrigues(rv)[0].T @ tv).ravel()
    return FloorMap(H, (float(c[0]), float(c[1])), abs(float(c[2])), res)


class MovedCheck:
    """Watches the corner markers, one per frame, against the saved calibration."""

    def __init__(self, floor: FloorMap, area: tuple[float, float], layout: MarkerLayout) -> None:
        self.floor, self.layout, self.det = floor, layout, detector()
        self.centres = layout.corner_centres(area)
        self._k = 0
        self.shift_mm: dict[int, float] = {}
        self.unseen = 0                 # checks in a row without any corner marker

    def update(self, gray: np.ndarray) -> float | None:
        """Shift (mm) of the marker checked now; None when it is not visible (covered)."""
        i = self.layout.corner_ids[self._k % 4]
        self._k += 1
        c = self.centres[i]
        q = self.floor.to_image(square(c, 3.5 * self.layout.corner_marker_m))
        a, b = np.floor(q.min(0)).astype(int), np.ceil(q.max(0)).astype(int)
        got = detect(self.det, gray, (a[0], a[1], b[0], b[1])).get(i)
        if got is None:
            self.shift_mm.pop(i, None)
            self.unseen += 1
            return None
        self.unseen = 0
        d = 1000 * float(np.hypot(*(self.floor.to_floor(got).mean(0) - c)))
        self.shift_mm[i] = d
        return d
