"""Printed markers: the roof card on the car and one marker outside each corner of the drive area."""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

DICT = cv2.aruco.DICT_4X4_50


@dataclass(frozen=True)
class MarkerLayout:
    """Sizes in metres (ASSUMPTION until the card is printed, E2)."""

    car_id: int = 10
    car_marker_m: float = 0.024
    card_m: tuple[float, float] = (0.062, 0.032)    # along the car, across
    card_height_m: float = 0.035                     # marker plane above the floor
    card_ahead_m: float = 0.0208                     # marker centre ahead of the rear axle
    corner_ids: tuple[int, int, int, int] = (0, 1, 2, 3)
    corner_marker_m: float = 0.040
    corner_out_m: float = 0.045                      # marker centre outside the area corner (x and y)

    def corner_centres(self, area: tuple[float, float]) -> dict[int, tuple[float, float]]:
        w, h, o = area[0], area[1], self.corner_out_m
        return dict(zip(self.corner_ids, ((-o, -o), (w + o, -o), (w + o, h + o), (-o, h + o))))


def square(centre: tuple[float, float], size: float) -> np.ndarray:
    """Marker corners in ArUco order (top left, top right, bottom right, bottom left; y is up)."""
    a = size / 2
    return np.array([[-a, a], [a, a], [a, -a], [-a, -a]]) + np.asarray(centre, float)


def detector() -> cv2.aruco.ArucoDetector:
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    p.cornerRefinementWinSize = 3
    return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(DICT), p)


def detect(det: cv2.aruco.ArucoDetector, gray: np.ndarray, roi: tuple[int, int, int, int] | None = None,
           scale: int = 1) -> dict[int, np.ndarray]:
    """{id: (4,2) corners in full-image pixels}. ``roi`` = x0, y0, x1, y1 is searched enlarged."""
    x0 = y0 = 0
    if roi is not None:
        h, w = gray.shape
        x0, y0, x1, y1 = max(0, roi[0]), max(0, roi[1]), min(w, roi[2]), min(h, roi[3])
        if x1 - x0 < 16 or y1 - y0 < 16:
            return {}
        gray = gray[y0:y1, x0:x1]
    if scale != 1:
        gray = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
    corners, ids, _ = det.detectMarkers(gray)
    if ids is None:
        return {}
    # pixel centres: enlarged = scale * (u + 0.5) - 0.5
    return {int(i): (c.reshape(4, 2).astype(float) + 0.5) / scale - 0.5 + (x0, y0) for c, i in zip(corners, ids.ravel())}
