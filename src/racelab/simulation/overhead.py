"""Synthetic scene for Draw-and-Drive: a floor, a car with a roof card, an overhead camera and the FPV view.

The overhead camera is a tilted pinhole camera with noise, blur, dropped frames and latency. The
consumer gets images only. ``faults`` injects the problems the drive session has to survive.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field, replace
from types import SimpleNamespace

import cv2
import numpy as np

from racelab.core.types import Command, Frame
from racelab.overhead.markers import DICT, MarkerLayout
from racelab.perception.camera import CameraModel
from racelab.simulation.render import CameraArtifacts, FpvRenderer
from racelab.simulation.vehicle import Vehicle, VehicleParams

FLOOR_BGR = (150, 156, 160)
RES = 0.001                     # m per floor texture pixel
MARGIN = 0.45                   # floor drawn around the drive area (m)


@dataclass
class OverheadConfig:
    """All ASSUMPTION; the real camera is measured in E2."""

    size: tuple[int, int] = (1920, 1080)
    hfov_deg: float = 67.0
    height_m: float = 1.43
    tilt_deg: tuple[float, float] = (2.5, -2.0)
    rotation_deg: float = 1.2
    offset_m: tuple[float, float] = (0.01, 0.01)       # from above the middle of the area
    fps: float = 30.0
    latency_s: float = 0.15
    latency_jitter_s: float = 0.008
    drop: float = 0.02
    noise_std: float = 4.0
    fpv_latency_s: float = 0.15
    fpv: bool = True


@dataclass
class Faults:
    """Switches for fault tests; each one can be turned on while the car drives."""

    cover_marker: bool = False          # a hand over the roof card
    freeze_overhead: bool = False       # the webcam app repeats its last picture
    stop_overhead: bool = False         # no more pictures
    jump: tuple[float, float] | None = None     # the marker is seen elsewhere (m)
    bump_camera: bool = False           # the mount moved
    fpv_lost: bool = False
    hold_car: bool = False              # wheels blocked
    obstacle: tuple[float, float] | None = None     # x, y of a 4 cm box


@dataclass
class DrawObservation:
    overhead: Frame | None
    fpv: Frame | None


def _marker(mid: int, px: int) -> np.ndarray:
    return cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(DICT), mid, px)


class FloorTexture:
    """Plain matt floor with thin tile joints and the four corner markers."""

    def __init__(self, area: tuple[float, float], layout: MarkerLayout, seed: int = 0) -> None:
        self.res, self.x0, self.y1 = RES, -MARGIN, area[1] + MARGIN
        self.w, self.h = int(round((area[0] + 2 * MARGIN) / RES)), int(round((area[1] + 2 * MARGIN) / RES))
        rng = np.random.default_rng(seed)
        img = np.full((self.h, self.w, 3), FLOOR_BGR, np.float32)
        soft = cv2.resize(rng.normal(0, 3.0, (self.h // 60 + 2, self.w // 60 + 2)).astype(np.float32), (self.w, self.h),
                          interpolation=cv2.INTER_CUBIC)
        img += soft[..., None] + rng.normal(0, 2.0, (self.h, self.w, 1)).astype(np.float32)
        self.image = np.clip(img, 0, 255).astype(np.uint8)
        for g in np.arange(-0.3, max(area) + MARGIN, 0.6):      # 60 cm tiles, 2 mm joints
            for a, b in (((g, -MARGIN), (g, area[1] + MARGIN)), ((-MARGIN, g), (area[0] + MARGIN, g))):
                p, q = self.px(a), self.px(b)
                cv2.line(self.image, p, q, tuple(int(0.88 * c) for c in FLOOR_BGR), 2)
        n = int(round(layout.corner_marker_m / RES))
        for mid, (cx, cy) in layout.corner_centres(area).items():
            c, r = int(round((cx - self.x0) / RES)), int(round((self.y1 - cy) / RES))
            b = n // 2 + 7
            self.image[r - b:r + b, c - b:c + b] = 238
            self.image[r - n // 2:r - n // 2 + n, c - n // 2:c - n // 2 + n] = _marker(mid, n)[..., None]
        # what FpvRenderer reads from a WorldMap
        self.track = SimpleNamespace(texture=None, style=SimpleNamespace(floor=FLOOR_BGR[::-1]))

    def px(self, p) -> tuple[int, int]:
        return int(round((p[0] - self.x0) / self.res)), int(round((self.y1 - p[1]) / self.res))

    def to_floor(self) -> np.ndarray:
        """3x3: texture pixel -> floor (m)."""
        return np.array([[RES, 0, self.x0 + RES / 2], [0, -RES, self.y1 - RES / 2], [0, 0, 1.0]])


class OverheadRenderer:
    CARD_PX = 0.0001            # m per card pixel

    def __init__(self, floor: FloorTexture, area: tuple[float, float], layout: MarkerLayout, cfg: OverheadConfig,
                 vehicle: VehicleParams, seed: int = 0) -> None:
        self.floor, self.area, self.layout, self.cfg, self.vp = floor, area, layout, cfg, vehicle
        w, h = cfg.size
        f = (w / 2) / math.tan(math.radians(cfg.hfov_deg) / 2)
        self.K = np.array([[f, 0, w / 2 - 0.5], [0, f, h / 2 - 0.5], [0, 0, 1.0]])
        self.rng = np.random.default_rng(seed)
        self.noise = (self.rng.normal(0, 1, (h + 64, w + 64)) * cfg.noise_std).astype(np.int16)
        self.set_pose()
        self.card = self._card()

    def set_pose(self, extra_tilt_deg: float = 0.0) -> None:
        c = self.cfg
        ax, ay = np.radians([c.tilt_deg[0] + extra_tilt_deg, c.tilt_deg[1]])
        az = math.radians(c.rotation_deg)
        base = np.diag([1.0, -1.0, -1.0])               # looking straight down, image up = +y
        rx = cv2.Rodrigues(np.array([ax, 0, 0]))[0]
        ry = cv2.Rodrigues(np.array([0, ay, 0]))[0]
        rz = cv2.Rodrigues(np.array([0, 0, az]))[0]
        self.R = rz @ ry @ rx @ base
        # the tilt turns the view: move the camera so that it still looks at the middle of the area
        look = self.R.T @ np.array([0, 0, 1.0])
        mid = np.array([self.area[0] / 2 + c.offset_m[0], self.area[1] / 2 + c.offset_m[1]])
        if extra_tilt_deg == 0.0:
            self.C = np.array([*(mid - look[:2] / -look[2] * c.height_m), c.height_m])
        self.background()

    def plane(self, z: float) -> np.ndarray:
        """3x3: point on the plane at height z (m) -> image pixel."""
        t = self.R @ (np.array([0, 0, z]) - self.C)
        return self.K @ np.column_stack([self.R[:, 0], self.R[:, 1], t])

    def background(self) -> None:
        M = self.plane(0.0) @ self.floor.to_floor()
        self.bg = cv2.GaussianBlur(cv2.warpPerspective(self.floor.image, M, self.cfg.size, flags=cv2.INTER_AREA,
                                                       borderValue=FLOOR_BGR), (0, 0), 0.7)

    def _card(self) -> np.ndarray:
        """Seen from above, car pointing right: dark body, white card, marker."""
        k, vp, lay = self.CARD_PX, self.vp, self.layout
        img = np.full((int(round(vp.width / k)), int(round(vp.length / k)), 3), (60, 45, 40), np.uint8)
        cx = (vp.rear_overhang + lay.card_ahead_m) / k
        cy, L, W = img.shape[0] / 2, lay.card_m[0] / k, min(lay.card_m[1] / k, img.shape[0])
        img[int(cy - W / 2):int(cy + W / 2), max(0, int(cx - L / 2)):int(cx + L / 2)] = 240
        n = int(round(lay.car_marker_m / k))
        r, c = int(round(cy - n / 2)), int(round(cx - n / 2))
        img[r:r + n, c:c + n] = _marker(lay.car_id, n)[..., None]
        return img

    def render(self, x: float, y: float, yaw: float, covered: bool = False) -> np.ndarray:
        img = self.bg.copy()
        k = self.CARD_PX
        c, s = math.cos(yaw), math.sin(yaw)
        # card pixel -> car frame (x ahead of the rear axle, y left) -> floor plane at card height
        A = np.array([[k, 0, -self.vp.rear_overhang + k / 2], [0, -k, self.vp.width / 2 - k / 2], [0, 0, 1.0]])
        T = np.array([[c, -s, x], [s, c, y], [0, 0, 1.0]])
        M = self.plane(self.layout.card_height_m) @ T @ A
        h, w = self.card.shape[:2]
        q = cv2.perspectiveTransform(np.float64([[[0, 0], [w, 0], [w, h], [0, h]]]), M)[0]
        a, b = np.floor(q.min(0)).astype(int) - 4, np.ceil(q.max(0)).astype(int) + 4
        a, b = np.maximum(a, 0), np.minimum(b, self.cfg.size)
        if (b - a > 4).all():
            z = 4                                       # drawn 4 x larger, then averaged down
            S = np.array([[z, 0, -z * a[0] + (z - 1) / 2], [0, z, -z * a[1] + (z - 1) / 2], [0, 0, 1.0]])
            size = (int(z * (b[0] - a[0])), int(z * (b[1] - a[1])))
            card = self.card if not covered else np.full_like(self.card, (120, 150, 200))
            big = cv2.warpPerspective(card, S @ M, size, flags=cv2.INTER_LINEAR)
            alpha = cv2.warpPerspective(np.full((h, w), 255, np.uint8), S @ M, size)
            small, al = (cv2.resize(v, None, fx=1 / z, fy=1 / z, interpolation=cv2.INTER_AREA) for v in (big, alpha))
            al = (al.astype(np.float32) / 255)[..., None]
            roi = img[a[1]:b[1], a[0]:b[0]]
            roi[:] = cv2.GaussianBlur((small + roi * (1 - al)).clip(0, 255).astype(np.uint8), (0, 0), 0.7)
        ox, oy = self.rng.integers(0, 64, 2)
        W, H = self.cfg.size
        n = self.noise[oy:oy + H, ox:ox + W]
        return cv2.add(img, cv2.merge([n, n, n]), dtype=cv2.CV_8U)


@dataclass
class _Stream:
    latency: float
    frames: deque = field(default_factory=lambda: deque(maxlen=64))
    latest: Frame | None = None

    def push(self, t: float, img: np.ndarray, index: int, jitter: float = 0.0) -> None:
        self.frames.append((t + self.latency + jitter, img, index))

    def deliver(self, t: float) -> Frame | None:
        while self.frames and self.frames[0][0] <= t + 1e-9:
            due, img, i = self.frames.popleft()
            self.latest = Frame(img, i, due)
        return self.latest


class DrawWorld:
    """Vehicle physics plus both cameras on one simulated clock."""

    PHYSICS_DT = 0.0025

    def __init__(self, vehicle: VehicleParams, area: tuple[float, float], camera: CameraModel,
                 cfg: OverheadConfig | None = None, layout: MarkerLayout | None = None, seed: int = 0) -> None:
        self.cfg, self.layout, self.area = cfg or OverheadConfig(), layout or MarkerLayout(), area
        self.vehicle = Vehicle(replace(vehicle))
        self.camera = camera
        self.faults = Faults()
        self.rng = np.random.default_rng(seed)
        self.floor = FloorTexture(area, self.layout, seed)
        self._clean = self.floor.image
        self._obstacle: tuple | None = None
        self.over = OverheadRenderer(self.floor, area, self.layout, self.cfg, vehicle, seed)
        self.fpv = FpvRenderer(self.floor, camera, artifacts=CameraArtifacts(pitch_jitter_px=1.0, jpeg_quality=None),
                               seed=seed) if self.cfg.fpv else None
        self._s_over, self._s_fpv = _Stream(self.cfg.latency_s), _Stream(self.cfg.fpv_latency_s)
        self.t, self.k = 0.0, 0
        self._bumped = False
        self._frozen: np.ndarray | None = None

    def place(self, x: float, y: float, yaw: float) -> None:
        t = self.vehicle.t
        self.vehicle.reset(x, y, yaw)
        self.vehicle.t = t

    def _apply_faults(self) -> None:
        f = self.faults
        if f.bump_camera != self._bumped:
            self._bumped = f.bump_camera
            self.over.set_pose(0.6 if f.bump_camera else 0.0)
        if f.obstacle != self._obstacle:
            self._obstacle = f.obstacle
            self.floor.image = self._clean.copy()
            if f.obstacle is not None:
                x, y = f.obstacle
                a, b = self.floor.px((x - 0.02, y + 0.02)), self.floor.px((x + 0.02, y - 0.02))
                cv2.rectangle(self.floor.image, a, b, (40, 60, 190), -1)
            self.over.background()

    def advance(self, cmd: Command, dt: float) -> None:
        self.vehicle.command(cmd if not self.faults.hold_car else Command(cmd.steering, 0.0))
        for _ in range(max(1, int(round(dt / self.PHYSICS_DT)))):
            self.vehicle.step(self.PHYSICS_DT)
        self.t = self.vehicle.t

    def capture(self) -> None:
        """Take one picture with both cameras now."""
        self._apply_faults()
        f, st = self.faults, self.vehicle.state
        self.k += 1
        if not f.stop_overhead and (self.k < 4 or self.rng.random() >= self.cfg.drop):
            if f.freeze_overhead and self._frozen is not None:
                img = self._frozen
            else:
                dx, dy = f.jump or (0.0, 0.0)
                img = self._frozen = self.over.render(st.x + dx, st.y + dy, st.yaw, f.cover_marker)
            self._s_over.push(self.t, img, self.k, float(self.rng.uniform(-1, 1)) * self.cfg.latency_jitter_s)
        if self.fpv is not None and not f.fpv_lost:
            self._s_fpv.push(self.t, self.fpv.render(st.x, st.y, st.yaw), self.k)

    def observe(self) -> DrawObservation:
        return DrawObservation(self._s_over.deliver(self.t), self._s_fpv.deliver(self.t))

    def empty_views(self, n: int = 5) -> list[np.ndarray]:
        """Grey pictures for the floor calibration (the car may be in view)."""
        st = self.vehicle.state
        return [cv2.cvtColor(self.over.render(st.x, st.y, st.yaw), cv2.COLOR_BGR2GRAY) for _ in range(n)]
