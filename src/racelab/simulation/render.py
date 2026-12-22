"""Planar-world rendering: track texture -> FPV camera image (D-001).

1. ``WorldMap`` rasterizes the track once into a top-down RGB texture (2 mm/px):
   verge, road with printed-mat grain, edge lines, dashed/solid centreline, kerbs.
2. ``FpvRenderer`` precomputes, for every output pixel, the ground point the camera ray
   hits (camera frame, via the same ``CameraModel`` the perception uses — so lens model,
   horizon and pitch are identical by construction). Per frame it only transforms those
   points by the car pose and samples the texture with ``cv2.remap``.
3. ``CameraArtifacts`` adds what the real FPV stream shows: pitch jitter, motion blur,
   defocus blur, exposure/white-balance drift, vignetting, sensor noise, JPEG blocking.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

from racelab.perception.camera import CameraModel
from racelab.simulation.track import Track


def _bgr(rgb) -> tuple[int, int, int]:
    return int(rgb[2]), int(rgb[1]), int(rgb[0])


class WorldMap:
    def __init__(self, track: Track, res: float = 0.002, margin: float = 0.6, seed: int = 0) -> None:
        self.track, self.res = track, res
        tex = getattr(track, "texture", None)
        if tex:
            img = cv2.imread(str(tex["path"]), cv2.IMREAD_COLOR)
            if img is None:
                raise FileNotFoundError(f"track texture not readable: {tex['path']}")
            self.res, self.x0, self.y1 = float(tex["res"]), float(tex["x0"]), float(tex["y1"])
            self.h, self.w = img.shape[:2]
            self.image = img
            return
        x0, y0, x1, y1 = track.bounds(margin)
        self.x0, self.y1 = x0, y1
        self.w = int(math.ceil((x1 - x0) / res))
        self.h = int(math.ceil((y1 - y0) / res))
        self.image = self._rasterize(np.random.default_rng(seed))

    def to_px(self, xy: np.ndarray) -> np.ndarray:
        xy = np.asarray(xy, dtype=np.float64)
        return np.stack([(xy[..., 0] - self.x0) / self.res, (self.y1 - xy[..., 1]) / self.res], axis=-1)

    def _poly(self, img, pts, color, width_m, closed=True):
        p = np.round(self.to_px(pts) * 16).astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(img, [p], closed, color, max(1, int(round(width_m / self.res))), cv2.LINE_AA, shift=4)

    def _rasterize(self, rng: np.random.Generator) -> np.ndarray:
        tr, st = self.track, self.track.style
        img = np.empty((self.h, self.w, 3), np.uint8)
        img[:] = _bgr(st.floor)
        x0, y0, x1, y1 = tr.bounds(0.25)
        a = self.to_px(np.array([[x0, y1], [x1, y0]])).astype(int)
        cv2.rectangle(img, tuple(a[0]), tuple(a[1]), _bgr(st.ground), -1)  # the mat
        c, n = tr.centre, tr.normal_right
        hw = tr.width / 2
        # grass blobs on the verge (texture variety, like the real mat)
        for _ in range(int(tr.length * 3)):
            i = rng.integers(len(c))
            side = rng.choice([-1, 1])
            off = hw + rng.uniform(0.04, 0.2)
            p = self.to_px(c[i] + side * off * n[i]).astype(int)
            cv2.ellipse(img, tuple(p), (int(rng.uniform(10, 40)), int(rng.uniform(6, 20))),
                        float(rng.uniform(0, 180)), 0, 360, _bgr(st.grass), -1, cv2.LINE_AA)
        # road
        self._poly(img, c, _bgr(st.road), tr.width)
        if st.texture_noise > 0:
            road_mask = np.zeros((self.h, self.w), np.uint8)
            self._poly(road_mask, c, 255, tr.width)
            noise = rng.normal(0, st.texture_noise, (self.h, self.w, 1)).astype(np.float32)
            img = np.where(road_mask[..., None] > 0, np.clip(img + noise, 0, 255), img).astype(np.uint8)
        # kerbs on tight sections (outside the edge lines)
        k = np.abs(tr.curvature)
        blk = max(1, int(st.kerb_block / tr.ds))
        for side in (-1, 1):
            off = hw + st.kerb_w / 2
            for j0 in range(0, len(c), blk):
                j1 = min(len(c), j0 + blk + 1)
                if k[j0:j1].max() < st.kerb_min_curv:
                    continue
                seg = c[j0:j1] + side * off * n[j0:j1]
                col = st.kerb_a if (j0 // blk) % 2 == 0 else st.kerb_b
                self._poly(img, seg, _bgr(col), st.kerb_w, closed=False)
        # edge lines (inside the road edge)
        for side in (-1, 1):
            self._poly(img, c + side * (hw - st.edge_line_w / 2) * n, _bgr(st.edge_line), st.edge_line_w)
        # centreline
        if st.draw_centre:
            if st.centre_dashed:
                period = st.dash_len + st.dash_gap
                on = (tr.s % period) < st.dash_len
                j = 0
                while j < len(c):
                    if on[j]:
                        j1 = j
                        while j1 + 1 < len(c) and on[j1 + 1]:
                            j1 += 1
                        self._poly(img, c[j:j1 + 1], _bgr(st.centre_line), st.centre_line_w, closed=False)
                        j = j1 + 1
                    else:
                        j += 1
            else:
                self._poly(img, c, _bgr(st.centre_line), st.centre_line_w)
        return img


@dataclass
class CameraArtifacts:
    pitch_jitter_px: float = 4.0       # std of vertical shift (bumps), output pixels
    defocus_sigma: float = 0.8
    motion_blur_gain: float = 0.6      # kernel px per (rad/s) of yaw rate
    exposure_std: float = 0.08
    wb_std: float = 0.04
    noise_std: float = 4.0
    vignette: float = 0.35
    jpeg_quality: int | None = 60      # None = off (stand-in for H.264/H.265 artefacts)
    sky_top: tuple[int, int, int] = (215, 205, 190)     # RGB, room walls (beige)
    sky_bottom: tuple[int, int, int] = (170, 150, 120)

    @staticmethod
    def off() -> "CameraArtifacts":
        return CameraArtifacts(0, 0, 0, 0, 0, 0, 0, None)


class FpvRenderer:
    def __init__(self, world: WorldMap, camera: CameraModel, width: int = 640, height: int = 360,
                 camera_ahead_of_rear_axle: float | None = None, max_range: float = 6.0,
                 artifacts: CameraArtifacts | None = None, seed: int = 0) -> None:
        self.world, self.cam = world, camera
        self.W, self.H = width, height
        self.ahead = camera.camera_ahead_of_rear_axle_m if camera_ahead_of_rear_axle is None else camera_ahead_of_rear_axle
        self.art = artifacts if artifacts is not None else CameraArtifacts()
        self.rng = np.random.default_rng(seed)
        cv2.setRNGSeed(seed)
        u, v = np.meshgrid(np.arange(width) + 0.5, np.arange(height) + 0.5)
        x, z = camera.image_to_ground(u, v, width, height)
        self.ground = np.isfinite(z) & (z > 0) & (z < max_range)
        self.xc = np.where(self.ground, x, 0).astype(np.float32)
        self.zc = np.where(self.ground, z, 0).astype(np.float32)
        tex = getattr(world.track, "texture", None) or {}
        top = np.array(_bgr(tex.get("sky_top", self.art.sky_top)), np.float32)
        bot = np.array(_bgr(tex.get("sky_bottom", self.art.sky_bottom)), np.float32)
        f = np.linspace(0, 1, height, dtype=np.float32)[:, None, None]
        self.backdrop = np.broadcast_to(top * (1 - f) + bot * f, (height, width, 3)).astype(np.uint8)
        yy, xx = np.mgrid[0:height, 0:width]
        r2 = ((xx - width / 2) / (width / 2)) ** 2 + ((yy - height / 2) / (height / 2)) ** 2
        vig = (1 - self.art.vignette * np.clip(r2 / 2, 0, 1)).astype(np.float32)
        self.vig3 = cv2.merge([vig, vig, vig])
        self.sky_mask = (~self.ground).astype(np.uint8)
        self._noise = np.empty((height, width, 3), np.float32)

    def maps(self, x: float, y: float, yaw: float) -> tuple[np.ndarray, np.ndarray]:
        """Image pixel -> world-map pixel lookup for the rear-axle pose (x, y, yaw); also used
        to render label maps with exactly the same geometry (M6 datasets)."""
        c, s = math.cos(yaw), math.sin(yaw)
        cx, cy = x + self.ahead * c, y + self.ahead * s
        # world = cam + z*forward + x*right; forward=(c,s), right=(s,-c)
        wx = cx + self.zc * c + self.xc * s
        wy = cy + self.zc * s - self.xc * c
        mx = ((wx - self.world.x0) / self.world.res).astype(np.float32)
        my = ((self.world.y1 - wy) / self.world.res).astype(np.float32)
        return mx, my

    def render(self, x: float, y: float, yaw: float, yaw_rate: float = 0.0,
               clean: bool = False) -> np.ndarray:
        """BGR uint8 frame for the rear-axle pose (x, y, yaw)."""
        mx, my = self.maps(x, y, yaw)
        img = cv2.remap(self.world.image, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT,
                        borderValue=_bgr(self.world.track.style.floor))
        cv2.copyTo(self.backdrop, self.sky_mask, img)
        if clean:
            return img
        return self._artifacts(img, yaw_rate)

    def _artifacts(self, img: np.ndarray, yaw_rate: float) -> np.ndarray:
        a, rng = self.art, self.rng
        if a.pitch_jitter_px > 0:
            dy = float(rng.normal(0, a.pitch_jitter_px))
            img = cv2.warpAffine(img, np.float32([[1, 0, 0], [0, 1, dy]]), (self.W, self.H),
                                 borderMode=cv2.BORDER_REPLICATE)
        k = int(abs(yaw_rate) * a.motion_blur_gain * self.W / 64)
        if k >= 2:
            ker = np.zeros((1, k), np.float32)
            ker[:] = 1.0 / k
            img = cv2.filter2D(img, -1, ker)
        if a.defocus_sigma > 0:
            img = cv2.GaussianBlur(img, (0, 0), a.defocus_sigma)
        # exposure / white balance / vignetting / noise with SIMD OpenCV ops (numpy RNG is
        # ~10x slower here)
        gain = (1 + rng.normal(0, a.exposure_std)) * (1 + rng.normal(0, a.wb_std, 3))
        f = cv2.multiply(img.astype(np.float32), self.vig3)
        f = cv2.multiply(f, (float(gain[0]), float(gain[1]), float(gain[2]), 0.0))
        if a.noise_std > 0:
            cv2.randn(self._noise, (0, 0, 0), (a.noise_std,) * 3)
            f = cv2.add(f, self._noise)
        img = cv2.convertScaleAbs(cv2.max(f, 0.0))
        if a.jpeg_quality:
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, a.jpeg_quality])
            img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        return img


def draw_topdown(world: WorldMap, pose: tuple[float, float, float], footprint=None,
                 trail: list | None = None, size: int = 480) -> np.ndarray:
    """External top-down view (for the interactive viewer / debugging)."""
    img = world.image.copy()
    if trail is not None and len(trail) > 1:
        p = np.round(world.to_px(np.asarray(trail))).astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(img, [p], False, (255, 0, 255), 2, cv2.LINE_AA)
    if footprint is not None:
        fp = world.to_px(np.asarray(footprint)[[0, 1, 3, 2]]).astype(np.int32)
        cv2.fillPoly(img, [fp], (0, 0, 255))
    x, y, yaw = pose
    a = world.to_px(np.array([x, y])).astype(int)
    b = world.to_px(np.array([x + 0.08 * math.cos(yaw), y + 0.08 * math.sin(yaw)])).astype(int)
    cv2.arrowedLine(img, tuple(a), tuple(b), (0, 255, 255), 3, tipLength=0.4)
    s = size / img.shape[0]  # output height == size
    return cv2.resize(img, (int(img.shape[1] * s), int(img.shape[0] * s)), interpolation=cv2.INTER_AREA)
