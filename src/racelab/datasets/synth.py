"""Synthetic road-segmentation data from the simulator (M6).

Every sample is an FPV frame rendered by the M3 renderer plus a pixel-exact label rendered
through the *same* lookup maps (``FpvRenderer.maps``): 1 = road surface (incl. painted
lines on it), 0 = everything else (verge, kerbs, floor, room). The label is ground truth
for the training/evaluation side only; controllers never see it.

Domain randomisation (what we do not know about the real class / camera):

* tracks: procedural (M3), Track Studio families (fourier / blob / fillet, random
  difficulty), and the traced class mat (``tracks/class_mat.json``) with a random scale;
* road width, mat/verge/floor/line colours (``TrackStyle.random``), dashed or solid lines;
* camera: height, horizontal FOV, horizon (pitch), roll and vertical jitter;
* photometric: exposure, white balance, vignetting, noise, blur, JPEG (``CameraArtifacts``),
  random shadows and glare blobs on the floor;
* backdrop above the horizon: random "room" made of gradients and rectangles, or crops
  from real videos' upper image part if ``backdrop_images`` are given (no road there);
* pose: anywhere along the track, lateral offset up to the road edge and beyond,
  heading error up to ~±35 deg (recovery situations).

Deterministic per ``seed``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from pathlib import Path

import cv2
import numpy as np

from racelab.perception.camera import CameraModel
from racelab.simulation.render import CameraArtifacts, FpvRenderer, WorldMap
from racelab.simulation.track import GeneratorParams, Track, TrackStyle, generate

ROOT = Path(__file__).resolve().parents[3]
CAMERA = ROOT / "configs" / "camera" / "xk6401_provisional.json"
CLASS_MAT = ROOT / "tracks" / "class_mat.json"


@dataclass
class SynthConfig:
    out_w: int = 320
    out_h: int = 176
    render_w: int = 640
    render_h: int = 360
    samples_per_track: int = 16
    random_style_p: float = 0.4          # else a jittered printed-mat look
    class_mat_p: float = 0.25
    width_range: tuple[float, float] = (0.20, 0.34)
    lateral_frac: float = 0.65           # |d| up to this fraction of the road width (0.5 = edge)
    yaw_std_deg: float = 14.0
    yaw_max_deg: float = 35.0
    height_jitter: float = 0.15          # relative
    hfov_jitter_deg: float = 8.0
    horizon_jitter: float = 0.04         # fraction of the image height
    roll_std_deg: float = 2.0
    shadow_p: float = 0.35
    glare_p: float = 0.2
    decor_p: float = 0.8                 # printed-mat clutter on the verge + road markings
    backdrop_images: list[np.ndarray] = field(default_factory=list)   # BGR, any size


def label_world(world: WorldMap) -> np.ndarray:
    """uint8 top-down label map (255 = road) aligned with ``world.image``."""
    lab = np.zeros(world.image.shape[:2], np.uint8)
    world._poly(lab, world.track.centre, 255, world.track.width)
    return lab


def mat_like_style(rng: np.random.Generator) -> TrackStyle:
    """Printed-mat look (dark road, light lines, coloured verge) with jitter - closer to the
    class mats than fully random colours."""
    def jit(c, s):
        return tuple(int(v) for v in np.clip(np.array(c) + rng.normal(0, s, 3), 0, 255))
    g = float(rng.uniform(25, 90))
    road = jit((g, g + rng.uniform(0, 12), g + rng.uniform(0, 30)), 6)
    verge = [(205, 185, 120), (230, 160, 80), (90, 170, 70), (60, 70, 85), (200, 200, 200)]
    ground = jit(verge[int(rng.integers(len(verge)))], 18)
    line = jit((235, 235, 235), 12)
    return TrackStyle(road=road, ground=ground, floor=jit((190, 160, 120), 40), edge_line=line,
                      centre_line=line if rng.random() < 0.8 else jit((235, 200, 40), 15),
                      kerb_a=jit((210, 40, 40), 20), kerb_b=jit((235, 235, 235), 10),
                      grass=jit((90, 190, 60), 25), centre_dashed=bool(rng.random() < 0.85),
                      draw_centre=bool(rng.random() < 0.9), texture_noise=float(rng.uniform(2, 12)))


def _random_track(rng: np.random.Generator, cfg: SynthConfig) -> Track:
    """A random track; a generator that gives up (rare seeds) just means another draw."""
    for _ in range(20):
        try:
            return _random_track_once(rng, cfg)
        except Exception:
            continue
    from racelab.simulation.track import oval
    return oval(width=float(rng.uniform(*cfg.width_range)))


def _random_track_once(rng: np.random.Generator, cfg: SynthConfig) -> Track:
    style = TrackStyle.random(rng) if rng.random() < cfg.random_style_p else mat_like_style(rng)
    width = float(rng.uniform(*cfg.width_range))
    r = rng.random()
    if r < cfg.class_mat_p and CLASS_MAT.is_file():
        from racelab.track_studio.spec import TrackSpec
        spec = TrackSpec.load(CLASS_MAT)
        k = width / spec.width                       # same shape, other scale
        spec = spec._replace(control_points=spec.control_points * k, width=width, style=style)
        return spec.to_track()
    seed = int(rng.integers(0, 2**31 - 1))
    if r < cfg.class_mat_p + 0.35:
        return generate(seed, GeneratorParams(width=width, size=(float(rng.uniform(1.2, 2.2)),
                                                                   float(rng.uniform(0.9, 1.6)))), style=style)
    from racelab.track_studio.generator import FAMILIES, StudioGenParams, generate_spec
    fam = FAMILIES[int(rng.integers(len(FAMILIES)))]
    p = StudioGenParams(family=fam, difficulty=float(rng.uniform(0, 1)), width=width,
                        size=(float(rng.uniform(1.2, 2.4)), float(rng.uniform(0.9, 1.8))), max_tries=200)
    spec, _ = generate_spec(seed, p)
    spec.style = style
    return spec.to_track()


def _random_backdrop(rng: np.random.Generator, w: int, h: int, cfg: SynthConfig) -> np.ndarray:
    if cfg.backdrop_images and rng.random() < 0.6:
        src = cfg.backdrop_images[int(rng.integers(len(cfg.backdrop_images)))]
        H, W = src.shape[:2]
        top = src[: max(2, int(H * 0.4))]                 # upper 40 %: room, above the horizon (0.555)
        img = cv2.resize(top, (w, h), interpolation=cv2.INTER_AREA)
        return cv2.flip(img, 1) if rng.random() < 0.5 else img
    a, b = rng.integers(40, 240, 3), rng.integers(40, 240, 3)
    f = np.linspace(0, 1, h, dtype=np.float32)[:, None, None]
    img = (a * (1 - f) + b * f).astype(np.float32)
    img = np.broadcast_to(img, (h, w, 3)).copy()
    for _ in range(int(rng.integers(3, 14))):               # furniture / people / doors
        x0, y0 = int(rng.integers(0, w)), int(rng.integers(0, h))
        x1, y1 = x0 + int(rng.integers(10, w // 3)), y0 + int(rng.integers(10, h))
        cv2.rectangle(img, (x0, y0), (x1, y1), tuple(int(v) for v in rng.integers(0, 256, 3)), -1)
    return np.clip(img, 0, 255).astype(np.uint8)


def decorate_world(world: WorldMap, label: np.ndarray, rng: np.random.Generator) -> None:
    """Printed-play-mat look (the real class mat): busy pictures on the verge (trees, lawns,
    buildings, crossings, stripes) and markings on the road (zebra crossings, arrows,
    stop lines). Everything is drawn into ``world.image`` only; the label is the road
    polygon and does not change - road markings stay road, verge pictures stay not-road."""
    img = world.image
    H, W = img.shape[:2]
    res = world.res
    road = label > 0
    # ---- verge clutter (masked to not-road)
    clut = img.copy()
    n = int(rng.integers(40, 160)) * max(1, (H * W) // (800 * 800))
    for _ in range(n):
        col = tuple(int(v) for v in rng.integers(0, 256, 3))
        c = (int(rng.integers(0, W)), int(rng.integers(0, H)))
        r = int(rng.uniform(0.01, 0.12) / res)
        k = rng.random()
        if k < 0.35:                                        # trees / bushes / lawns
            cv2.ellipse(clut, c, (r, max(2, int(r * rng.uniform(0.4, 1)))), float(rng.uniform(0, 180)), 0, 360, col, -1)
        elif k < 0.6:                                       # buildings / parking lots
            cv2.rectangle(clut, (c[0] - r, c[1] - r // 2), (c[0] + r, c[1] + r // 2), col, -1)
        elif k < 0.8:                                       # stripes / kerbs / fences
            ang = rng.uniform(0, np.pi)
            for j in range(int(rng.integers(3, 9))):
                off = j * max(2, r // 3)
                p0 = (int(c[0] + off * np.cos(ang + 1.57)), int(c[1] + off * np.sin(ang + 1.57)))
                p1 = (int(p0[0] + r * np.cos(ang)), int(p0[1] + r * np.sin(ang)))
                cv2.line(clut, p0, p1, col if j % 2 else (240, 240, 240), max(1, r // 6))
        else:                                               # small details / text-like blobs
            for _ in range(int(rng.integers(3, 10))):
                q = (c[0] + int(rng.integers(-r, r + 1)), c[1] + int(rng.integers(-r, r + 1)))
                cv2.circle(clut, q, max(1, r // 5), tuple(int(v) for v in rng.integers(0, 256, 3)), -1)
    # keep a strip along the road edge untouched sometimes (edge line / kerb stays visible)
    keep = road
    if rng.random() < 0.6:
        keep = cv2.dilate(road.astype(np.uint8), np.ones((5, 5), np.uint8),
                          iterations=max(1, int(0.008 / res))) > 0
    img[~keep] = clut[~keep]
    # ---- road markings (masked to road)
    mk = img.copy()
    tr = world.track
    white = tuple(int(v) for v in np.clip(rng.normal(235, 12, 3), 150, 255))
    for _ in range(int(rng.integers(2, 10))):
        s = float(rng.uniform(0, tr.length))
        x, y, h = tr.pose_at(s, 0.0)
        fwd, right = np.array([np.cos(h), np.sin(h)]), np.array([np.sin(h), -np.cos(h)])
        k = rng.random()
        if k < 0.5:                                         # zebra crossing: bars along the road
            for j in np.arange(-tr.width / 2 + 0.02, tr.width / 2 - 0.01, 0.035):
                a = np.array([x, y]) + right * j
                quad = np.array([a - fwd * 0.03, a + fwd * 0.03, a + fwd * 0.03 + right * 0.018,
                                 a - fwd * 0.03 + right * 0.018])
                cv2.fillPoly(mk, [np.round(world.to_px(quad)).astype(np.int32)], white)
        elif k < 0.8:                                       # chevron arrows
            for j in range(3):
                a = np.array([x, y]) + fwd * (0.05 * j)
                pts = np.array([a - right * 0.05 - fwd * 0.03, a, a + right * 0.05 - fwd * 0.03])
                cv2.polylines(mk, [np.round(world.to_px(pts)).astype(np.int32)], False, white,
                              max(1, int(0.012 / res)))
        else:                                               # stop line / chequered start line
            a = np.array([x, y])
            quad = np.array([a - right * tr.width / 2, a + right * tr.width / 2,
                             a + right * tr.width / 2 + fwd * 0.02, a - right * tr.width / 2 + fwd * 0.02])
            cv2.fillPoly(mk, [np.round(world.to_px(quad)).astype(np.int32)], white)
    img[road] = mk[road]


class SynthRoadGenerator:
    """Endless (image, label) generator. ``next()`` -> (BGR uint8 out_h x out_w x 3,
    uint8 out_h x out_w label in {0, 1})."""

    def __init__(self, seed: int = 0, cfg: SynthConfig | None = None, camera: CameraModel | None = None) -> None:
        self.cfg = cfg or SynthConfig()
        self.rng = np.random.default_rng(seed)
        self.base_cam = camera or CameraModel.load(CAMERA)
        self._left = 0
        self._world = self._label = self._rend = None

    def _new_scene(self) -> None:
        cfg, rng = self.cfg, self.rng
        tr = _random_track(rng, cfg)
        self._world = WorldMap(tr, res=0.003, margin=0.8, seed=int(rng.integers(1 << 30)))
        self._label = label_world(self._world)
        if rng.random() < cfg.decor_p:
            decorate_world(self._world, self._label, rng)
        cam = replace(self.base_cam,
                      height_m=self.base_cam.height_m * float(1 + rng.uniform(-1, 1) * cfg.height_jitter),
                      hfov_deg=self.base_cam.hfov_deg + float(rng.uniform(-1, 1) * cfg.hfov_jitter_deg),
                      horizon_frac=self.base_cam.horizon_frac + float(rng.uniform(-1, 1) * cfg.horizon_jitter))
        art = CameraArtifacts(pitch_jitter_px=0.0,               # geometric jitter applied to both below
                              defocus_sigma=float(rng.uniform(0, 1.5)),
                              exposure_std=0.15, wb_std=0.08, noise_std=float(rng.uniform(1, 8)),
                              vignette=float(rng.uniform(0, 0.5)),
                              jpeg_quality=int(rng.integers(30, 90)))
        self._rend = FpvRenderer(self._world, cam, cfg.render_w, cfg.render_h, artifacts=art,
                                 seed=int(rng.integers(1 << 30)))
        self._rend.backdrop = _random_backdrop(rng, cfg.render_w, cfg.render_h, cfg)
        self._left = cfg.samples_per_track

    def next(self) -> tuple[np.ndarray, np.ndarray]:
        if self._left <= 0:
            self._new_scene()
        self._left -= 1
        cfg, rng, tr = self.cfg, self.rng, self._world.track
        s = float(rng.uniform(0, tr.length))
        d = float(rng.uniform(-1, 1) * cfg.lateral_frac * tr.width)
        x, y, yaw = tr.pose_at(s, d)
        dyaw = float(np.clip(rng.normal(0, cfg.yaw_std_deg), -cfg.yaw_max_deg, cfg.yaw_max_deg))
        yaw += math.radians(dyaw)
        # the renderer's pose is the rear axle: step back so the camera sits at (x, y)
        ahead = self._rend.ahead
        x, y = x - ahead * math.cos(yaw), y - ahead * math.sin(yaw)
        img = self._rend.render(x, y, yaw, yaw_rate=float(rng.normal(0, 0.8)))
        mx, my = self._rend.maps(x, y, yaw)
        lab = cv2.remap(self._label, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        lab[self._rend.sky_mask.astype(bool)] = 0
        img = self._photometric(img)
        img, lab = self._geometric(img, lab)
        img = cv2.resize(img, (cfg.out_w, cfg.out_h), interpolation=cv2.INTER_AREA)
        lab = cv2.resize(lab, (cfg.out_w, cfg.out_h), interpolation=cv2.INTER_AREA)
        return img, (lab >= 128).astype(np.uint8)

    def _photometric(self, img: np.ndarray) -> np.ndarray:
        rng, h, w = self.rng, img.shape[0], img.shape[1]
        horizon = int(self._rend.cam.horizon_frac * h)
        if rng.random() < self.cfg.shadow_p:               # soft shadow polygon on the floor
            m = np.zeros((h, w), np.float32)
            pts = np.stack([rng.integers(0, w, 5), rng.integers(horizon, h, 5)], 1).astype(np.int32)
            cv2.fillPoly(m, [cv2.convexHull(pts)], 1.0)
            m = cv2.GaussianBlur(m, (0, 0), float(rng.uniform(5, 25)))
            img = (img * (1 - float(rng.uniform(0.2, 0.6)) * m[..., None])).astype(np.uint8)
        if rng.random() < self.cfg.glare_p:                # specular glare (laminated mats)
            m = np.zeros((h, w), np.float32)
            c = (int(rng.integers(0, w)), int(rng.integers(horizon, h)))
            cv2.ellipse(m, c, (int(rng.integers(20, 160)), int(rng.integers(8, 50))),
                        float(rng.uniform(0, 180)), 0, 360, 1.0, -1)
            m = cv2.GaussianBlur(m, (0, 0), float(rng.uniform(8, 30)))
            img = np.clip(img + float(rng.uniform(60, 160)) * m[..., None], 0, 255).astype(np.uint8)
        return img

    def _geometric(self, img: np.ndarray, lab: np.ndarray):
        rng, h, w = self.rng, img.shape[0], img.shape[1]
        ang = float(rng.normal(0, self.cfg.roll_std_deg))
        dy = float(rng.normal(0, 4.0))
        M = cv2.getRotationMatrix2D((w / 2, h / 2), ang, 1.0)
        M[1, 2] += dy
        img = cv2.warpAffine(img, M, (w, h), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        lab = cv2.warpAffine(lab, M, (w, h), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        if rng.random() < 0.5:                               # mirror: left/right turns balanced
            img, lab = cv2.flip(img, 1), cv2.flip(lab, 1)
        return img, lab


def load_backdrops(video_paths: list[str | Path], per_video: int = 20, seed: int = 0) -> list[np.ndarray]:
    """Frames from real videos (upper half used as room backdrop). Local files only."""
    rng = np.random.default_rng(seed)
    out = []
    for p in video_paths:
        cap = cv2.VideoCapture(str(p))
        n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        for i in sorted(rng.choice(max(1, n), size=min(per_video, max(1, n)), replace=False)):
            cap.set(cv2.CAP_PROP_POS_FRAMES, int(i))
            ok, f = cap.read()
            if ok:
                out.append(cv2.resize(f, (640, 360), interpolation=cv2.INTER_AREA))
        cap.release()
    return out
