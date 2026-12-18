"""Track Studio web API + page (M5).

    GET  /studio                         editor page
    GET  /api/studio/tracks              saved tracks [{name, length, width, ok}]
    GET  /api/studio/tracks/{name}       one saved spec
    POST /api/studio/tracks              save {spec, overwrite?}
    DELETE /api/studio/tracks/{name}     delete a saved track
    POST /api/studio/build               {spec, vehicle?} -> sampled geometry + feasibility
    POST /api/studio/generate            {seed, family, difficulty, width, size, clockwise, random_style}
    POST /api/studio/import              {image_b64, road_width_m?, metres_per_px?, seed_px?, name?}
    POST /api/studio/fpv                 {spec, s, d} -> FPV preview (JPEG, base64) from the sim renderer

Tracks live as JSON files (schema v2, readable by ``simulation.track.Track.load``) in one
directory (default ``tracks/`` at the repo root). Names are restricted to
``[A-Za-z0-9_-]`` so a request can never address a path outside that directory.
"""

from __future__ import annotations

import base64
import binascii
import math
from pathlib import Path

import cv2
import numpy as np
from fastapi import APIRouter, Body, FastAPI, HTTPException
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from racelab.simulation.vehicle import VehicleParams
from racelab.track_studio.feasibility import FeasibilityLimits, check_track
from racelab.track_studio.generator import FAMILIES, GenerationError, StudioGenParams, generate_spec
from racelab.track_studio.image_import import ImportError_, import_image
from racelab.track_studio.spec import NAME_RE, TrackSpec, TrackSpecError

ROOT = Path(__file__).resolve().parents[3]
STATIC = Path(__file__).resolve().parent / "static"
TRACKS_DIR = ROOT / "tracks"
MAX_IMAGE_BYTES = 12 * 1024 * 1024
MAX_CONTROL_POINTS = 400

# vehicle fields a client may override for the feasibility check (what-if, e.g. the
# provisional real-car left lock); everything else keeps the sim defaults
VEHICLE_KEYS = ("steer_full_left_deg", "steer_full_right_deg", "steer_offset_deg", "wheelbase", "width")


def _spec_from(body: dict) -> TrackSpec:
    d = body.get("spec", body)
    if not isinstance(d, dict):
        raise HTTPException(400, "spec must be an object")
    cp = d.get("control_points")
    if isinstance(cp, list) and len(cp) > MAX_CONTROL_POINTS:
        raise HTTPException(400, f"at most {MAX_CONTROL_POINTS} control points")
    try:
        return TrackSpec.from_dict({"schema_version": 2, **d})
    except (TrackSpecError, ValueError) as e:
        raise HTTPException(400, str(e)) from e


def _vehicle_from(body: dict) -> VehicleParams:
    over = body.get("vehicle") or {}
    if not isinstance(over, dict):
        raise HTTPException(400, "vehicle must be an object")
    kw = {}
    for k in VEHICLE_KEYS:
        if k in over:
            try:
                v = float(over[k])
            except (TypeError, ValueError) as e:
                raise HTTPException(400, f"vehicle.{k} must be a number") from e
            if not math.isfinite(v):
                raise HTTPException(400, f"vehicle.{k} must be finite")
            kw[k] = v
    if not 0.5 <= kw.get("steer_full_left_deg", 25) <= 60 or not 0.5 <= kw.get("steer_full_right_deg", 25) <= 60:
        raise HTTPException(400, "steering full-scale must be within 0.5..60 deg")
    return VehicleParams(**kw)


def _geometry(spec: TrackSpec, vehicle: VehicleParams, max_extent=None) -> dict:
    tr = spec.to_track()
    lim = FeasibilityLimits.from_vehicle(vehicle, max_extent=max_extent)
    rep = check_track(tr, lim)
    step = max(1, int(0.01 / tr.ds))
    c, n = tr.centre[::step], tr.normal_right[::step]
    hw = tr.width / 2
    return {
        "spec": spec.to_dict(include_centre=False),
        "centre": c.round(4).tolist(),
        "left": (c - hw * n).round(4).tolist(),
        "right": (c + hw * n).round(4).tolist(),
        "s": tr.s[::step].round(4).tolist(),
        "length": round(tr.length, 4),
        "min_radius": None if not math.isfinite(tr.min_radius()) else round(tr.min_radius(), 4),
        "ccw": spec.is_ccw,
        "bounds": [round(v, 4) for v in tr.bounds()],
        "feasibility": rep.to_dict(),
    }


def _track_path(name: str, tracks_dir: Path) -> Path:
    if not NAME_RE.match(name):
        raise HTTPException(400, "invalid track name")
    return tracks_dir / f"{name}.json"


def create_studio_router(tracks_dir: Path = TRACKS_DIR) -> APIRouter:
    r = APIRouter()
    tracks_dir = Path(tracks_dir)

    @r.get("/studio")
    async def studio_page():
        return FileResponse(STATIC / "studio.html")

    @r.get("/api/studio/meta")
    async def meta():
        vp = VehicleParams()
        return {"families": list(FAMILIES), "vehicle_defaults": {k: getattr(vp, k) for k in VEHICLE_KEYS},
                "tracks_dir": str(tracks_dir)}

    @r.get("/api/studio/tracks")
    async def list_tracks():
        out = []
        if tracks_dir.is_dir():
            for p in sorted(tracks_dir.glob("*.json")):
                try:
                    sp = TrackSpec.load(p)
                    tr = sp.to_track()
                    out.append({"name": p.stem, "length": round(tr.length, 3), "width": sp.width,
                                "kind": sp.source.get("kind", "?")})
                except Exception as e:   # a broken file must not break the list
                    out.append({"name": p.stem, "error": str(e)[:200]})
        return out

    @r.get("/api/studio/tracks/{name}")
    async def get_track(name: str):
        p = _track_path(name, tracks_dir)
        if not p.is_file():
            raise HTTPException(404, "no such track")
        try:
            sp = TrackSpec.load(p)
        except (TrackSpecError, ValueError) as e:
            raise HTTPException(422, f"cannot read {name}: {e}") from e
        return _geometry(sp, VehicleParams())

    @r.post("/api/studio/tracks")
    async def save_track(body: dict = Body(...)):
        sp = _spec_from(body)
        p = _track_path(sp.name, tracks_dir)
        if p.exists() and body.get("overwrite") is not True:
            raise HTTPException(409, f"track '{sp.name}' exists (send overwrite: true)")
        sp.save(p)
        return {"saved": sp.name, "path": str(p)}

    @r.delete("/api/studio/tracks/{name}")
    async def delete_track(name: str):
        p = _track_path(name, tracks_dir)
        if not p.is_file():
            raise HTTPException(404, "no such track")
        p.unlink()
        return {"deleted": name}

    @r.post("/api/studio/build")
    async def build(body: dict = Body(...)):
        sp = _spec_from(body)
        ext = body.get("max_extent")
        if ext is not None:
            try:
                ext = (float(ext[0]), float(ext[1]))
            except (TypeError, ValueError, IndexError) as e:
                raise HTTPException(400, "max_extent must be [x, y] in metres") from e
        return _geometry(sp, _vehicle_from(body), ext)

    @r.post("/api/studio/generate")
    async def generate(body: dict = Body(default={})):
        try:
            size = body.get("size", (1.6, 1.1))
            p = StudioGenParams(family=str(body.get("family", "fillet")),
                                difficulty=float(body.get("difficulty", 0.5)),
                                width=float(body.get("width", 0.27)),
                                size=(float(size[0]), float(size[1])),
                                clockwise=bool(body.get("clockwise", False)),
                                random_style=bool(body.get("random_style", False)))
            if not (0.3 <= p.size[0] <= 20 and 0.3 <= p.size[1] <= 20):
                raise ValueError("size must be within 0.3..20 m")
            vp = _vehicle_from(body)
            spec, _ = generate_spec(int(body.get("seed", 0)), p, vp)
        except (ValueError, TypeError, IndexError) as e:
            raise HTTPException(400, str(e)) from e
        except GenerationError as e:
            raise HTTPException(422, str(e)) from e
        return _geometry(spec, vp)

    @r.post("/api/studio/import")
    async def import_(body: dict = Body(...)):
        b64 = body.get("image_b64")
        if not isinstance(b64, str):
            raise HTTPException(400, "image_b64 (base64 image) required")
        if "," in b64[:100]:             # data URL prefix
            b64 = b64.split(",", 1)[1]
        if len(b64) > MAX_IMAGE_BYTES * 4 // 3 + 4:
            raise HTTPException(413, "image too large")
        try:
            raw = base64.b64decode(b64, validate=True)
        except (binascii.Error, ValueError) as e:
            raise HTTPException(400, "image_b64 is not valid base64") from e
        img = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            raise HTTPException(400, "not a decodable image (PNG/JPEG)")

        def opt(k):
            v = body.get(k)
            return None if v in (None, "") else float(v)
        try:
            seed = body.get("seed_px")
            seed = None if seed is None else (int(seed[0]), int(seed[1]))
            res = import_image(img, road_width_m=opt("road_width_m"), metres_per_px=opt("metres_per_px"),
                               seed_px=seed, name=str(body.get("name") or "imported"))
        except (ImportError_, TrackSpecError, ValueError, TypeError) as e:
            raise HTTPException(422, str(e)) from e
        vis = cv2.resize(img, (res.mask.shape[1], res.mask.shape[0]))
        vis[res.mask > 0] = (0.5 * vis[res.mask > 0] + np.array([0, 90, 0])).astype(np.uint8)
        cv2.polylines(vis, [res.centre_px.astype(np.int32)], True, (0, 0, 255), 2)
        ok, jpg = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 80])
        out = _geometry(res.spec, VehicleParams())
        out["import"] = {"preview_jpg_b64": base64.b64encode(jpg.tobytes()).decode(),
                         "metres_per_px": res.metres_per_px, "scale_source": res.scale_source,
                         "width_px": res.width_px}
        return out

    @r.post("/api/studio/fpv")
    async def fpv(body: dict = Body(...)):
        from racelab.perception.camera import CameraModel
        from racelab.simulation.render import FpvRenderer, WorldMap
        sp = _spec_from(body)
        tr = sp.to_track()
        try:
            s, d = float(body.get("s", 0.0)), float(body.get("d", 0.0))
        except (TypeError, ValueError) as e:
            raise HTTPException(400, "s and d must be numbers") from e
        if not (math.isfinite(s) and math.isfinite(d)):
            raise HTTPException(400, "s and d must be finite")
        cam = CameraModel.load(ROOT / "configs/camera/xk6401_provisional.json")
        rend = FpvRenderer(WorldMap(tr, res=0.003), cam, 640, 360)
        x, y, yaw = tr.pose_at(s, max(-tr.width, min(tr.width, d)))
        img = rend.render(x, y, yaw)
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85])
        return {"jpg_b64": base64.b64encode(jpg.tobytes()).decode()}

    return r


def create_studio_app(tracks_dir: Path = TRACKS_DIR) -> FastAPI:
    """Standalone Track Studio (no car, no live session)."""
    app = FastAPI(title="racelab track studio")
    app.include_router(create_studio_router(tracks_dir))
    app.mount("/static", StaticFiles(directory=STATIC), name="static")

    @app.get("/")
    async def root():
        return FileResponse(STATIC / "studio.html")
    return app
