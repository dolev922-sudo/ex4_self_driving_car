"""Road annotation page for real frames (M6).

    GET  /annotate                          page
    GET  /api/annotate/frames               [{id, clip, status}]
    GET  /api/annotate/image/{id}           JPEG
    GET  /api/annotate/label/{id}           annotation JSON (404 if none)
    POST /api/annotate/label/{id}           save annotation (schema 1)
    POST /api/annotate/prefill/{id}         polygons proposed by the newest road model (501 if none)

Frames are created with ``scripts/real_frames.py extract``. Everything stays on the laptop
(``datasets/real``); frame ids are restricted to ``<clip>_f<6 digits>``.
"""

from __future__ import annotations

import json
from pathlib import Path

import cv2
from fastapi import APIRouter, Body, FastAPI, HTTPException
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from racelab.datasets import real

STATIC = Path(__file__).resolve().parent / "static"


def create_annotate_router(root: Path | None = None) -> APIRouter:
    root = Path(root) if root else real.REAL_DIR
    r = APIRouter()
    seg_cache: dict = {}

    def paths(fid: str):
        try:
            return real.frame_paths(fid, root)
        except ValueError as e:
            raise HTTPException(400, str(e)) from e

    @r.get("/annotate")
    def page():
        return FileResponse(STATIC / "annotate.html")

    @r.get("/api/annotate/frames")
    def frames():
        return real.list_frames(root)

    @r.get("/api/annotate/image/{fid}")
    def image(fid: str):
        ip, _, _ = paths(fid)
        if not ip.is_file():
            raise HTTPException(404, "no such frame")
        return FileResponse(ip, media_type="image/jpeg")

    @r.get("/api/annotate/label/{fid}")
    def get_label(fid: str):
        _, jp, _ = paths(fid)
        if not jp.is_file():
            raise HTTPException(404, "no label")
        return json.loads(jp.read_text(encoding="utf-8"))

    @r.post("/api/annotate/label/{fid}")
    def put_label(fid: str, ann: dict = Body(...)):
        ip, _, _ = paths(fid)
        if not ip.is_file():
            raise HTTPException(404, "no such frame")
        try:
            real.save_annotation(fid, ann, root)
        except ValueError as e:
            raise HTTPException(400, str(e)) from e
        return {"ok": True}

    @r.post("/api/annotate/prefill/{fid}")
    def prefill(fid: str):
        ip, _, _ = paths(fid)
        img = cv2.imread(str(ip)) if ip.is_file() else None
        if img is None:
            raise HTTPException(404, "no such frame")
        if "seg" not in seg_cache:
            try:
                from racelab.perception.neural import load_default_segmenter
                seg_cache["seg"] = load_default_segmenter()
            except Exception:                       # torch missing etc.
                seg_cache["seg"] = None
        seg = seg_cache["seg"]
        if seg is None:
            raise HTTPException(501, "no trained road model (models/road_unet) - draw by hand")
        prob = seg.predict(img)
        return {"polygons": real.mask_to_polygons((prob > 0.5).astype("uint8")),
                "model": Path(seg.info.path).name}

    return r


def create_annotate_app(root: Path | None = None) -> FastAPI:
    app = FastAPI(title="racelab annotate")
    app.include_router(create_annotate_router(root))
    app.mount("/static", StaticFiles(directory=STATIC), name="static")
    return app
