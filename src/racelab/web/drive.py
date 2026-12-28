"""Driving a drawn path (extension stage E3): used only when the server runs a ``DrawSession``.

    POST /api/drive/go       {"path": [[x, y], ...], "v_cap": m/s, "confirm": bool}
    POST /api/drive/place    {"x", "y", "yaw"}   simulator only: put the car somewhere
    POST /api/drive/fault    {"name": ...}       simulator only: make something go wrong
    GET  /api/drive/fpv.mjpg                     the car's own camera (small)

Stop, E-STOP and Acknowledge are the same endpoints as on the Live page.
"""

from __future__ import annotations

import asyncio

from fastapi import APIRouter, Body, HTTPException
from fastapi.responses import StreamingResponse

from racelab.live.draw_session import DriveRefused, DrawSession
from racelab.web.draw import SPEEDS, num, points


def mjpeg(slot, poll_s: float = 0.01) -> StreamingResponse:
    async def gen():
        last = -1
        while True:
            v = slot.version
            if v != last:
                jpg = slot.get()
                if jpg is not None:
                    last = v
                    yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpg)).encode()
                           + b"\r\n\r\n" + jpg + b"\r\n")
            await asyncio.sleep(poll_s)
    return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame")


def create_drive_router(session: DrawSession) -> APIRouter:
    r = APIRouter()

    @r.post("/api/drive/go")
    def go(body: dict = Body(...)):                 # plain def: the check runs in a worker thread
        if session.plant.kind != "sim" and body.get("confirm") is not True:
            raise HTTPException(400, "real car: confirm that the area is safe ({\"confirm\": true})")
        path = points(body, "path")
        v = None if body.get("v_cap") is None else num(body["v_cap"], "v_cap")
        if v is not None and not session.car.params.v_min_mps <= v <= max(SPEEDS):
            raise HTTPException(400, f"v_cap must be {session.car.params.v_min_mps} to {max(SPEEDS)} m/s")
        try:
            return session.go(path, v)
        except (DriveRefused, ValueError) as e:
            raise HTTPException(409, str(e)) from e

    @r.post("/api/drive/place")
    def place(body: dict = Body(...)):
        x, y, yaw = (num(body.get(k), k) for k in ("x", "y", "yaw"))
        if not (0 <= x <= session.area[0] and 0 <= y <= session.area[1]):
            raise HTTPException(400, "outside the drive area")
        try:
            session.place(x, y, yaw)
        except RuntimeError as e:
            raise HTTPException(409, str(e)) from e
        return {"ok": True}

    @r.post("/api/drive/fault")
    def fault(body: dict = Body(...)):
        try:
            session.set_fault(str(body.get("name", "")))
        except KeyError as e:
            raise HTTPException(400, f"unknown problem {e}") from e
        except RuntimeError as e:
            raise HTTPException(409, str(e)) from e
        return {"ok": True}

    @r.get("/api/drive/fpv.mjpg")
    async def fpv():
        return mjpeg(session.fpv_jpeg)

    return r
