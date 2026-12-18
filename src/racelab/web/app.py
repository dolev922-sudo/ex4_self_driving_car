"""Minimal web Live page (M4; D-007: FastAPI + static HTML, MJPEG video, WebSocket telemetry).

    GET  /                 Live page
    GET  /video.mjpg       overlay video (MJPEG)
    WS   /ws               telemetry push (~10 Hz); client sends joystick messages
    GET  /api/status       latest telemetry
    POST /api/arm          {"confirm": true} required for the real car
    POST /api/disarm | /api/estop | /api/ack
    POST /api/mode         {"mode": "auto"|"manual"}
    POST /api/controller   {"name": "pure_pursuit"|"pid"|"mpc"}
    POST /api/reset        {"new_track": bool, "random_style": bool}   (sim only)
    GET  /studio, /api/studio/*  Track Studio (M5, see ``racelab.web.studio``)

The server binds to 127.0.0.1 by default (desktop race UI, D-011).
"""

from __future__ import annotations

import asyncio
import json
from pathlib import Path

from fastapi import Body, FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles

from racelab.controllers.classical import CONTROLLERS
from racelab.live.session import LiveSession

STATIC = Path(__file__).resolve().parent / "static"


def create_app(session: LiveSession, manage_lifecycle: bool = True, tracks_dir: Path | None = None) -> FastAPI:
    from racelab.web.studio import TRACKS_DIR, create_studio_router
    app = FastAPI(title="racelab live")
    app.state.session = session
    app.include_router(create_studio_router(tracks_dir or TRACKS_DIR))

    if manage_lifecycle:
        @app.on_event("startup")
        async def _start() -> None:   # pragma: no cover - exercised by the real server
            session.start()

        @app.on_event("shutdown")
        async def _stop() -> None:    # pragma: no cover
            session.close()

    @app.get("/")
    async def index():
        return FileResponse(STATIC / "index.html")

    app.mount("/static", StaticFiles(directory=STATIC), name="static")

    @app.get("/api/status")
    async def status():
        s = session.status()
        s["controllers"] = list(CONTROLLERS)
        s["plant"] = session.plant.kind
        return JSONResponse(s)

    @app.post("/api/arm")
    async def arm(body: dict = Body(default={})):
        if session.plant.kind == "car" and body.get("confirm") is not True:
            raise HTTPException(400, "real car: confirm that the area is safe ({\"confirm\": true})")
        try:
            session.arm()
        except Exception as e:  # SafetyError etc.
            raise HTTPException(409, str(e)) from e
        return {"state": session.supervisor.state.value}

    @app.post("/api/disarm")
    async def disarm():
        session.disarm()
        return {"state": session.supervisor.state.value}

    @app.post("/api/estop")
    async def estop():
        session.estop()
        return {"state": session.supervisor.state.value}

    @app.post("/api/ack")
    async def ack():
        session.acknowledge()
        return {"state": session.supervisor.state.value}

    @app.post("/api/mode")
    async def mode(body: dict = Body(...)):
        try:
            session.set_mode(body.get("mode", ""))
        except ValueError as e:
            raise HTTPException(400, f"bad mode {e}") from e
        return {"mode": session.mode}

    @app.post("/api/controller")
    async def controller(body: dict = Body(...)):
        try:
            session.set_controller(body.get("name", ""))
        except ValueError as e:
            raise HTTPException(400, f"unknown controller {e}") from e
        except RuntimeError as e:
            raise HTTPException(409, str(e)) from e
        return {"controller": session.controller.name}

    @app.post("/api/reset")
    async def reset(body: dict = Body(default={})):
        if session.plant.kind != "sim":
            raise HTTPException(400, "reset is only available in the simulator")
        try:
            session.reset_plant(new_track=bool(body.get("new_track", False)),
                                random_style=body.get("random_style"))
        except RuntimeError as e:
            raise HTTPException(409, str(e)) from e
        return {"ok": True}

    @app.get("/video.mjpg")
    async def video():
        async def gen():
            last = -1
            while True:
                v = session.jpeg.version
                if v != last:
                    jpg = session.jpeg.get()
                    if jpg is not None:
                        last = v
                        yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                               + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                await asyncio.sleep(0.01)
        return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame")

    @app.websocket("/ws")
    async def ws(sock: WebSocket):
        await sock.accept()

        async def sender():
            while True:
                await sock.send_text(json.dumps(session.status(), default=str))
                await asyncio.sleep(0.1)

        task = asyncio.create_task(sender())
        try:
            while True:
                msg = json.loads(await sock.receive_text())
                if msg.get("type") == "joystick":
                    session.joystick(float(msg.get("steering", 0.0)), float(msg.get("throttle", 0.0)))
                elif msg.get("type") == "estop":
                    session.estop()
        except (WebSocketDisconnect, RuntimeError):
            pass
        finally:
            task.cancel()
            session.joystick(0.0, 0.0)   # a closed page never leaves a throttle behind

    return app
