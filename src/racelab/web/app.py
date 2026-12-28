"""Minimal web Live page (M4; D-007: FastAPI + static HTML, MJPEG video, WebSocket telemetry).

    GET  /                 Live page
    GET  /video.mjpg       overlay video (MJPEG)
    WS   /ws               telemetry push (~10 Hz); client sends joystick messages
    GET  /api/status       latest telemetry
    POST /api/arm          {"confirm": true} required for the real car
    POST /api/disarm | /api/estop | /api/ack
    POST /api/mode         {"mode": "auto"|"manual"}
    POST /api/drive_mode   {"name": "normal"|"turbo"|"smart_turbo"}   (only while the car is stopped)
    POST /api/controller   {"name": "pure_pursuit"|"pid"}   (mpc / learned frozen, D-047 -> 409)
    POST /api/reset        {"new_track": bool, "random_style": bool}   (sim only)
    POST /api/perception   {"mode": "classical"}   (hybrid / neural frozen, D-047 -> 409)
    GET  /studio, /api/studio/*        Track Studio (M5, ``racelab.web.studio``)
    GET  /draw, /api/draw/*            Draw & Drive planning (extension E1, ``racelab.web.draw``)
    POST /api/drive/*      Go and simulator helpers of a ``DrawSession`` (extension E3, ``racelab.web.drive``)
    GET  /annotate, /api/annotate/*    real-frame labelling (M6, ``racelab.web.annotate``)
    GET  /dashboard, /api/races|benchmarks|models|system   dashboards (M8)

The server binds to 127.0.0.1 by default (desktop race UI, D-011). For a phone on the
LAN (``--host 0.0.0.0``) a session token is required for every action that can move the
car or change settings: open ``/?token=<token>`` once (the server prints it), the page
keeps it in a cookie. E-STOP never needs the token.
"""

from __future__ import annotations

import asyncio
import json
from pathlib import Path

import secrets

from fastapi import Body, FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, RedirectResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles

from racelab.live.session import LiveSession

STATIC = Path(__file__).resolve().parent / "static"


TOKEN_COOKIE = "racelab_token"
OPEN_POSTS = {"/api/estop"}          # safety: anyone who can see the page can stop the car


def create_app(session: LiveSession, manage_lifecycle: bool = True, tracks_dir: Path | None = None,
               token: str | None = None, races_dir: Path | None = None, bench_dir: Path | None = None,
               real_dir: Path | None = None) -> FastAPI:
    """``token``: required for state-changing requests when not None (LAN / phone use)."""
    from racelab.web.annotate import create_annotate_router
    from racelab.web.dashboards import create_dashboards_router
    from racelab.safety.supervisor import SafetyState
    from racelab.web.draw import create_draw_router
    from racelab.web.studio import TRACKS_DIR, create_studio_router
    app = FastAPI(title="racelab")
    app.state.session = session
    app.state.token = token

    def token_ok(req_token: str | None) -> bool:
        return token is None or (req_token is not None and secrets.compare_digest(req_token, token))

    @app.middleware("http")
    async def require_token(request: Request, call_next):
        if token is not None and request.method != "GET" and request.url.path not in OPEN_POSTS:
            given = request.headers.get("x-racelab-token") or request.cookies.get(TOKEN_COOKIE)
            if not token_ok(given):
                return JSONResponse({"detail": "session token required (open /?token=... from the server log)"},
                                    status_code=401)
        resp = await call_next(request)
        # after an update never show old pages or scripts from the browser cache
        if request.url.path.startswith("/static/") or resp.headers.get("content-type", "").startswith("text/html"):
            resp.headers["Cache-Control"] = "no-cache"
        return resp

    app.include_router(create_studio_router(tracks_dir or TRACKS_DIR))
    # planning is CPU work in this process: never while the real car drives itself or is driven
    drawing = getattr(session, "kind", "live") == "draw"
    app.include_router(create_draw_router(busy=lambda: (drawing or session.plant.kind == "car")
                                          and session.supervisor.state == SafetyState.ARMED,
                                          car=session.car if drawing else None))
    if drawing:
        from racelab.web.drive import create_drive_router
        app.include_router(create_drive_router(session))
    app.include_router(create_annotate_router(real_dir))
    app.include_router(create_dashboards_router(races_dir, bench_dir))

    if manage_lifecycle:
        @app.on_event("startup")
        async def _start() -> None:   # pragma: no cover - exercised by the real server
            session.start()

        @app.on_event("shutdown")
        async def _stop() -> None:    # pragma: no cover
            session.close()

    @app.get("/")
    async def index(request: Request):
        q = request.query_params.get("token")
        if q is not None and token is not None:
            if not token_ok(q):
                raise HTTPException(401, "wrong token")
            resp = RedirectResponse("/", status_code=303)
            resp.set_cookie(TOKEN_COOKIE, q, httponly=True, samesite="strict")
            return resp
        if drawing:                     # this server drives drawn paths, not lanes
            return RedirectResponse("/draw", status_code=303)
        return FileResponse(STATIC / "index.html")

    app.mount("/static", StaticFiles(directory=STATIC), name="static")

    @app.get("/favicon.ico", include_in_schema=False)
    async def favicon():
        return FileResponse(STATIC / "favicon.svg", media_type="image/svg+xml")

    @app.get("/api/status")
    async def status():
        s = session.status()
        s["controllers"] = session.controller_names()
        s["drive_modes"] = session.drive_modes() if hasattr(session, "drive_modes") else ["normal"]
        from racelab.live.session import PERCEPTION_MODES
        s["perception_modes"] = list(PERCEPTION_MODES)
        s["plant"] = session.plant.kind
        s["session"] = "draw" if drawing else "live"
        s["token_required"] = token is not None
        return JSONResponse(s)

    @app.post("/api/perception")
    async def perception(body: dict = Body(...)):
        try:
            session.set_perception(body.get("mode", ""))
        except ValueError as e:
            raise HTTPException(400, f"unknown perception mode {e}") from e
        except RuntimeError as e:
            raise HTTPException(409, str(e)) from e
        return {"perception": session.perception}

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

    @app.post("/api/drive_mode")
    async def drive_mode(body: dict = Body(...)):
        if not hasattr(session, "set_drive_mode"):
            raise HTTPException(400, "this session has no drive modes")
        try:
            session.set_drive_mode(body.get("name", ""))
        except ValueError as e:
            raise HTTPException(400, f"unknown drive mode {e}") from e
        except RuntimeError as e:
            raise HTTPException(409, str(e)) from e
        return {"drive_mode": session.cfg.drive_mode, "max_throttle": session.cfg.max_throttle}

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
        may_drive = token_ok(sock.cookies.get(TOKEN_COOKIE) or sock.query_params.get("token"))

        async def sender():
            while True:
                await sock.send_text(json.dumps(session.status(), default=str))
                await asyncio.sleep(0.1)

        task = asyncio.create_task(sender())
        try:
            while True:
                msg = json.loads(await sock.receive_text())
                if msg.get("type") == "joystick" and may_drive:
                    session.joystick(float(msg.get("steering", 0.0)), float(msg.get("throttle", 0.0)))
                elif msg.get("type") == "alive" and may_drive and drawing:
                    session.page_alive(id(sock))
                elif msg.get("type") == "estop":
                    session.estop()
        except (WebSocketDisconnect, RuntimeError):
            pass
        finally:
            task.cancel()
            session.joystick(0.0, 0.0)   # a closed page never leaves a throttle behind
            if drawing:
                session.page_closed(id(sock))

    return app
