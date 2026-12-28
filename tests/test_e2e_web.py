"""M8 exit criterion: Playwright smoke tests on a desktop and a phone viewport.

A real uvicorn server (simulator plant) runs in a thread; the installed Chrome or Edge
is driven headless (no browser download). Skipped without playwright or a browser.
Run only these:  python -m pytest -q -m e2e
"""

from __future__ import annotations

import socket
import threading
import time

import pytest

pw = pytest.importorskip("playwright.sync_api")
uvicorn = pytest.importorskip("uvicorn")

from racelab.live.plants import SimPlant  # noqa: E402
from racelab.live.session import LiveSession, SessionConfig  # noqa: E402
from racelab.web.app import create_app  # noqa: E402

pytestmark = pytest.mark.e2e

DESKTOP = {"viewport": {"width": 1280, "height": 800}}
PHONE = {"viewport": {"width": 390, "height": 844}, "is_mobile": True, "has_touch": True, "device_scale_factor": 3}


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture(scope="module")
def server(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("e2e")
    races = tmp / "races"
    sess = LiveSession(SimPlant(seed=3, oval_track=True),
                       SessionConfig(max_throttle=1.0, races_dir=str(races), record_video=False))
    app = create_app(sess, tracks_dir=tmp / "tracks", races_dir=races, bench_dir=tmp / "bench",
                     real_dir=tmp / "real")
    port = _free_port()
    srv = uvicorn.Server(uvicorn.Config(app, host="127.0.0.1", port=port, log_level="warning"))
    th = threading.Thread(target=srv.run, daemon=True)
    th.start()
    t0 = time.time()
    while not srv.started and time.time() - t0 < 20:
        time.sleep(0.05)
    assert srv.started, "server did not start"
    yield f"http://127.0.0.1:{port}", sess
    srv.should_exit = True
    th.join(timeout=10)


@pytest.fixture(scope="module")
def ui_browser():
    with pw.sync_playwright() as p:
        b = None
        for channel in ("chrome", "msedge", None):
            try:
                b = p.chromium.launch(channel=channel, headless=True) if channel else p.chromium.launch(headless=True)
                break
            except Exception:
                continue
        if b is None:
            pytest.skip("no Chrome / Edge / Playwright Chromium available")
        yield b
        b.close()


def _page(ui_browser, ctx_opts):
    ctx = ui_browser.new_context(**ctx_opts)
    page = ctx.new_page()
    errors: list[str] = []
    page.on("pageerror", lambda e: errors.append(str(e)))
    page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
    return ctx, page, errors


def _status(page) -> dict:
    return page.evaluate("async () => (await fetch('/api/status')).json()")


def _wait_frame(base_sess):
    sess = base_sess
    t0 = time.time()
    while sess._last_frame_wall is None and time.time() - t0 < 10:
        time.sleep(0.05)


def _in_viewport(page, testid) -> bool:
    box = page.get_by_test_id(testid).bounding_box()
    vp = page.viewport_size
    return box is not None and box["y"] >= 0 and box["y"] + box["height"] <= vp["height"] + 1


@pytest.mark.parametrize("ctx_opts", [DESKTOP, PHONE], ids=["desktop", "phone"])
def test_live_start_estop_ack(server, ui_browser, ctx_opts):
    base, sess = server
    _wait_frame(sess)
    ctx, page, errors = _page(ui_browser, ctx_opts)
    page.goto(base + "/")
    pw.expect(page.get_by_test_id("plant")).to_have_text("SIMULATOR")
    pw.expect(page.get_by_test_id("state")).to_have_text("DISARMED")
    assert _in_viewport(page, "estop"), "E-STOP must be visible without scrolling"
    page.get_by_test_id("start").click()
    pw.expect(page.get_by_test_id("state")).to_have_text("ARMED")
    page.get_by_test_id("estop").click()
    pw.expect(page.get_by_test_id("state")).to_have_text("ESTOP")
    pw.expect(page.get_by_test_id("fault")).to_be_visible()
    assert _status(page)["throttle"] == 0.0
    page.get_by_test_id("ack").click()
    pw.expect(page.get_by_test_id("state")).to_have_text("DISARMED")
    assert not errors, errors
    ctx.close()


def test_space_key_is_estop_on_desktop(server, ui_browser):
    base, sess = server
    _wait_frame(sess)
    ctx, page, errors = _page(ui_browser, DESKTOP)
    page.goto(base + "/")
    page.get_by_test_id("start").click()
    pw.expect(page.get_by_test_id("state")).to_have_text("ARMED")
    page.keyboard.press("Space")
    pw.expect(page.get_by_test_id("state")).to_have_text("ESTOP")
    page.get_by_test_id("ack").click()
    pw.expect(page.get_by_test_id("state")).to_have_text("DISARMED")
    assert not errors, errors
    ctx.close()


@pytest.mark.parametrize("ctx_opts", [DESKTOP, PHONE], ids=["desktop", "phone"])
def test_simple_advanced_toggle(server, ui_browser, ctx_opts):
    base, _ = server
    ctx, page, errors = _page(ui_browser, ctx_opts)
    page.goto(base + "/")
    page.evaluate("localStorage.removeItem('racelab.ui')")
    page.reload()
    pw.expect(page.get_by_test_id("controller")).to_be_hidden()          # Simple by default
    page.get_by_test_id("ui-mode").click()
    pw.expect(page.get_by_test_id("controller")).to_be_visible()
    pw.expect(page.get_by_test_id("perception")).to_be_hidden()          # one mode only (D-047)
    pw.expect(page.get_by_test_id("telemetry")).to_be_visible()
    page.reload()                                                        # remembered
    pw.expect(page.get_by_test_id("controller")).to_be_visible()
    page.get_by_test_id("ui-mode").click()
    pw.expect(page.get_by_test_id("controller")).to_be_hidden()
    assert not errors, errors
    ctx.close()


def test_phone_joystick_deadman(server, ui_browser):
    base, sess = server
    _wait_frame(sess)
    ctx, page, errors = _page(ui_browser, PHONE)
    page.goto(base + "/")
    page.get_by_test_id("mode-manual").click()
    pw.expect(page.get_by_test_id("joystick")).to_be_visible()
    assert _in_viewport(page, "joystick"), "joystick must fit the phone screen in manual mode"
    assert _in_viewport(page, "estop")
    page.get_by_test_id("start").click()
    pw.expect(page.get_by_test_id("state")).to_have_text("ARMED")
    box = page.get_by_test_id("joystick").bounding_box()
    page.mouse.move(box["x"] + box["width"] * 0.5, box["y"] + box["height"] * 0.3)
    page.mouse.down()
    page.wait_for_timeout(600)
    held = _status(page)
    page.mouse.up()
    page.wait_for_timeout(600)
    released = _status(page)
    assert held["throttle"] > 0.3, held
    assert released["throttle"] == 0.0, released                     # dead-man
    page.get_by_test_id("stop").click()
    pw.expect(page.get_by_test_id("state")).to_have_text("DISARMED")
    page.get_by_test_id("mode-auto").click()
    assert not errors, errors
    ctx.close()


@pytest.mark.parametrize("ctx_opts", [DESKTOP, PHONE], ids=["desktop", "phone"])
def test_dashboard_tabs_and_recorded_race(server, ui_browser, ctx_opts):
    base, sess = server
    ctx, page, errors = _page(ui_browser, ctx_opts)
    page.goto(base + "/dashboard")
    pw.expect(page.get_by_test_id("races")).to_be_visible()
    # earlier tests armed the car -> at least one recorded race
    pw.expect(page.locator("#race-rows tr").first).to_be_visible()
    page.locator("#race-rows tr").first.click()
    pw.expect(page.get_by_test_id("race-detail")).to_be_visible()
    pw.expect(page.locator("#rd-files")).to_contain_text("race.csv")
    for tab in ("bench", "models", "system"):
        page.get_by_test_id(f"tab-{tab}").click()
        pw.expect(page.get_by_test_id(tab)).to_be_visible()
    pw.expect(page.locator("#sys-env")).to_contain_text("python")
    assert not errors, errors
    ctx.close()


@pytest.mark.parametrize("ctx_opts", [DESKTOP, PHONE], ids=["desktop", "phone"])
def test_navigation_reaches_every_page(server, ui_browser, ctx_opts):
    base, _ = server
    ctx, page, errors = _page(ui_browser, ctx_opts)
    page.goto(base + "/")
    for label, path in (("Dashboard", "/dashboard"), ("Tracks", "/studio"), ("Draw & Drive", "/draw"), ("Live", "/")):
        page.locator("nav.nav").get_by_role("link", name=label, exact=True).click()
        page.wait_for_url(base + path)
        pw.expect(page.locator("nav.nav a.current")).to_have_text(label)
    assert not errors, errors
    ctx.close()


# ---------------------------------------------------------------- Draw & Drive (extension E1)
def _stroke(page, pts):
    """Draw through points given as fractions of the canvas."""
    b = page.get_by_test_id("canvas").bounding_box()
    xy = [(b["x"] + fx * b["width"], b["y"] + fy * b["height"]) for fx, fy in pts]
    page.mouse.move(*xy[0])
    page.mouse.down()
    for p in xy[1:]:
        page.mouse.move(*p, steps=12)
    page.mouse.up()


@pytest.mark.parametrize("ctx_opts", [DESKTOP, PHONE], ids=["desktop", "phone"])
def test_draw_colours_reason_fix_and_preview(server, ui_browser, ctx_opts):
    base, sess = server
    ctx, page, errors = _page(ui_browser, ctx_opts)
    page.goto(base + "/draw")
    title, verdict = page.get_by_test_id("verdict-title"), page.get_by_test_id("verdict")
    pw.expect(title).to_have_text("Draw a path")
    assert _in_viewport(page, "canvas")
    # a gentle path is green and can be previewed
    _stroke(page, [(0.13, 0.5), (0.5, 0.48), (0.8, 0.4)])
    pw.expect(title).to_have_text("The car can drive this", timeout=10_000)
    pw.expect(verdict).to_have_attribute("data-level", "green")
    pw.expect(page.get_by_test_id("time")).to_contain_text("s")
    page.get_by_test_id("play").click()
    pw.expect(page.get_by_test_id("play")).to_have_text("Stop preview")
    page.get_by_test_id("play").click()
    # a sharp left corner is red, says why, and can be fixed
    _stroke(page, [(0.13, 0.7), (0.55, 0.7), (0.62, 0.3), (0.85, 0.3)])
    pw.expect(title).to_have_text("The car cannot drive this", timeout=10_000)
    pw.expect(page.get_by_test_id("reasons")).to_contain_text("Left turn too tight")
    pw.expect(page.get_by_test_id("play")).to_be_disabled()
    page.get_by_test_id("fix").click()
    pw.expect(page.get_by_test_id("keep")).to_be_visible(timeout=10_000)
    pw.expect(verdict).not_to_have_attribute("data-level", "red")
    page.get_by_test_id("keep").click()
    pw.expect(page.get_by_test_id("play")).to_be_enabled()
    # undo goes back to the drawing, clear empties the page
    page.get_by_test_id("undo").click()
    pw.expect(title).to_have_text("The car cannot drive this", timeout=10_000)
    page.get_by_test_id("clear").click()
    pw.expect(title).to_have_text("Draw a path")
    assert _status(page)["state"] == "DISARMED"            # planning never arms anything
    assert not errors, errors
    ctx.close()


def test_draw_target_and_moving_the_car(server, ui_browser):
    base, _ = server
    ctx, page, errors = _page(ui_browser, DESKTOP)
    page.goto(base + "/draw")
    b = page.get_by_test_id("canvas").bounding_box()
    page.get_by_test_id("tool-target").click()
    page.mouse.click(b["x"] + 0.75 * b["width"], b["y"] + 0.35 * b["height"])
    pw.expect(page.get_by_test_id("verdict")).to_have_attribute("data-level", "green", timeout=10_000)
    before = page.get_by_test_id("length").inner_text()
    page.get_by_test_id("tool-move").click()                  # the path follows the car's new place
    x, y = b["x"] + 0.125 * b["width"], b["y"] + 0.5 * b["height"]
    page.mouse.move(x, y)
    page.mouse.down()
    page.mouse.move(x + 0.2 * b["width"], y, steps=8)
    page.mouse.up()
    pw.expect(page.get_by_test_id("verdict")).to_have_attribute("data-level", "green", timeout=10_000)
    assert float(page.get_by_test_id("length").inner_text().split()[0]) < float(before.split()[0]) - 0.1
    assert not errors, errors
    ctx.close()


@pytest.mark.parametrize("ctx_opts", [DESKTOP, PHONE], ids=["desktop", "phone"])
def test_drawing_is_smooth_and_never_disappears(server, ui_browser, ctx_opts):
    base, _ = server
    ctx, page, errors = _page(ui_browser, ctx_opts)
    page.goto(base + "/draw")
    pw.expect(page.get_by_test_id("verdict-title")).to_have_text("Draw a path")
    # the line itself: reaches the pen, removes hand jitter, and only its last part still moves
    m = page.evaluate("""async () => {
      const { DS, extend, smoothLine } = await import('/static/ink.js?v=3');
      let seed = 7; const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647 - 0.5;
      const true_ = (u) => [0.1 + u, 0.4 + 0.15 * Math.sin(4 * u)];
      const s = [true_(0)], turn = (l) => { let t = 0; for (let i = 2; i < l.length - 1; i++) { const a = Math.atan2(l[i][1]-l[i-1][1], l[i][0]-l[i-1][0]),
        b = Math.atan2(l[i+1][1]-l[i][1], l[i+1][0]-l[i][0]); t += Math.abs(b - a); } return t; };
      let prev = null, settled = 0, tip = 0, pen, line;
      for (let i = 1; i <= 150; i++) {
        const q = true_(i / 150); pen = [q[0] + 0.006 * rnd(), q[1] + 0.006 * rnd()];
        extend(s, pen); line = smoothLine(s, pen, 0.02);
        const e = line[line.length - 1]; tip = Math.max(tip, Math.hypot(e[0] - pen[0], e[1] - pen[1]));
        if (prev) for (let k = 0; k < prev.length - 14; k++) settled = Math.max(settled, Math.hypot(line[k][0]-prev[k][0], line[k][1]-prev[k][1]));
        prev = line;
      }
      let off = 0; for (const p of line) { const u = p[0] - 0.1; off = Math.max(off, Math.abs(p[1] - true_(u)[1])); }
      return { tip, settled, off, raw: turn(s), smooth: turn(line) };
    }""")
    assert m["tip"] < 1e-9 and m["settled"] < 1e-9, m
    assert m["smooth"] < 0.4 * m["raw"] and m["off"] < 0.005, m
    # on the page: count line pixels in every frame, from the first centimetres until after release
    page.evaluate("""() => { const c = document.querySelector('[data-testid=canvas]'), g = c.getContext('2d'); window.F = []; window.up = -1;
      c.addEventListener('pointerup', () => { window.up = window.F.length; });
      const f = () => { const d = g.getImageData(0, 0, c.width, c.height).data; let n = 0;
        for (let i = 0; i < d.length; i += 4) { const r = d[i], G = d[i+1], b = d[i+2]; if ((G > 170 && b < 170) || (r > 220 && b < 150) || (r > 190 && G > 190 && b > 190)) n++; }
        window.F.push(n); requestAnimationFrame(f); }; requestAnimationFrame(f); }""")
    _stroke(page, [(0.13, 0.5), (0.4, 0.49), (0.6, 0.42), (0.8, 0.4)])
    pw.expect(page.get_by_test_id("play")).to_be_enabled(timeout=10_000)
    page.wait_for_timeout(300)
    frames, up = page.evaluate("[window.F, window.up]")
    assert up > 0 and min(frames[up:]) > 0.8 * frames[up - 1], frames[max(0, up - 3):up + 20]
    assert not errors, errors
    ctx.close()


# ---------------------------------------------------------------- driving a drawn path (extension E3)
@pytest.fixture(scope="module")
def draw_server(tmp_path_factory):
    from racelab.drawdrive.limits import CarLimits
    from racelab.live.draw_plants import DrawSimPlant
    from racelab.live.draw_session import DrawSession, DrawSessionConfig
    from racelab.perception.camera import CameraModel
    tmp = tmp_path_factory.mktemp("e2e_draw")
    car = CarLimits.load()
    plant = DrawSimPlant(car, CameraModel.load("configs/camera/xk6401_provisional.json"), seed=4)
    sess = DrawSession(plant, car, DrawSessionConfig(races_dir=str(tmp / "races")))        # records both videos
    app = create_app(sess, tracks_dir=tmp / "tracks", races_dir=tmp / "races", bench_dir=tmp / "bench", real_dir=tmp / "real")
    port = _free_port()
    srv = uvicorn.Server(uvicorn.Config(app, host="127.0.0.1", port=port, log_level="warning"))
    th = threading.Thread(target=srv.run, daemon=True)
    th.start()
    t0 = time.time()
    while not srv.started and time.time() - t0 < 20:
        time.sleep(0.05)
    assert srv.started, "server did not start"
    yield f"http://127.0.0.1:{port}", sess
    srv.should_exit = True
    th.join(timeout=10)


def _draw_ready(page, base):
    page.goto(base + "/")                               # the start page of this server is the drawing page
    pw.expect(page.get_by_test_id("state")).to_have_text("DISARMED", timeout=10_000)
    page.wait_for_function("document.querySelector('[data-testid=video]').naturalWidth > 0")
    page.wait_for_function("document.querySelector('[data-testid=fpv]').naturalWidth > 0")


def _place(page, x=0.12, y=0.4):
    assert page.request.post("/api/drive/place", data={"x": x, "y": y, "yaw": 0.0}).ok
    page.wait_for_timeout(1300)


@pytest.mark.parametrize("ctx_opts", [DESKTOP, PHONE], ids=["desktop", "phone"])
def test_draw_go_and_arrive(draw_server, ui_browser, ctx_opts):
    base, sess = draw_server
    ctx, page, errors = _page(ui_browser, {**ctx_opts, "base_url": base})
    _draw_ready(page, base)
    _place(page)
    assert _in_viewport(page, "estop") and _in_viewport(page, "canvas")
    _stroke(page, [(0.13, 0.5), (0.4, 0.49), (0.62, 0.42)])
    pw.expect(page.get_by_test_id("go")).to_be_enabled(timeout=10_000)
    page.get_by_test_id("go").click()
    pw.expect(page.get_by_test_id("state")).to_have_text("ARMED", timeout=5_000)
    pw.expect(page.get_by_test_id("tool-draw")).to_be_disabled()
    page.wait_for_timeout(3500)
    s = page.request.get("/api/status").json()          # both videos, the page and the recording are on
    assert s["state"] == "ARMED" and s["recording"] and s["loop_hz"] >= 25, s
    pw.expect(page.get_by_test_id("verdict-title")).to_have_text("Arrived", timeout=20_000)
    assert sess.last_drive["finished"] and sess.last_drive["max_offset_mm"] < 30
    assert sess.supervisor.state.value == "DISARMED"
    assert not errors, errors
    ctx.close()


def test_draw_estop_fault_and_closed_page(draw_server, ui_browser):
    base, sess = draw_server
    ctx, page, errors = _page(ui_browser, {**DESKTOP, "base_url": base})
    _draw_ready(page, base)

    def drive():
        _place(page)
        _stroke(page, [(0.13, 0.5), (0.5, 0.49), (0.8, 0.45)])
        pw.expect(page.get_by_test_id("go")).to_be_enabled(timeout=10_000)
        page.get_by_test_id("go").click()
        pw.expect(page.get_by_test_id("state")).to_have_text("ARMED", timeout=5_000)
        page.wait_for_timeout(1500)
    drive()
    page.keyboard.press("Space")
    pw.expect(page.get_by_test_id("state")).to_have_text("ESTOP")
    pw.expect(page.get_by_test_id("go")).to_be_hidden()
    page.get_by_test_id("ack").click()
    pw.expect(page.get_by_test_id("state")).to_have_text("DISARMED")
    drive()
    page.locator("summary").click()
    page.get_by_test_id("fault").select_option("cover")
    pw.expect(page.get_by_test_id("verdict")).to_contain_text("lost the car", timeout=3_000)
    page.get_by_test_id("ack").click()                  # also ends the simulated problem
    pw.expect(page.get_by_test_id("state")).to_have_text("DISARMED")
    pw.expect(page.get_by_test_id("fault")).to_have_value("none")
    pw.expect(page.get_by_test_id("verdict-title")).to_have_text("Stopped for safety")
    drive()
    assert not errors, errors
    ctx.close()                                         # the only page goes away while the car drives
    t0 = time.time()
    while sess.supervisor.state.value == "ARMED" and time.time() - t0 < 2:
        time.sleep(0.02)
    assert sess.supervisor.state.value == "FAULT" and "page" in sess.supervisor.fault_reason
    sess.acknowledge()
