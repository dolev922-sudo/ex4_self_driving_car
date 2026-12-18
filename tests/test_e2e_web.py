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
    pw.expect(page.get_by_test_id("perception")).to_be_visible()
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
    for label, path in (("Dashboard", "/dashboard"), ("Tracks", "/studio"), ("Label", "/annotate"), ("Live", "/")):
        page.locator("nav.nav").get_by_role("link", name=label, exact=True).click()
        page.wait_for_url(base + path)
        pw.expect(page.locator("nav.nav a.current")).to_have_text(label)
    assert not errors, errors
    ctx.close()
