"""M8 web application: race recorder, dashboards API, session token, perception switch."""

from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np
import pytest
from fastapi.testclient import TestClient

from racelab.live.plants import SimPlant
from racelab.live.recorder import RaceRecorder, list_races
from racelab.live.session import LiveSession, SessionConfig
from racelab.web.app import create_app
from racelab.web.dashboards import parse_report


def _wait(pred, timeout=10.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if pred():
            return True
        time.sleep(0.05)
    return False


# ---------------------------------------------------------------- recorder
def test_recorder_writes_assignment_csv_meta_and_video(tmp_path):
    rec = RaceRecorder({"plant": "sim", "controller": "pid"}, root=tmp_path, fps=20)
    img = np.zeros((180, 320, 3), np.uint8)
    for i in range(10):
        rec.add(5.0 + 0.05 * i, i, img, img, {"wheel_pct": 50.0 + i, "speed_pct": 30.0, "valid": True})
    d = rec.close({"laps": 1, "lap_times": [12.5], "end_state": "DISARMED"})
    lines = (d / "race.csv").read_text().splitlines()
    assert lines[0] == "time,frame,wheel,speed"
    assert len(lines) == 11
    assert lines[1].startswith("0.000,0,50.0,30.0")          # time relative to the first frame
    meta = json.loads((d / "meta.json").read_text())
    assert meta["frames"] == 10 and meta["dropped_frames"] == 0 and meta["result"]["laps"] == 1
    assert (d / "overlay.mp4").stat().st_size > 0 and (d / "original.mp4").stat().st_size > 0
    assert list_races(tmp_path)[0]["id"] == d.name


def test_recorder_h264_when_pyav_available(tmp_path):
    av = pytest.importorskip("av")
    rec = RaceRecorder({"plant": "sim"}, root=tmp_path, fps=20)
    img = np.full((180, 320, 3), 128, np.uint8)
    for i in range(5):
        rec.add(0.05 * i, i, img, img, {})
    d = rec.close()
    with av.open(str(d / "overlay.mp4")) as c:
        assert c.streams.video[0].codec_context.name == "h264"   # browsers can play it


def test_recorder_queue_is_bounded_and_counts_drops(tmp_path):
    rec = RaceRecorder({"plant": "sim"}, root=tmp_path, queue_size=2, video=False)
    big = [(0.01 * i, i, None, None, {}) for i in range(500)]
    for t, i, a, b, tel in big:
        rec.add(t, i, a, b, tel)
    d = rec.close()
    meta = json.loads((d / "meta.json").read_text())
    assert rec._q.maxsize == 2
    assert meta["frames"] + meta["dropped_frames"] == 500


# ---------------------------------------------------------------- live session records races
def test_session_records_one_directory_per_armed_period(tmp_path):
    cfg = SessionConfig(max_throttle=1.0, realtime=False, races_dir=str(tmp_path), record_video=False)
    s = LiveSession(SimPlant(seed=1, oval_track=True), cfg).start()
    try:
        assert _wait(lambda: s._last_frame_wall is not None)
        s.arm()
        assert _wait(lambda: s.recorder is not None and s.recorder.meta["frames"] > 10)
        s.disarm()
        assert _wait(lambda: s.last_race is not None)
    finally:
        s.close()
    assert _wait(lambda: "end_wall" in json.loads((tmp_path / s.last_race["id"] / "meta.json").read_text()))
    races = list_races(tmp_path)
    assert len(races) == 1 and races[0]["plant"] == "sim" and races[0]["result"]["end_state"] == "DISARMED"
    rows = (tmp_path / races[0]["id"] / "race.csv").read_text().splitlines()
    assert rows[0] == "time,frame,wheel,speed" and len(rows) > 10


# ---------------------------------------------------------------- dashboards API
REPORT = """# Benchmark v1 report (2026-12-18 13:20)

Held-out suite: 50 scenarios, seeds 10000..10049

| rank | controller | safety viol. | lane retention | clean | laps/60s |
|---|---|---|---|---|---|
| 1 | pid | 0 | 94.0% | 94.0% | 3.64 |
| 2 | mpc | 0 | 94.0% | 94.0% | 3.56 |

Best (ranking policy): **pid**
"""


def test_parse_report():
    r = parse_report(REPORT)
    assert r["best"] == "pid" and r["date"] == "2026-12-18 13:20"
    assert [row["controller"] for row in r["table"]] == ["pid", "mpc"]
    assert r["suite"].startswith("50 scenarios")


@pytest.fixture
def client(tmp_path):
    races, bench = tmp_path / "races", tmp_path / "bench"
    (bench / "20261218_132022").mkdir(parents=True)
    (bench / "20261218_132022" / "report.md").write_text(REPORT, encoding="utf-8")
    rec = RaceRecorder({"plant": "sim", "controller": "pid", "perception": "classical"}, root=races, video=False)
    rec.add(0.0, 0, None, None, {"wheel_pct": 50, "speed_pct": 10, "confidence": 0.9, "valid": True})
    rec.close({"laps": 0, "lap_times": [], "end_state": "DISARMED"})
    sess = LiveSession(SimPlant(seed=1, oval_track=True), SessionConfig(realtime=False, record=False))
    app = create_app(sess, manage_lifecycle=False, races_dir=races, bench_dir=bench, tracks_dir=tmp_path / "tracks")
    return TestClient(app), races


def test_dashboard_endpoints(client):
    c, races = client
    assert c.get("/dashboard").status_code == 200
    lst = c.get("/api/races").json()
    assert len(lst) == 1
    rid = lst[0]["id"]
    d = c.get(f"/api/races/{rid}").json()
    assert d["meta"]["controller"] == "pid" and d["series"]["wheel"] == [50.0] and "race.csv" in d["files"]
    assert c.get(f"/api/races/{rid}/files/race.csv").text.startswith("time,frame,wheel,speed")
    b = c.get("/api/benchmarks").json()
    assert b[0]["best"] == "pid" and len(b[0]["table"]) == 2
    assert c.get("/api/benchmarks/20261218_132022").json()["best"] == "pid"
    assert isinstance(c.get("/api/models").json(), list)
    sysinfo = c.get("/api/system").json()
    assert "python" in sysinfo and "profiles" in sysinfo


def test_dashboard_rejects_path_tricks(client):
    c, _ = client
    assert c.get("/api/races/..%2F..%2Fsecrets").status_code in (400, 404)
    assert c.get("/api/races/x/files/..%2Fmeta.json").status_code in (400, 404)
    assert c.get("/api/races/abc/files/passwd").status_code == 400
    assert c.get("/api/benchmarks/a.b").status_code == 400


def test_pages_share_navigation(client):
    c, _ = client
    for path in ("/", "/dashboard", "/studio", "/annotate"):
        html = c.get(path).text
        assert 'class="nav"' in html and "/static/nav.js" in html, path


# ---------------------------------------------------------------- token (phone / LAN)
def test_token_required_for_actions_but_not_estop(tmp_path):
    sess = LiveSession(SimPlant(seed=1, oval_track=True), SessionConfig(realtime=False, record=False))
    c = TestClient(create_app(sess, manage_lifecycle=False, token="s3cret", tracks_dir=tmp_path))
    assert c.post("/api/mode", json={"mode": "manual"}).status_code == 401
    assert c.post("/api/estop").status_code == 200                 # E-STOP never needs the token
    assert c.get("/api/status").json()["token_required"] is True
    assert c.get("/?token=wrong", follow_redirects=False).status_code == 401
    r = c.get("/?token=s3cret", follow_redirects=False)
    assert r.status_code == 303 and "racelab_token" in r.headers["set-cookie"]
    assert c.post("/api/mode", json={"mode": "manual"}).status_code == 200   # cookie now set
    assert c.post("/api/mode", json={"mode": "auto"}, headers={"x-racelab-token": "s3cret"}).status_code == 200


def test_joystick_ignored_without_token(tmp_path):
    sess = LiveSession(SimPlant(seed=1, oval_track=True), SessionConfig(realtime=False, record=False))
    c = TestClient(create_app(sess, manage_lifecycle=False, token="s3cret", tracks_dir=tmp_path))
    with c.websocket_connect("/ws") as ws:
        ws.send_text(json.dumps({"type": "joystick", "steering": 0.5, "throttle": 0.8}))
        ws.receive_text()
    assert sess._manual[0].throttle == 0.0


def test_no_token_on_localhost_default(tmp_path):
    sess = LiveSession(SimPlant(seed=1, oval_track=True), SessionConfig(realtime=False, record=False))
    c = TestClient(create_app(sess, manage_lifecycle=False, tracks_dir=tmp_path))
    assert c.post("/api/mode", json={"mode": "manual"}).status_code == 200
    assert c.get("/api/status").json()["token_required"] is False


# ---------------------------------------------------------------- perception / controllers
def test_perception_switch_validation(tmp_path):
    sess = LiveSession(SimPlant(seed=1, oval_track=True), SessionConfig(realtime=False, record=False))
    c = TestClient(create_app(sess, manage_lifecycle=False, tracks_dir=tmp_path))
    assert c.post("/api/perception", json={"mode": "bogus"}).status_code == 400
    assert c.post("/api/perception", json={"mode": "classical"}).json()["perception"] == "classical"
    st = c.get("/api/status").json()
    assert st["perception_modes"] == ["classical"]


def test_frozen_ai_and_mpc_refused_on_the_live_path(tmp_path):
    """D-047: neural / hybrid perception, the learned controller and MPC are frozen."""
    sess = LiveSession(SimPlant(seed=1, oval_track=True), SessionConfig(realtime=False, record=False))
    assert sess.controller_names() == ["pure_pursuit", "pid"]
    c = TestClient(create_app(sess, manage_lifecycle=False, tracks_dir=tmp_path))
    for mode in ("neural", "hybrid"):
        r = c.post("/api/perception", json={"mode": mode})
        assert r.status_code == 409 and "frozen" in r.json()["detail"]
    for name in ("mpc", "learned"):
        r = c.post("/api/controller", json={"name": name})
        assert r.status_code == 409 and "frozen" in r.json()["detail"]
    assert c.post("/api/controller", json={"name": "pid"}).json()["controller"] == "pid"
    assert sess._segmenter is None and sess.perception == "classical"   # no model was ever loaded
    with pytest.raises(RuntimeError, match="frozen"):
        LiveSession(SimPlant(seed=1, oval_track=True), SessionConfig(realtime=False, record=False),
                    controller="mpc")
