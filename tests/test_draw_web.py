"""Draw & Drive web API (extension E1): planning only, nothing here can move a car."""

from __future__ import annotations

import json

import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient

from racelab.web.draw import create_draw_router

START = {"x": 0.12, "y": 0.4, "yaw": 0.0}


@pytest.fixture(scope="module")
def client():
    app = FastAPI()
    app.include_router(create_draw_router())
    return TestClient(app)


def post(client, what, **body):
    return client.post(f"/api/draw/{what}", json={"start": START, **body})


def test_meta_has_what_the_page_needs(client):
    m = client.get("/api/draw/meta").json()
    assert m["area"] == [1.5, 0.8] and m["start"]["x"] > 0
    assert 0.18 < m["min_radius"]["left"] < 0.20 and 0.08 < m["min_radius"]["right"] < 0.09
    assert m["v_cap"] in m["speeds"]


def test_draw_then_simulate_round_trip(client):
    d = post(client, "stroke", points=[[0.18, 0.4], [0.7, 0.42], [1.3, 0.5]]).json()
    assert d["verdict"] == "green" and len(d["level"]) == len(d["path"]) and not d["simulated"]
    s = post(client, "simulate", path=d["path"]).json()
    assert s["verdict"] == "green" and s["simulated"]
    assert s["path"] == d["path"]                              # the path survives the round trip
    assert s["drive"]["succeeded"] == s["drive"]["runs"] == 9
    assert len(s["drive"]["nominal"][0]) == 4 and len(s["drive"]["varied"]) == 8
    assert s["time_range_s"][0] <= s["time_range_s"][1]
    json.dumps(s, allow_nan=False)


def test_impossible_drawing_gives_reason_and_fix(client):
    d = post(client, "stroke", points=[[0.18, 0.4], [0.8, 0.4], [0.8, 0.7]]).json()
    assert d["verdict"] == "red" and 2 in d["level"]
    bad = [c for c in d["checks"] if not c["ok"]]
    assert "Left turn too tight" in bad[0]["message"] and len(bad[0]["where"]) == 2
    assert not post(client, "simulate", path=d["path"]).json()["simulated"]       # red: nothing to drive
    f = post(client, "fix", path=d["path"]).json()
    assert f["verdict"] in ("green", "yellow") and 0 < f["shift_m"] <= 0.15


def test_target_and_unreachable_target(client):
    assert post(client, "target", x=1.2, y=0.2).json()["verdict"] == "green"
    r = client.post("/api/draw/target", json={"start": {"x": 0.2, "y": 0.2, "yaw": 0}, "area": [0.4, 0.4], "x": 0.2, "y": 0.35})
    assert r.status_code == 422 and "cannot reach" in r.json()["detail"]
    assert post(client, "target", x=2.0, y=0.2).status_code == 400


@pytest.mark.parametrize("what, body", [
    ("stroke", {}), ("stroke", {"points": [[0, 0]]}), ("stroke", {"points": [[0, 0], [0, 0]]}),
    ("stroke", {"points": [["a", 1], [2, 3]]}), ("stroke", {"points": [[0, 0, 0], [1, 1, 1]]}),
    ("stroke", {"points": [[0, 0], [1e9, 0]]}), ("stroke", {"points": [[0, 0], [1, 0]] * 40}),
    ("stroke", {"points": [[0, 0], [1, 1]], "area": [0.1, 0.8]}), ("stroke", {"points": [[0, 0], [1, 1]], "area": 3}),
    ("stroke", {"points": [[0, 0], [1, 1]], "v_cap": 2.0}), ("stroke", {"points": [[0, 0], [1, 1]], "start": {"x": 1}}),
    ("stroke", {"points": [[0, 0], [1, 1]], "start": 5}), ("fix", {"path": "x"}), ("simulate", {}), ("target", {"x": "q", "y": 1}),
])
def test_bad_input_is_a_clear_400(client, what, body):
    r = post(client, what, **body)
    assert r.status_code == 400 and isinstance(r.json()["detail"], str)


def test_planning_is_refused_while_the_real_car_is_armed():
    app = FastAPI()
    app.include_router(create_draw_router(busy=lambda: True))
    r = post(TestClient(app), "target", x=1.0, y=0.4)
    assert r.status_code == 409


def test_page_is_part_of_the_live_app_and_token_protected():
    from racelab.live.plants import SimPlant
    from racelab.live.session import LiveSession, SessionConfig
    from racelab.web.app import create_app
    sess = LiveSession(SimPlant(seed=1, oval_track=True), SessionConfig(record=False))
    c = TestClient(create_app(sess, manage_lifecycle=False, token="secret"))
    assert c.get("/api/draw/meta").status_code == 200 and "Draw" in c.get("/draw").text
    for url in ("/draw", "/", "/static/draw.js"):
        assert c.get(url).headers["cache-control"] == "no-cache"
    assert post(c, "target", x=1.0, y=0.4).status_code == 401
    assert c.post("/api/draw/target", json={"start": START, "x": 1.0, "y": 0.4},
                  headers={"x-racelab-token": "secret"}).status_code == 200
