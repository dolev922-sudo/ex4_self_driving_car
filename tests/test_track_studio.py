"""M5 Track Studio: spec round-trip, feasibility checks, generators, image import, web API."""

from __future__ import annotations

import base64
import json
from pathlib import Path

import cv2
import numpy as np
import pytest

from racelab.simulation.render import WorldMap
from racelab.simulation.track import Track, TrackStyle, generate, oval
from racelab.simulation.vehicle import VehicleParams
from racelab.track_studio.feasibility import FeasibilityLimits, check, check_track
from racelab.track_studio.generator import FAMILIES, GenerationError, StudioGenParams, generate_spec
from racelab.track_studio.image_import import ImportError_, import_image
from racelab.track_studio.spec import TrackSpec, TrackSpecError, catmull_rom_closed, signed_area

ROOT = Path(__file__).resolve().parents[1]


def circle_spec(r=0.5, n=12, width=0.27, name="circle") -> TrackSpec:
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return TrackSpec(np.stack([r * np.cos(a), r * np.sin(a)], 1), width, name)


# ------------------------------------------------------------------ spec
def test_catmull_rom_passes_through_control_points():
    cp = np.array([[0, 0], [1, 0], [1.2, 0.8], [0.2, 1.0]], float)
    c = catmull_rom_closed(cp, samples_per_seg=10)
    assert np.allclose(c[::10], cp)


def test_spec_round_trip_save_load(tmp_path):
    sp = circle_spec()
    sp.style = TrackStyle.random(np.random.default_rng(3))
    sp.notes = "hello"
    p = sp.save(tmp_path / "circle.json")
    back = TrackSpec.load(p)
    assert np.allclose(back.control_points, sp.control_points, atol=1e-5)
    assert back.width == sp.width and back.name == sp.name and back.notes == "hello"
    assert back.style == sp.style
    a, b = sp.to_track(), back.to_track()
    assert abs(a.length - b.length) < 1e-4
    # the simulator reads studio files directly (schema v2 carries a sampled centre)
    tr = Track.load(p)
    assert abs(tr.length - a.length) < 0.02 and tr.width == sp.width


def test_v1_simulator_file_loads_as_spec(tmp_path):
    tr = generate(2)
    tr.save(tmp_path / "v1.json")
    sp = TrackSpec.load(tmp_path / "v1.json")
    assert sp.source["kind"] == "track-v1"
    assert abs(sp.to_track().length - tr.length) / tr.length < 0.01


@pytest.mark.parametrize("bad", [
    {"control_points": [[0, 0], [1, 0]], "width": 0.27},                       # < 3 points
    {"control_points": [[0, 0], [1, 0], [1, 0], [0, 1]], "width": 0.27},       # duplicate
    {"control_points": [[0, 0], [1, 0], [0, 1]], "width": -1},                 # width
    {"control_points": [[0, 0], [1, 0], [0, float("nan")]], "width": 0.27},    # NaN
    {"control_points": [[0, 0], [1, 0], [0, 1]], "width": 0.27, "name": "../x"},  # path chars
    {"width": 0.27},                                                            # nothing
    {"control_points": [[0, 0], [1, 0], [0, 1]], "width": 0.27, "schema_version": 99},
])
def test_invalid_specs_rejected(bad):
    with pytest.raises(TrackSpecError):
        TrackSpec.from_dict({"schema_version": 2, **bad} if "schema_version" not in bad else bad)


def test_reverse_and_start_keep_shape():
    sp = circle_spec()
    assert sp.is_ccw and not sp.reversed().is_ccw
    assert np.allclose(sp.reversed().control_points[0], sp.control_points[0])
    s2 = sp.with_start(3)
    assert np.allclose(s2.control_points[0], sp.control_points[3])
    assert abs(s2.to_track().length - sp.to_track().length) < 1e-6


# ------------------------------------------------------------------ feasibility
def test_circle_radius_check_uses_vehicle_per_side():
    tr = circle_spec(r=0.25, n=48).to_track()           # CCW circle: left turns only, R = 0.25
    ok = check(tr)                                     # sim car: R_min = 0.0416/tan 25 = 0.089
    left = next(c for c in ok.checks if c.name == "turn_radius_left")
    assert ok.ok and abs(left.value - 0.25) < 0.01   # (sparse Catmull-Rom points would undershoot R)
    right = next(c for c in ok.checks if c.name == "turn_radius_right")
    assert right.ok and right.value > 10                # straight-ish only
    # a car with an 8 deg left lock cannot do it (R_min = 0.30 m)
    bad = check(tr, VehicleParams(steer_full_left_deg=8))
    assert not bad.ok and [c.name for c in bad.errors] == ["turn_radius_left"]
    # ...but the same car drives the clockwise circle (right turns)
    assert check(circle_spec(r=0.25, n=48).reversed().to_track(), VehicleParams(steer_full_left_deg=8)).ok


def test_overlap_detected_for_two_close_lobes():
    # dumbbell with a narrow waist: the two sides of the waist come closer than the width
    t = np.linspace(0, 2 * np.pi, 400, endpoint=False)
    x = 1.0 * np.cos(t)
    y = 0.6 * np.sin(t) * (0.15 + np.abs(np.cos(t)))
    tr = Track(np.stack([x, y], 1), 0.27)
    rep = check(tr)
    assert "road_overlap" in [c.name for c in rep.errors]


def test_width_and_mat_size_checks():
    tr = circle_spec(r=0.5, width=0.05).to_track()
    assert "road_width_min" in [c.name for c in check(tr).errors]
    tr = circle_spec(r=0.5).to_track()
    rep = check_track(tr, FeasibilityLimits.from_vehicle(VehicleParams(), max_extent=(0.8, 0.8)))
    assert "fits_mat" in [c.name for c in rep.errors]
    rep = check_track(tr, FeasibilityLimits.from_vehicle(VehicleParams(), max_extent=(1.5, 1.5)))
    assert rep.ok


def test_report_is_json_safe():
    json.dumps(check(generate(1)).to_dict())


def test_oval_and_generated_tracks_pass():
    for tr in (oval(), generate(0), generate(5)):
        assert check(tr).ok


# ------------------------------------------------------------------ generator
@pytest.mark.parametrize("family", FAMILIES)
@pytest.mark.parametrize("difficulty", [0.0, 0.5, 1.0])
def test_generator_families_feasible_and_deterministic(family, difficulty):
    p = StudioGenParams(family=family, difficulty=difficulty)
    a, rep = generate_spec(7, p)
    b, _ = generate_spec(7, p)
    assert rep.ok
    assert np.allclose(a.control_points, b.control_points)
    assert a.is_ccw
    # start line on a gentle stretch, driving direction respected
    assert not generate_spec(7, StudioGenParams(family=family, difficulty=difficulty, clockwise=True))[0].is_ccw


def test_generator_respects_vehicle_limits():
    vp = VehicleParams(steer_full_left_deg=12, steer_full_right_deg=12)   # R_min ~ 0.196 m
    spec, rep = generate_spec(1, StudioGenParams(family="fourier", difficulty=0.3), vp)
    assert rep.ok
    lim = FeasibilityLimits.from_vehicle(vp)
    assert spec.to_track().min_radius() > 0.8 * lim.radius_margin * lim.min_radius_left


def test_generator_gives_up_with_clear_error():
    vp = VehicleParams(steer_full_left_deg=1, steer_full_right_deg=1)     # R_min ~ 2.4 m
    with pytest.raises(GenerationError):
        generate_spec(0, StudioGenParams(family="fillet", max_tries=20), vp)


def test_invalid_generator_params():
    with pytest.raises(ValueError):
        StudioGenParams(family="spaghetti")
    with pytest.raises(ValueError):
        StudioGenParams(difficulty=2)


# ------------------------------------------------------------------ image import
def _centre_error(true: Track, spec: TrackSpec) -> tuple[float, float]:
    c = true.centre - (true.centre.min(0) + true.centre.max(0)) / 2
    ref = Track(c, true.width)
    d = np.array([abs(ref.project(p)[1]) for p in spec.to_track().centre[::10]])
    return float(d.mean()), float(d.max())


@pytest.mark.parametrize("case", range(5))
def test_import_top_down_render_recovers_centreline(case):
    """Synthetic 'scan' (the simulator's own top-down texture, 3 mm/px) with random colours:
    the centreline must come back within a few mm, the width within 3 cm."""
    rng = np.random.default_rng(case)
    style = TrackStyle() if case == 0 else TrackStyle.random(rng)
    true = generate(20 + case, style=style)
    img = WorldMap(true, res=0.003, margin=0.3, seed=1).image
    res = import_image(img, metres_per_px=0.003)
    mean, mx = _centre_error(true, res.spec)
    assert mean < 0.005 and mx < 0.015, (mean, mx)
    # absolute: the import counts the painted edge lines (~1 cm each side) as road; at the
    # measured 0.14 m road that is ~17 %, at the old 0.27 m guess it was ~9 %
    assert abs(res.spec.width - true.width) < 0.03
    assert abs(res.spec.to_track().length - true.length) / true.length < 0.03


def test_import_hand_drawing_with_known_road_width():
    img = np.full((700, 1000, 3), 255, np.uint8)
    tr = oval(length=1.6, radius=0.5)
    px = (tr.centre / 0.002 + [500, 350]).astype(np.int32)
    px[:, 1] = 700 - px[:, 1]
    cv2.polylines(img, [px], True, (20, 20, 20), int(0.27 / 0.002))
    res = import_image(img, road_width_m=0.27)                 # scale from the road width
    assert res.scale_source == "given road width"
    assert abs(res.spec.to_track().length - tr.length) / tr.length < 0.05
    seeded = import_image(img, metres_per_px=0.002, seed_px=(int(px[0, 0]), int(px[0, 1])))
    assert abs(seeded.spec.width - 0.27) < 0.03
    default = import_image(img)
    assert default.scale_source.startswith("ASSUMPTION")


def test_import_rejects_images_without_a_closed_road():
    with pytest.raises(ImportError_):
        import_image(np.full((300, 300, 3), 128, np.uint8))
    img = np.full((300, 300, 3), 255, np.uint8)
    cv2.line(img, (20, 150), (280, 150), (0, 0, 0), 30)      # open road, no loop
    with pytest.raises(ImportError_):
        import_image(img)
    with pytest.raises(ImportError_):
        import_image(img, seed_px=(999, 999))


# ------------------------------------------------------------------ class mat
def test_class_mat_track_file():
    p = ROOT / "tracks" / "class_mat.json"
    spec = TrackSpec.load(p)
    tr = spec.to_track()
    assert spec.source["kind"] == "traced"
    # scale-free: the photo fixes shapes in road widths; the metre scale follows the
    # measured road width (0.14 m nominal since 2026-12-21, KI-36)
    assert 30 < tr.length / tr.width < 36
    x, y, yaw = tr.pose_at(0.0)
    assert abs(yaw + np.pi / 2) < 0.15            # starts down the left straight (mat chevrons)
    assert x < 0                                  # on the left side of the mat
    rep = check(tr)
    # the class mat is tight: tightest left turn R ~ 0.35 road widths (KI-27, KI-36)
    left = next(c for c in rep.checks if c.name == "turn_radius_left")
    assert 0.30 < left.value / tr.width < 0.45


# ------------------------------------------------------------------ web API
@pytest.fixture
def client(tmp_path):
    from fastapi.testclient import TestClient

    from racelab.web.studio import create_studio_app
    return TestClient(create_studio_app(tmp_path))


def test_api_generate_build_save_load_delete(client, tmp_path):
    g = client.post("/api/studio/generate", json={"family": "blob", "seed": 3, "difficulty": 0.4})
    assert g.status_code == 200, g.text
    body = g.json()
    assert body["feasibility"]["ok"] and len(body["centre"]) > 50
    spec = dict(body["spec"], name="my_track")
    assert client.post("/api/studio/tracks", json={"spec": spec}).status_code == 200
    assert (tmp_path / "my_track.json").is_file()
    assert client.post("/api/studio/tracks", json={"spec": spec}).status_code == 409   # no silent overwrite
    assert client.post("/api/studio/tracks", json={"spec": spec, "overwrite": True}).status_code == 200
    lst = client.get("/api/studio/tracks").json()
    assert [t["name"] for t in lst] == ["my_track"]
    back = client.get("/api/studio/tracks/my_track").json()
    assert np.allclose(back["spec"]["control_points"], spec["control_points"], atol=1e-4)
    # a dragged point -> new geometry + what-if car limits
    cp = back["spec"]["control_points"]
    cp[2] = [cp[2][0] * 1.2, cp[2][1] * 1.2]
    b = client.post("/api/studio/build", json={"spec": {**back["spec"], "control_points": cp},
                                               "vehicle": {"steer_full_left_deg": 3}})
    assert b.status_code == 200 and not b.json()["feasibility"]["ok"]
    assert client.delete("/api/studio/tracks/my_track").status_code == 200
    assert client.get("/api/studio/tracks/my_track").status_code == 404


def test_api_rejects_bad_input(client):
    assert client.get("/api/studio/tracks/..%2Fsecret").status_code in (400, 404)
    assert client.get("/api/studio/tracks/a.b").status_code == 400
    bad = {"spec": {"name": "x", "width": 0.27, "control_points": [[0, 0], [1, 0]]}}
    assert client.post("/api/studio/build", json=bad).status_code == 400
    assert client.post("/api/studio/tracks", json={"spec": {**bad["spec"], "name": "../x",
                                                            "control_points": [[0, 0], [1, 0], [0, 1]]}}).status_code == 400
    assert client.post("/api/studio/generate", json={"family": "nope"}).status_code == 400
    assert client.post("/api/studio/generate", json={"vehicle": {"steer_full_left_deg": "x"}}).status_code == 400
    assert client.post("/api/studio/import", json={"image_b64": "not base64!"}).status_code == 400
    assert client.post("/api/studio/import", json={"image_b64": base64.b64encode(b"hello").decode()}).status_code == 400
    many = {"spec": {"name": "x", "width": 0.27, "control_points": [[np.cos(a), np.sin(a)] for a in np.linspace(0, 6, 500)]}}
    assert client.post("/api/studio/build", json=many).status_code == 400


def test_api_import_and_fpv(client):
    true = generate(31)
    img = WorldMap(true, res=0.004, margin=0.3, seed=1).image
    ok, png = cv2.imencode(".png", img)
    r = client.post("/api/studio/import", json={"image_b64": "data:image/png;base64," + base64.b64encode(png.tobytes()).decode(),
                                                "metres_per_px": 0.004, "name": "scan"})
    assert r.status_code == 200, r.text
    d = r.json()
    assert d["spec"]["name"] == "scan" and d["import"]["preview_jpg_b64"]
    assert abs(d["length"] - true.length) / true.length < 0.03
    f = client.post("/api/studio/fpv", json={"spec": d["spec"], "s": 1.0})
    assert f.status_code == 200
    jpg = cv2.imdecode(np.frombuffer(base64.b64decode(f.json()["jpg_b64"]), np.uint8), cv2.IMREAD_COLOR)
    assert jpg.shape == (360, 640, 3)


def test_live_app_serves_studio(tmp_path):
    from fastapi.testclient import TestClient

    from racelab.live.plants import SimPlant
    from racelab.live.session import LiveSession, SessionConfig
    from racelab.web.app import create_app
    sess = LiveSession(SimPlant(track_file=ROOT / "tracks" / "class_mat.json"), SessionConfig())
    assert sess.plant.env.track.name == "class_mat"
    c = TestClient(create_app(sess, manage_lifecycle=False, tracks_dir=tmp_path))
    assert c.get("/studio").status_code == 200
    assert c.get("/api/studio/meta").json()["families"] == list(FAMILIES)


def test_signed_area_sign():
    sq = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], float)
    assert signed_area(sq) == pytest.approx(1.0) and signed_area(sq[::-1]) == pytest.approx(-1.0)
