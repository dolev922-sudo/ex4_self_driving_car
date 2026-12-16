import math

import numpy as np
import pytest

from racelab.core.types import Command
from racelab.simulation.lap_counter import LapCounter
from racelab.simulation.track import GeneratorParams, Track, TrackStyle, generate, oval
from racelab.simulation.vehicle import Vehicle, VehicleParams


# ------------------------------------------------------------------ track
def test_oval_geometry_and_conventions():
    o = oval(length=1.4, radius=0.35)
    assert abs(o.length - (2 * 0.7 + 2 * math.pi * 0.35)) < 0.01
    s, d, h = o.project(o.centre[10] + np.array([0.0, -0.05]))   # below bottom straight, heading +X
    assert abs(d - 0.05) < 1e-6 and abs(h) < 1e-6                 # right of travel = +d
    x, y, hh = o.pose_at(s, 0.05)
    assert abs(x - (o.centre[10][0])) < 0.01 and abs(y - (-0.35 - 0.05)) < 1e-6


@pytest.mark.parametrize("seed", range(8))
def test_generated_tracks_are_feasible(seed):
    p = GeneratorParams()
    tr = generate(seed, p)
    assert tr.min_radius() >= p.min_radius
    assert tr.self_clearance() >= p.min_clearance_factor * p.width
    assert 2.0 < tr.length < 8.0
    # closed and uniformly sampled
    assert np.ptp(tr.seg_len) < 0.2 * tr.ds


def test_generator_is_deterministic():
    assert np.allclose(generate(5).centre, generate(5).centre)


def test_track_save_load_roundtrip(tmp_path):
    tr = generate(2, style=TrackStyle.random(np.random.default_rng(0)))
    tr.save(tmp_path / "t.json")
    t2 = Track.load(tmp_path / "t.json")
    assert abs(t2.length - tr.length) < 0.02 and t2.width == tr.width and t2.style == tr.style


def test_project_hint_matches_global():
    tr = generate(1)
    rng = np.random.default_rng(0)
    for _ in range(50):
        s = rng.uniform(0, tr.length)
        p = np.array(tr.pose_at(s, rng.uniform(-0.1, 0.1))[:2])
        i = int(np.searchsorted(tr.s, s))
        assert tr.project(p, hint=i % len(tr.centre))[:2] == pytest.approx(tr.project(p)[:2], abs=1e-9)


# ------------------------------------------------------------------ vehicle
def run(v: Vehicle, cmd: Command, seconds: float, dt: float = 0.002):
    v.command(cmd)
    for _ in range(int(seconds / dt)):
        v.step(dt)


def test_straight_line_speed_and_dead_zone():
    v = Vehicle(VehicleParams(actuator_latency=0.0))
    v.reset(0, 0, 0)
    run(v, Command(0.0, 0.05), 1.0)               # below dead-zone
    assert v.state.v == 0.0 and v.state.x == 0.0
    run(v, Command(0.0, 1.0), 2.0)
    assert abs(v.state.v - v.p.v_max) < 0.01 and abs(v.state.y) < 1e-9 and v.state.x > 1.0


def test_turn_radius_matches_bicycle_model():
    p = VehicleParams(actuator_latency=0.0, understeer=0.0)
    v = Vehicle(p)
    v.reset(0, 0, 0)
    run(v, Command(1.0, 0.3), 3.0)                 # settle on the circle
    R = p.wheelbase / math.tan(math.radians(p.steer_full_right_deg))
    pts = []
    for _ in range(200):
        run(v, Command(1.0, 0.3), 0.01)
        pts.append((v.state.x, v.state.y))
    pts = np.asarray(pts)
    # algebraic circle fit
    A = np.c_[2 * pts, np.ones(len(pts))]
    b = (pts ** 2).sum(1)
    cx, cy, c = np.linalg.lstsq(A, b, rcond=None)[0]
    radius = math.sqrt(c + cx * cx + cy * cy)
    assert radius == pytest.approx(R, rel=0.02)
    assert v.state.yaw < 0                          # right steer -> clockwise


def test_asymmetric_steering_is_a_parameter():
    v = Vehicle(VehicleParams(steer_full_left_deg=8.0, steer_full_right_deg=25.0))
    assert math.degrees(v.steer_angle(-1)) == pytest.approx(-8.0)
    assert math.degrees(v.steer_angle(1)) == pytest.approx(25.0)


def test_actuator_latency():
    v = Vehicle(VehicleParams(actuator_latency=0.05))
    v.reset(0, 0, 0)
    run(v, Command(0.0, 1.0), 0.04)
    assert v.state.v == 0.0
    run(v, Command(0.0, 1.0), 0.04)
    assert v.state.v > 0.0


def test_nan_command_is_stop():
    v = Vehicle(VehicleParams(actuator_latency=0.0))
    v.reset(0, 0, 0)
    run(v, Command(float("nan"), float("nan")), 0.5)
    assert v.state.v == 0.0


def test_footprint_size():
    v = Vehicle()
    v.reset(0, 0, 0.7)
    c = np.asarray(v.footprint())
    assert np.hypot(*(c[0] - c[1])) == pytest.approx(v.p.width)
    assert np.hypot(*(c[0] - c[2])) == pytest.approx(v.p.length)


# ------------------------------------------------------------------ lap counter
def test_lap_counting_and_times():
    lc = LapCounter(track_length=4.0)
    lc.reset(0.0, 0.0)
    t, s = 0.0, 0.0
    for _ in range(1000):          # 2.5 laps at 0.01 m / 0.01 s
        t += 0.01
        s = (s + 0.01) % 4.0
        lc.update(t, s, True)
    assert lc.laps == 2 and lc.lap_times == pytest.approx([4.0, 4.0], abs=0.02) and lc.valid


def test_shortcut_wrong_way_departure():
    lc = LapCounter(track_length=4.0)
    lc.reset(0.0)
    lc.update(0.1, 0.05, True)
    lc.update(0.2, 1.5, True)                       # jump
    assert not lc.valid and lc.events[-1].kind == "shortcut"
    lc = LapCounter(track_length=4.0)
    lc.reset(1.0)
    for i in range(30):
        lc.update(0.1 * i, 1.0 - 0.01 * i, True)    # backwards
    assert any(e.kind == "wrong_way" for e in lc.events) and lc.laps == 0
    lc = LapCounter(track_length=4.0)
    lc.reset(0.0)
    lc.update(0.1, 0.01, False)
    lc.update(0.2, 0.02, False)
    lc.update(0.3, 0.03, True)
    lc.update(0.4, 0.04, False)
    assert lc.departures == 2 and not lc.valid


def test_start_line_wrap_counts_once():
    lc = LapCounter(track_length=4.0)
    lc.reset(3.95)
    lc.update(0.1, 3.99, True)
    lc.update(0.2, 0.03, True)          # crossed s=0 shortly after start: not a lap
    assert lc.laps == 0
