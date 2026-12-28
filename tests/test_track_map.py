"""Smart Turbo: learning a closed track from distance and heading only (D-078)."""

import math

import numpy as np
import pytest

from racelab.controllers.base import ControllerParams
from racelab.controllers.classical import PurePursuitController
from racelab.controllers.track_map import CELL, TrackMap, TrackMapParams

# (length m, turn deg): right bends, one left bend, straights; 360 deg and 2.4 m in all
LAP = [(0.5, 0), (0.15, 100), (0.3, 0), (0.12, -40), (0.25, 0), (0.2, 150), (0.4, 0), (0.18, 150), (0.3, 0)]


def heading(s):
    total = sum(a for a, _ in LAP)
    out = math.radians(360) * (s // total)
    s = s % total
    for length, deg in LAP:
        d = min(s, length)
        out += math.radians(deg) * d / length
        s -= d
        if s <= 0:
            break
    return out


def drive(m, a, b, offset=lambda s: 0.0, step=0.0083, turn=heading):
    for s in np.arange(a, b, step):
        m.note(float(s), turn(float(s)), offset(float(s)))
    return m


LENGTH = sum(a for a, _ in LAP)


def test_lap_is_found_after_two_laps_and_the_place_is_known():
    m = drive(TrackMap(), 0.0, 1.9 * LENGTH)
    assert m.length == 0 and m.speed_gain() is None and m.steer_trim() == 0.0
    drive(m, 1.9 * LENGTH, 2.3 * LENGTH)
    assert m.ok and m.length * CELL == pytest.approx(LENGTH, abs=0.03)
    a = m.pos
    drive(m, 2.3 * LENGTH, 4.3 * LENGTH)
    assert m.ok and abs((m.pos - a + m.length / 2) % m.length - m.length / 2) <= 5


def test_a_place_that_went_wide_gets_slower_and_clean_places_faster():
    bad = lambda s: 0.04 if 0.5 < s % LENGTH < 0.65 else 0.0       # line 4 cm to the inside of the first bend
    m = drive(TrackMap(), 0.0, 6.0 * LENGTH, bad)
    at = lambda s: int((m.pos + (s - 6.0 * LENGTH) / CELL) % m.length)
    assert m.gain[at(5 * LENGTH + 0.45)] < 0.95
    assert m.gain[at(5 * LENGTH + 1.9)] > 1.05
    assert m.steer[at(5 * LENGTH + 0.45)] > 0.3                    # and it steers more to the right (inside) there


def test_weaving_on_a_straight_makes_it_slower_but_teaches_no_steering():
    m = drive(TrackMap(), 0.0, 6.0 * LENGTH, lambda s: 0.045 * math.sin(40 * s) if 1.65 < s % LENGTH < 1.75 else 0.0)
    j = int((m.pos + (5 * LENGTH + 1.6 - 6 * LENGTH) / CELL) % m.length)
    assert m.gain[j] < 0.95 and abs(m.steer[j]) < 0.1


def test_a_different_road_drops_the_map():
    m = drive(TrackMap(), 0.0, 3.0 * LENGTH)
    assert m.ok
    other = lambda s: heading(3.0 * LENGTH) - 3.0 * math.sin(2.5 * (s - 3.0 * LENGTH))
    drive(m, 3.0 * LENGTH, 5.0 * LENGTH, turn=other)
    assert not m.ok and m.speed_gain() is None and m.steer_trim() == 0.0


def test_no_lap_on_a_road_that_does_not_close_and_memory_is_bounded():
    m = drive(TrackMap(TrackMapParams(lap_max_m=3.0)), 0.0, 20.0, turn=lambda s: 0.8 * math.sin(3 * s), step=0.02)
    assert m.length == 0 and len(m.yaw) < 1000 and len(m._k) < 1000


def test_smart_is_off_by_default_and_bold_only_while_the_track_is_known():
    c = PurePursuitController(ControllerParams())
    assert c._map is None and c.track_state() is None
    c = PurePursuitController(ControllerParams(smart=1, bend_a_lat=0.5, smart_a_lat=0.75))
    x, z = np.zeros(20), np.linspace(0.1, 0.6, 20)
    c.step(x, z, 1.0, 0.1)
    assert c.p.bend_a_lat == 0.5 and c.track_state() == "learning"
    c._map.length, c._map.ok = 240, True
    c._map.gain, c._map.steer, c._map.bold = np.ones(240), np.zeros(240), 1.0
    c.step(x, z, 1.0, 0.15)
    assert c.p.bend_a_lat == 0.75 and c.track_state() == "known"
    c._map.ok = False
    c.step(x, z, 1.0, 0.2)
    assert c.p.bend_a_lat == 0.5 and c.track_state() == "lost"
    c._map.ok = True
    c.reset()
    assert c.p.bend_a_lat == 0.5 and c.track_state() == "learning"


def test_out_of_view_the_map_replaces_the_guess_only_where_the_road_does_not_bend_that_way():
    c = PurePursuitController(ControllerParams(smart=1))
    assert c._known_steer(1.0, 0.1) == 1.0                        # nothing learnt yet
    c._map.length, c._map.ok, c._map.k = 100, True, np.zeros(100)
    assert abs(c._known_steer(1.0, 0.1)) < 0.05                   # known straight
    c._map.k = np.where(np.arange(100) > 85, 9.0, 0.0)            # the bend ends just behind: finish turning
    assert c._known_steer(1.0, 0.1) == 1.0
    c._map.k = np.full(100, 9.0)
    assert c._known_steer(1.0, 0.1) == 1.0                        # known right bend: as before
    assert c._known_steer(-1.0, 0.1) > 0.3                        # the guess was the wrong side


def test_a_line_lost_on_a_straight_teaches_no_steering():
    m = TrackMap()
    for s in np.arange(0.0, 6.0 * LENGTH, 0.0083):
        m.note(float(s), heading(float(s)), None if 1.65 < s % LENGTH < 1.72 else 0.0)
    j = int((m.pos + (5 * LENGTH + 1.6 - 6 * LENGTH) / CELL) % m.length)
    assert m.gain[j] < 0.95 and abs(m.steer[j]) < 0.1


def test_bolder_after_clean_laps_and_back_to_turbo_after_a_near_departure():
    m = drive(TrackMap(), 0.0, 2.3 * LENGTH)
    assert m.ok and m.bold == 0.5
    drive(m, 2.3 * LENGTH, 4.0 * LENGTH)
    assert m.bold == 1.0
    drive(m, 4.0 * LENGTH, 4.5 * LENGTH, lambda s: 0.07 if s % LENGTH > 1.05 else 0.0)     # far outside in a bend
    drive(m, 4.5 * LENGTH, 4.62 * LENGTH, lambda s: 0.07)
    assert m.bold == 0.0
    drive(m, 4.62 * LENGTH, 6.2 * LENGTH)
    assert m.bold == 0.5
    drive(m, 6.2 * LENGTH, 6.62 * LENGTH, lambda s: 0.07 if s % LENGTH > 1.05 else 0.0)     # the second time: give up
    drive(m, 6.62 * LENGTH, 9.5 * LENGTH)
    assert m.bold == 0.0 and m.events == 2 and m.gain.max() <= 1.0


def test_harder_acceleration_only_when_fully_bold():
    def throttles(bold, reach):
        c = PurePursuitController(ControllerParams(smart=1, smart_push_reach_s=reach, bend_plan=1, turbo_margin_m=0.012,
                                                   bend_v_max_mps=0.45))
        c._map.length, c._map.ok, c._map.bold = 240, True, bold
        c._map.k, c._map.gain, c._map.steer = np.zeros(240), np.ones(240), np.zeros(240)
        x, z = np.zeros(30), np.linspace(0.1, 0.7, 30)
        return [c.step(x, z, 1.0, 0.1 + 0.05 * i, road_width=0.12).command.throttle for i in range(12)]
    assert max(throttles(1.0, 0.05)) > max(throttles(1.0, 0.0)) + 0.01      # a short push, over once the car is fast
    assert throttles(0.5, 0.05) == pytest.approx(throttles(0.5, 0.0))
