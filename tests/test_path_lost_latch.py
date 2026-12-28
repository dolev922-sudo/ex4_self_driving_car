"""A lost path latches a FAULT: the car never drives off by itself again (run 20261223_174356)."""

from __future__ import annotations

from types import SimpleNamespace as NS

import pytest

from racelab.live.plants import SimPlant
from racelab.live.session import LiveSession, SessionConfig
from racelab.safety.supervisor import SafetyState

OK, LOST = NS(status="ok"), NS(status="lost")
SEEN, BLIND = NS(valid=True), NS(valid=False)


@pytest.fixture
def session():
    s = LiveSession(SimPlant(seed=1, oval_track=True), SessionConfig(record=False))   # loop not started
    s.supervisor.arm(authorized=True)
    return s


def _run(s, seconds, est, out, t0=0.0, mode="auto", dt=0.04):
    t = t0
    while t <= t0 + seconds + 1e-9:
        s._check_path_lost(mode, est, out, t)
        t += dt
    return t


def test_lost_path_latches_and_needs_acknowledge_and_start(session):
    t = _run(session, 0.6, BLIND, LOST)
    assert session.supervisor.state == SafetyState.FAULT
    assert "path lost" in session.supervisor.fault_reason
    _run(session, 5.0, SEEN, OK, t0=t)                      # put back on the road by hand
    assert session.supervisor.state == SafetyState.FAULT
    session.supervisor.acknowledge()
    assert session.supervisor.state == SafetyState.DISARMED


def test_brief_loss_does_not_stop(session):
    t = 0.0
    for _ in range(5):
        t = _run(session, 0.36, BLIND, LOST, t0=t)
        t = _run(session, 0.40, SEEN, OK, t0=t)
    assert session.supervisor.state == SafetyState.ARMED


def test_single_valid_frames_do_not_restart_the_timer(session):
    turning, t = NS(status="corner"), 0.0
    for _ in range(4):                                      # run 20261223_180515, 2.8-6.1 s
        t = _run(session, 0.40, BLIND, turning, t0=t)
        session._check_path_lost("auto", SEEN, OK, t)
        t += 0.04
    assert session.supervisor.state == SafetyState.FAULT


def test_driving_blind_stops_even_if_the_controller_keeps_going(session):
    turning = NS(status="corner")
    t = _run(session, 1.3, BLIND, turning)
    assert session.supervisor.state == SafetyState.ARMED
    _run(session, 0.4, BLIND, turning, t0=t)
    assert session.supervisor.state == SafetyState.FAULT
    assert "no valid lane" in session.supervisor.fault_reason


def test_manual_mode_is_not_affected_and_timers_restart(session):
    t = _run(session, 5.0, BLIND, LOST, mode="manual")
    assert session.supervisor.state == SafetyState.ARMED
    _run(session, 0.3, BLIND, LOST, t0=t)                   # back to auto: counts from here
    assert session.supervisor.state == SafetyState.ARMED


def test_timers_restart_after_a_new_start(session):
    _run(session, 0.6, BLIND, LOST)
    session.supervisor.acknowledge()
    session._check_path_lost("auto", BLIND, LOST, 5.0)
    session.supervisor.arm(authorized=True)
    session._check_path_lost("auto", BLIND, LOST, 5.04)
    assert session.supervisor.state == SafetyState.ARMED


def test_zero_disables(session):
    session.cfg.lost_stop_s = session.cfg.blind_stop_s = 0.0
    _run(session, 5.0, BLIND, LOST)
    assert session.supervisor.state == SafetyState.ARMED


# ---- lifted car / off the mat (run 20261223_190054) ----
PINK, GREY = (150, 90, 220), (125, 125, 125)


def _surface(s, colour, seconds, t0, mode="auto", dt=0.04):
    import numpy as np
    obs = NS(image=np.full((72, 128, 3), colour, np.uint8))
    t = t0
    while t <= t0 + seconds + 1e-9:
        s._check_surface(mode, obs, t)
        t += dt
    return t


def test_a_lifted_car_stops_although_a_lane_is_seen(session):
    session.cfg.surface_stop_s = 0.4
    t = _surface(session, PINK, 2.0, 0.0)
    assert session.supervisor.state == SafetyState.ARMED
    t = _surface(session, GREY, 0.3, t)
    assert session.supervisor.state == SafetyState.ARMED      # brief change: a line, a shadow
    _surface(session, GREY, 0.3, t)
    assert session.supervisor.state == SafetyState.FAULT
    assert "start surface" in session.supervisor.fault_reason


def test_brightness_grey_mats_manual_mode_and_default_do_not_trigger(session):
    _surface(session, GREY, 3.0, _surface(session, PINK, 1.0, 0.0))                  # default: off
    assert session.supervisor.state == SafetyState.ARMED
    session.cfg.surface_stop_s = 0.4
    _surface(session, (105, 63, 154), 3.0, _surface(session, PINK, 1.0, 10.0))       # same colour, darker
    session._check_surface("manual", None, 20.0)                                      # new start
    _surface(session, PINK, 3.0, _surface(session, GREY, 1.0, 20.0))                 # grey mat: cannot tell
    _surface(session, GREY, 3.0, _surface(session, PINK, 1.0, 30.0, mode="manual"), mode="manual")
    assert session.supervisor.state == SafetyState.ARMED


# ---- finishing a long turn blind (run 20261224_141414) ----
def _blind_turn(s, seconds, colour, status="corner", start=PINK):
    """0.6 s on ``start`` with a lane, then blind on ``colour``; returns seconds until the stop or None."""
    import numpy as np
    t = 0.0
    while t <= 0.6 + seconds and s.supervisor.state == SafetyState.ARMED:
        blind = t > 0.6
        s._check_path_lost("auto", BLIND if blind else SEEN, NS(status=status) if blind else OK, t)
        s._check_surface("auto", NS(image=np.full((72, 128, 3), colour if blind else start, np.uint8)), t)
        t += 0.04
    return None if s.supervisor.state == SafetyState.ARMED else t - 0.6


def test_a_turn_may_be_finished_blind_only_on_the_start_surface(session):
    session.cfg.surface_stop_s, session.cfg.blind_corner_stop_s = 0.4, 3.0
    assert _blind_turn(session, 2.6, PINK) is None


@pytest.mark.parametrize("surface,colour,status,start,at_most", [
    (0.4, PINK, "corner", PINK, 3.2),       # never endless
    (0.4, GREY, "corner", PINK, 0.6),       # off the mat: the surface stop
    (0.4, PINK, "hold", PINK, 1.7),         # not finishing a turn
    (0.4, GREY, "corner", GREY, 1.7),       # grey mat: the check cannot tell
    (0.0, PINK, "corner", PINK, 1.7),       # no surface check
])
def test_otherwise_the_blind_stop_is_unchanged(session, surface, colour, status, start, at_most):
    session.cfg.surface_stop_s, session.cfg.blind_corner_stop_s = surface, 3.0
    stopped = _blind_turn(session, 5.0, colour, status, start)
    assert stopped is not None and stopped <= at_most


# ---- a slow car still turning when the 3 s are over (run 20261224_175653) ----
@pytest.mark.parametrize("deg_s,steer,on_mat,at_least,at_most", [
    (22, 1.0, True, 4.9, 5.2),        # really turning to its side: up to the longer limit
    (0, 1.0, True, 2.9, 3.2),         # stuck
    (-22, 1.0, True, 2.9, 3.2),       # turning the wrong way
    (None, 1.0, True, 2.9, 3.2),      # motion not measured
    (35, 1.0, True, 3.3, 3.6),        # 120 deg turned without seeing the line: no circling
    (-22, -1.0, True, 4.9, 5.2),      # to the left
    (22, 1.0, False, 0.0, 0.6),       # off the mat: the surface stop as before
])
def test_longer_blind_turn_only_while_the_car_measurably_turns(session, deg_s, steer, on_mat, at_least, at_most):
    import math

    import numpy as np
    c = session.cfg
    c.surface_stop_s, c.blind_corner_stop_s, c.blind_turning_stop_s = 0.4, 3.0, 5.0
    out, t = NS(status="corner", command=NS(steering=steer)), 0.0
    while t < 9.0 and session.supervisor.state == SafetyState.ARMED:
        blind = t > 1.5
        turned = None if deg_s is None else math.radians(deg_s) * max(0.0, t - 1.5)
        session._check_path_lost("auto", NS(valid=not blind, turned_rad=turned), out if blind else OK, t)
        session._check_surface("auto", NS(image=np.full((72, 128, 3), PINK if on_mat or not blind else GREY,
                                                        np.uint8)), t)
        t += 0.04
    assert session.supervisor.state == SafetyState.FAULT and at_least <= t - 1.5 <= at_most


# ---- white mat: told from the grey floor by brightness ----
WHITE, FLOOR, SHADE = (176, 176, 176), (100, 100, 100), (145, 145, 145)


@pytest.mark.parametrize("start,then,light_min,stops", [
    (WHITE, FLOOR, 0.72, True),
    (WHITE, FLOOR, 0.0, False),          # default: off
    (WHITE, SHADE, 0.72, False),         # a little darker, still the mat
    (PINK, (105, 63, 154), 0.72, False),  # a coloured mat is still judged by its colour
])
def test_white_mat_is_told_from_the_floor_by_brightness(session, start, then, light_min, stops):
    session.cfg.surface_stop_s, session.cfg.surface_light_min = 0.4, light_min
    _surface(session, then, 1.0, _surface(session, start, 1.0, 0.0))
    assert (session.supervisor.state == SafetyState.FAULT) == stops
