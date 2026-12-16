import numpy as np

from racelab.controllers.pure_pursuit import PurePursuit, PurePursuitParams, speed_percent, wheel_percent
from racelab.core.types import Command


def line(x0, slope, z=np.linspace(0.05, 0.5, 50)):
    return x0 + slope * z, z


def test_straight_ahead_zero_steering_full_speed():
    pp = PurePursuit()
    r = pp.step(*line(0.0, 0.0), confidence=1.0, t=0.0)
    assert abs(r.command.steering) < 1e-9 and abs(r.command.throttle - 1.0) < 1e-9


def test_right_target_positive_steering_and_curvature_formula():
    p = PurePursuitParams()
    pp = PurePursuit(p)
    r = pp.step(*line(0.05, 0.0), confidence=1.0, t=0.0)
    tx, tz = r.target_xz
    assert r.command.steering > 0
    assert abs(r.curvature - 2 * tx / (tx * tx + tz * tz)) < 1e-12
    assert abs(np.hypot(tx, tz) - p.lookahead_m) < 1e-3


def test_left_is_negative_and_saturates():
    pp = PurePursuit(PurePursuitParams(steer_full_scale_deg=5.0))
    r = pp.step(*line(-0.1, 0.0), confidence=1.0, t=0.0)
    assert r.command.steering == -1.0 and r.delta_rad < 0


def test_low_confidence_stops_and_holds_steering():
    pp = PurePursuit()
    pp.step(*line(0.05, 0.0), confidence=1.0, t=0.0)
    r = pp.step(*line(0.05, 0.0), confidence=0.1, t=0.05)
    assert r.command.throttle == 0.0 and r.command.steering > 0 and r.target_xz is None


def test_speed_drops_with_curvature():
    pp1, pp2 = PurePursuit(), PurePursuit()
    gentle = pp1.step(*line(0.01, 0.0), 1.0, 0.0).command.throttle
    sharp = pp2.step(*line(0.12, 0.0), 1.0, 0.0).command.throttle
    assert sharp < gentle


def test_rate_limits():
    pp = PurePursuit(PurePursuitParams(steer_rate_per_s=2.0, throttle_rate_per_s=1.0))
    pp.step(*line(0.0, 0.0), 1.0, 0.0)
    pp._last = Command(0.0, 0.0)
    r = pp.step(*line(0.3, 0.0), 1.0, 0.1)
    assert abs(r.command.steering - 0.2) < 1e-9 and abs(r.command.throttle - 0.1) < 1e-9


def test_camera_offset_shifts_target_frame():
    pp = PurePursuit(camera_ahead_of_rear_axle_m=0.037)
    r = pp.step(*line(0.0, 0.0), 1.0, 0.0)
    assert r.target_xz[1] > 0.037


def test_display_percentages():
    assert wheel_percent(Command(-1, 0)) == 0 and wheel_percent(Command(1, 0)) == 100
    assert wheel_percent(Command(0, 0)) == 50 and speed_percent(Command(0, 0.4)) == 40
