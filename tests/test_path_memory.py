"""Remembered road shape and turn planning (D-061). Synthetic geometry only, no measurements."""

import math

import numpy as np
import pytest

from racelab.core.types import Command

from racelab.controllers.base import ControllerParams
from racelab.controllers.classical import PurePursuitController
from racelab.perception.camera import CameraModel
from racelab.perception.classical import DetectorParams
from racelab.perception.path_memory import PathMemory, PathMemoryParams

CAM = CameraModel(0.032, 120.0, 0.555, 0.037)


def u_turn(z0=0.05, straight=0.10, r=0.07, x=0.0, n=8):
    """Dash centres: straight ahead, then a half circle to the right."""
    a = np.linspace(0, math.pi, n)
    return np.vstack([[[x, z0], [x, z0 + straight / 2]],
                      np.c_[x + r - r * np.cos(a), z0 + straight + r * np.sin(a)]])


def memory(motion, **kw):
    m = PathMemory(CAM, PathMemoryParams(**kw))
    m.motion.update = lambda image: motion
    return m


def test_path_moves_with_the_car_and_expires():
    m = memory((0.0, 0.0, -0.01), max_blind_m=0.055)        # 1 cm forward per frame
    m.update(None, u_turn())
    z = m.path[:, 1].max()
    for _ in range(5):
        assert m.update(None, None) is not None
    assert abs(m.path[:, 1].max() - (z - 0.05)) < 1e-6
    assert m.update(None, None) is None                      # driven too far without seeing the line


def test_far_part_is_kept_when_only_near_dashes_are_seen():
    m = memory((0.0, 0.0, 0.0))
    full = u_turn()
    m.update(None, full)
    m.update(None, full[:4])
    assert np.hypot(*(m.path[-1] - full[-1])) < 0.01


def test_memory_ends_when_motion_cannot_be_measured():
    m = memory((0.0, 0.0, -0.001))
    m.update(None, u_turn())
    m.motion.update = lambda image: None
    out = [m.update(None, None) is not None for _ in range(m.p.max_missed + 1)]
    assert out == [True] * m.p.max_missed + [False]


def test_yaw_gain_turns_about_the_rear_axle():
    m = memory(None, yaw_gain=1.1)
    a, tx, tz = m._scaled((0.1, 0.0, 0.0))
    axle = np.array([0.0, -0.037])
    before = np.array([math.cos(.1) * axle[0] - math.sin(.1) * axle[1], math.sin(.1) * axle[0] + math.cos(.1) * axle[1]])
    after = np.array([math.cos(a) * axle[0] - math.sin(a) * axle[1] + tx, math.sin(a) * axle[0] + math.cos(a) * axle[1] + tz])
    assert abs(a - 0.11) < 1e-9 and np.allclose(before, after)


def controller(**kw):
    return PurePursuitController(ControllerParams(**{"turn_plan_margin_m": 0.03, **kw}))


def first_turn_z(v, x=0.0):
    """Distance left to the start of the bend when full lock is first asked for."""
    for left in np.arange(0.30, -0.02, -0.005):
        c = controller()
        c._ground_speed = lambda: v
        p = u_turn(z0=0.02, straight=left, x=x, n=16)
        if c._turn_now(p[:, 0], p[:, 1] + 0.037, 0.0) == 1:
            return left
    return None


def test_turn_starts_in_time_and_earlier_when_faster():
    slow, fast = first_turn_z(0.12), first_turn_z(0.25)
    assert slow is not None and fast is not None and fast > slow


def test_no_turn_is_planned_on_a_straight_or_from_an_offset():
    z = np.linspace(0.05, 0.35, 20)
    c = controller()
    for x in (0.0, 0.04, -0.04):
        assert c._turn_now(np.full(20, x), z, 0.0) == 0


def test_everything_is_off_by_default():
    p, d = ControllerParams(), DetectorParams()
    assert p.memory_mode == 0 and p.turn_plan_margin_m == 0 and p.memory_straight_mps == 0
    assert d.dash_path_memory_m == 0 and not d.dash_exit_keep and d.dash_surface_rel == 0


def test_passed_part_beside_the_car_is_not_a_bend_ahead():
    """Run 20261224_145708: the car had cut a right turn; the kept path swung 4 cm to its left beside
    the car, which read as a left bend and gave full left in the middle of the U-turn."""
    m = memory((0.0, 0.0, 0.0))
    m.path = np.array([[4, -21], [-18, -8], [-42, 6], [-33, 20], [-16, 33], [-3, 48], [6, 66], [21, 82],
                       [36, 97], [44, 115]], float) / 1000
    out = m.update(None, np.array([[0.006, 0.066], [0.036, 0.097]]))
    assert out[0, 1] > 0.06 and out[:, 0].min() > 0.0


def test_planner_never_turns_against_the_bend_in_view():
    c = controller(memory_mode=3, path_bend_deg=30.0)
    seen = u_turn(z0=0.05, straight=0.02, n=16)                 # the camera sees a right turn
    wrong = seen * [-1.0, 1.0]                                  # the memory claims a left turn
    c._ground_speed = lambda: 0.15
    assert c._turn_now(wrong[:, 0], wrong[:, 1] + 0.037, 0.0) == -1
    for k in range(20):
        out = c.step(seen[:, 0], seen[:, 1], 1.0, 0.04 * k, frame_age_s=0.15, memory_xz=wrong)
        assert out.status != "turn"


def _hold(real_mps, steering=0.0, throttle=0.44, seconds=4.0):
    from racelab.core.types import Command
    c = controller(speed_hold_mps=0.15)
    for k in range(int(seconds / 0.04)):
        t = 0.04 * k
        c._note_travel(t, real_mps * t)
        c._update_trim(t)
        c._record(t, Command(steering, throttle))
    return c


def test_speed_hold_trims_both_ways_and_is_bounded():
    assert _hold(0.20)._trim < -0.005 and _hold(0.12)._trim > 0.005
    assert abs(_hold(0.40, seconds=30)._trim) <= 0.03 + 1e-9


def test_speed_hold_respects_stops_and_does_not_learn_in_turns():
    from racelab.core.types import Command
    assert _hold(0.20, steering=1.0)._trim == 0.0 and _hold(0.0, throttle=0.0)._trim == 0.0
    c = _hold(0.12)
    assert c._shape(Command(0.0, 0.0), 10.0).throttle == 0.0
    fast = _hold(0.20)                                        # slows on the straight, never at full lock
    assert fast._shape(Command(0.0, 0.44), 10.0).throttle < 0.44
    assert _hold(0.20)._shape(Command(1.0, 0.44), 10.0).throttle >= 0.44



def _bend(deg, side=-1, r=0.10, z0=0.06):
    a = np.radians(np.linspace(0, deg, 14))
    return side * (r - r * np.cos(a)), z0 + r * np.sin(a)


def test_planned_turn_is_held_until_little_is_left_to_turn():
    """Run 20261224_153155, 16.0-17.3 s: the lock was eased in the middle of a left bend."""
    x, z = _bend(50)
    for keep, going, want in ((0.0, -1, 0), (30.0, 0, 0), (30.0, -1, -1), (30.0, 1, 0)):
        c = controller(turn_plan_keep_deg=keep, turn_plan_margin_m=0.2)
        c._ground_speed = lambda: 0.12
        c._going, c._going_t = going, 0.9
        assert c._turn_now(x, z, 1.0) == want


def test_a_line_far_to_the_other_side_is_reached_first():
    P = u_turn(straight=0.02, n=16)
    c = controller()
    c._ground_speed = lambda: 0.12
    assert c._turn_now(P[:, 0], P[:, 1], 0.0) == 1
    assert c._turn_now(P[:, 0] - 0.15, P[:, 1], 0.0) == 0


def test_weak_side_has_its_own_margin():
    def start(side, **kw):                    # distance left to the bend when full lock is asked for
        x, z = _bend(90, side, r=0.12, z0=0.0)
        for left in np.arange(0.30, -0.05, -0.005):
            c = controller(turn_plan_k_left=5.0, **kw)
            c._ground_speed = lambda: 0.12
            if c._turn_now(np.r_[0, 0, x], np.r_[left - 0.10, left - 0.05, z + left], 0.0) == side:
                return left
        return None
    assert start(-1, turn_plan_weak_margin_m=0.05) > start(-1) + 0.005
    assert start(1, turn_plan_weak_margin_m=0.05) == start(1)


def _left_bend(left, off):
    """A left bend ``left`` m ahead; the line is ``off`` m to the right of the car."""
    x, z = _bend(90, -1, r=0.12, z0=0.0)
    return (np.r_[0, 0, x, x[-1] - 0.05, x[-1] - 0.15] + off,
            np.r_[left - 0.20, left - 0.05, z + left, z[-1] + left, z[-1] + left])


def _checked(left, off, **kw):
    c = controller(**{**dict(turn_plan_k_left=5.0, turn_plan_horizon_s=5.0, turn_check_m=0.02,
                             memory_lookahead_m=0.13), **kw})
    c._ground_speed = lambda: 0.12
    return c, c._turn_now(*_left_bend(left, off), 0.0)


def test_a_weak_turn_needs_room_from_the_outside():
    """Owner's idea: can the car make the bend from here? From the inside of the bend it cannot."""
    inside, outside = _checked(0.15, 0.04)[0]._check, _checked(0.15, -0.04)[0]._check
    assert outside[0] < 0.02 < 0.04 < inside[0]


def test_keeps_to_the_outside_when_the_bend_cannot_be_made_from_the_line():
    c, side = _checked(0.21, 0.0)
    assert side == 0 and c._wide > 0                       # left bend: outside = right
    x, z = np.zeros(6), np.linspace(0.05, 0.3, 6)
    assert np.allclose(c._to_outside(x, z, 0.1)[0], c.p.turn_check_shift_m)
    assert np.allclose(c._to_outside(x, z, 1.0)[0], 0.0)     # an old answer is not used
    assert _checked(0.21, 0.0, turn_check_m=0.2)[0]._wide == 0.0


def test_full_lock_starts_once_waiting_is_worse():
    assert _checked(0.21, 0.0)[1] == 0 and _checked(0.06, 0.0)[1] == -1


def test_strong_turn_under_way_is_not_eased_early():
    P = u_turn(straight=0.02, n=16)

    def side(hold, going, dx, dz):
        c = controller(turn_plan_hold_margin_m=hold, turn_plan_k_left=5.0)      # left is the weak side
        c._ground_speed = lambda: 0.12
        c._going, c._going_t = going, -0.1
        return c._turn_now(P[:, 0] + dx, P[:, 1] + dz, 0.0), c._plan_out
    spots = [(dx, dz) for dx in np.arange(-0.07, 0.08, 0.01) for dz in np.arange(-0.04, 0.12, 0.01)
             if -0.049 < side(0.0, 1, dx, dz)[1] < -0.031]
    assert spots                                               # predicted 31-49 mm inside
    for q in spots:
        assert (side(0.0, 1, *q)[0], side(0.05, 1, *q)[0], side(0.05, 0, *q)[0]) == (0, 1, 0)


def test_line_lost_on_the_far_side_of_the_next_bend_is_rejoined_first():
    """Run 20261224_164426: the line was to the right, the next bend to the left; it steered left."""
    z = np.linspace(0.05, 0.3, 8)

    def side(off, line_x, t=0.2):
        c = controller(rejoin_off_m=off)
        c._good, c._turn_dir = (0.0, np.full(8, line_x), z), -1
        return c._rejoin_side(t)
    assert side(0.04, 0.12) == 1
    assert side(0.0, 0.12) == 0                    # off by default
    assert side(0.04, 0.02) == 0                   # close enough: follow the bend
    assert side(0.04, -0.12) == 0                  # the bend side is already the right one
    assert side(0.04, 0.12, t=3.0) == 0            # too old


def test_right_turn_from_its_inside_waits_for_the_line():
    """Runs 20261224_170744 / 170959, U-turn 2 (shape seen by the camera): 6 cm inside, the car turned right at
    once, then back left, crossed the line and left the mat."""
    x = np.array([-68, -88, -115, -102, -67, -26, 13, 46, 75, 101, 121]) / 1000
    z = np.array([58, 100, 154, 210, 233, 241, 224, 190, 151, 111, 75]) / 1000 + 0.037

    def side(inside, dz):
        c = controller(turn_check_m=0.03, turn_check_shift_m=0.02, turn_check_inside_m=inside, turn_plan_k_left=5.0,
                       turn_plan_horizon_s=5.0, memory_lookahead_m=0.13)
        c._ground_speed = lambda: 0.12
        return c._turn_now(x, z - dz, 0.0)
    d = np.arange(0.0, 0.10, 0.01)
    old, new = [side(0.0, q) for q in d], [side(0.03, q) for q in d]
    assert 1 in old and new.count(1) < old.count(1)
    assert all(o == 1 for o, n in zip(old, new) if n == 1)      # it may only delay the turn


def test_stall_boost_only_while_the_car_should_move_but_does_not():
    import pytest
    from racelab.core.types import Command

    def run(v, throttle=0.44, boost=0.04, seconds=3.0):
        c = controller(stall_boost=boost)
        c._ground_speed = lambda: v
        for t in np.arange(0.0, seconds, 0.04):
            out = c._shape(Command(0.0, throttle), 10.0 + t)
        return out.throttle
    assert run(0.02) == pytest.approx(0.48)                    # raised by the limit, not more
    assert run(0.02, seconds=0.4) == pytest.approx(0.44)       # a short dip or the normal start
    assert run(0.12) == run(None) == run(0.02, boost=0.0) == pytest.approx(0.44)
    assert run(0.02, throttle=0.0) == 0.0                      # never moves a car that should stand


# ---- faster on straights (owner, 2026-12-24) ----
def _line(straight_m, side=1):
    """A line straight ahead for ``straight_m``, then a bend of 0.15 m radius."""
    z = np.arange(0.05, straight_m, 0.01)
    a = np.arange(0.0, 1.6, 0.06)
    return (np.r_[0 * z, side * 0.15 * (1 - np.cos(a))], np.r_[z, straight_m + 0.15 * np.sin(a)])


def test_straights_are_faster_and_the_car_slows_down_before_the_bend():
    c = controller(speed_straight_mps=0.25, v_cap_mps=0.16)
    c._ground_speed = lambda: 0.20
    v = [c._approach_speed(*_line(d), 0.20) for d in (0.6, 0.4, 0.3, 0.2, 0.07)]
    assert v[0] == pytest.approx(0.25) and v[-1] == pytest.approx(0.16)
    assert all(a >= b for a, b in zip(v, v[1:]))
    assert c._approach_speed(*_line(0.3, side=-1), 0.20) == pytest.approx(v[2])        # both sides alike
    x, z = _line(0.6)
    assert c._approach_speed(x + 0.05, z, 0.20) == 0.0                                 # not on its line


def test_throttle_learned_on_a_fast_straight_is_not_used_in_the_bend():
    from racelab.core.types import Command

    def throttle(goal, trim, slow=0.0):
        c = controller(speed_straight_mps=0.25, speed_hold_mps=0.13, stall_boost=0.0)
        c._trim, c._trim_slow, c._goal = trim, slow, (0.0, goal)
        return c._shape(Command(0.3, 0.44), 1.0).throttle
    assert throttle(0.25, 0.03) == pytest.approx(0.47)
    assert throttle(0.13, 0.03) == pytest.approx(0.44)
    assert throttle(0.13, -0.02) == pytest.approx(0.42)                                # charged battery: less stays less


# ---- bend plan: steering and speed from the measured radius (owner, 2026-12-24) ----
def _circle(radius, side=1, n=30):
    """A line that starts under the car and bends with one radius."""
    a = np.arange(n) * 0.01 / radius
    return side * radius * (1 - np.cos(a)), radius * np.sin(a)


@pytest.mark.parametrize("radius,side", [(0.12, 1), (0.15, 1), (0.40, -1)])
def test_bend_plan_measures_the_radius_and_steers_for_it(radius, side):
    c = controller(bend_plan=1)
    x, z = _circle(radius, side)
    x, z = x[4:], z[4:]                                                 # the camera does not see the first 4 cm
    _, kappa, _ = c._bend_steer(x, z, 0.15, c._bend_shape(x, z))
    assert kappa == pytest.approx(side / radius, rel=0.12)
    _, off, _ = c._bend_steer(x + 0.01, z, 0.15, c._bend_shape(x + 0.01, z))
    assert off > kappa                                                  # line further right: steer more right


def test_bend_plan_speed_follows_the_radius_and_falls_before_the_bend():
    c = controller(bend_plan=1, bend_v_max_mps=0.20)
    v = [c.bend_speed(k) for k in (0.0, 6.0, 9.0, 12.0)]
    assert v[0] == pytest.approx(0.20) and all(a >= b for a, b in zip(v, v[1:]))
    assert v[-1] >= c.p.bend_v_min_mps
    c = controller(bend_plan=1, bend_v_max_mps=0.35)                    # above what a 0.15 m bend allows
    plan = [c._bend_plan_speed(c._bend_shape(*_line(d)), 0.15) for d in (0.5, 0.3, 0.2, 0.12)]
    assert plan[0] > plan[-1] and all(a >= b - 1e-9 for a, b in zip(plan, plan[1:]))


def test_speed_is_not_underread_when_long_lines_dominate_the_picture():
    import cv2
    from racelab.perception.camera import CameraModel
    from racelab.perception.path_memory import FloorMotion, PathMemoryParams
    cam = CameraModel.load("configs/camera/xk6401_provisional.json")
    H, W = 720, 1280

    def view(shift):
        img = np.full((H, W, 3), 175, np.uint8)
        quads = [(-0.075, -0.069, 0.03, 0.8), (0.069, 0.075, 0.03, 0.8)]                 # edge lines
        quads += [(-0.003, 0.003, z0 - shift, z0 + 0.035 - shift) for z0 in (0.09, 0.16, 0.23)]
        for x0, x1, z0, z1 in quads:
            zz = np.linspace(z0, z1, 40)
            u, v = cam.ground_to_image(np.r_[np.full(40, x0), np.full(40, x1)], np.r_[zz, zz[::-1]], W, H)
            cv2.fillPoly(img, [np.stack([u, v], 1).round().astype(np.int32)], (30, 30, 30))
        return img
    fm = FloorMotion(cam, PathMemoryParams(edge_aware=True))
    fm.update(view(0.0))
    for i in range(1, 4):
        ang, tx, tz = fm.update(view(0.008 * i))
        assert -tz == pytest.approx(0.008, abs=0.002) and abs(tx) < 0.002 and abs(ang) < 0.02


def test_long_straights_are_faster_but_bends_are_not():
    c = controller(bend_plan=1, bend_v_max_mps=0.17, bend_v_straight_mps=0.30, speed_brake_mps2=0.15)
    speed = lambda line: c._bend_plan_speed(c._bend_shape(*line), 0.17)                 # noqa: E731
    assert speed(_line(0.6)) == pytest.approx(0.30)
    assert speed(_line(0.12)) <= 0.18                                   # the bend is close
    assert speed(_circle(0.12)) <= 0.17 + 1e-9 and speed(_circle(0.40, -1)) <= 0.17 + 1e-9
    c._last = Command(0.8, 0.45)
    assert speed(_line(0.6)) < 0.30                                     # still turning: not yet


def test_measured_right_steering_is_used_to_the_right_only():
    """Measured lock and loss of lock with speed to the right: faster right bends, left bends as before."""
    a = controller(bend_plan=1, bend_v_max_mps=0.40)
    b = controller(bend_plan=1, bend_v_max_mps=0.40, bend_right_lock_deg=35.0, bend_right_understeer=12.0)
    x, z = np.zeros(30), np.linspace(0.05, 0.40, 30)
    for i, c in enumerate((a, b)):
        c.step(x, z, 1.0, 0.0)
        c.step(x, z, 1.0, 0.05)
    assert a.p.model.understeer_right is None and b.p.model.understeer_right == 12.0
    assert b.p.model.steer_full_right_deg == 35.0 and b.p.model.steer_full_left_deg == a.p.model.steer_full_left_deg
    assert b.bend_speed(-4.0) == a.bend_speed(-4.0)
    m = b.p.model
    for v in (0.1, 0.2):                                                    # command and wheel angle stay inverse
        assert m.delta_for(m.steering_for(0.3, v), v) == pytest.approx(0.3)
        assert m.delta_for(m.steering_for(-0.1, v), v) == pytest.approx(-0.1)
    k = 9.0                                                                 # the planned speed leaves lock in reserve
    assert m.steering_for(float(np.arctan(m.wheelbase_m * k)), b.bend_speed(k)) < 0.97


def test_view_end_speed_can_be_raised():
    slow = controller(bend_plan=1, bend_v_max_mps=0.40)
    fast = controller(bend_plan=1, bend_v_max_mps=0.40, bend_end_mps=0.13)
    line = (np.zeros(12), np.linspace(0.05, 0.20, 12))                      # little line in view
    v = [c._bend_plan_speed(c._bend_shape(*line), 0.15) for c in (slow, fast)]
    assert 0.10 <= v[0] < v[1] < 0.20


# ---- earlier, wider turn-in (owner, 2026-12-27) ----
def _bend_ahead(d, radius=0.09):
    a = np.arange(0, 1.4, 0.1)
    x = np.r_[np.zeros(int(d / 0.01)), radius * (1 - np.cos(a))]
    return x[4:], np.r_[np.arange(int(d / 0.01)) * 0.01, d + radius * np.sin(a)][4:]


@pytest.mark.parametrize("side", [1, -1])
def test_early_turn_in_starts_sooner_and_needs_less_lock(side):
    c = controller(bend_plan=1, bend_early_m=0.16)
    x, z = _bend_ahead(0.10)
    x = side * x
    sh = c._bend_shape(x, z)
    xe, ze = c._early_line(x, z, sh, 0.16)
    she = c._bend_shape(xe, ze)
    late, early = (side * c._bend_steer(*q, 0.2, w)[1] for q, w in (((x, z), sh), ((xe, ze), she)))
    assert early > late + 1.0
    assert np.abs(she[2]).max() < 0.9 * np.abs(sh[2]).max()                 # a wider arc
    inside = [side * (np.interp(q, ze, xe) - np.interp(q, z, x)) for q in (0.10, 0.13)]
    assert all(0.0 < v < 0.03 for v in inside)                              # inside, but within the road


def test_early_turn_in_changes_nothing_on_a_straight():
    c = controller(bend_plan=1, bend_early_m=0.16)
    x, z = np.full(36, 0.01), np.linspace(0.05, 0.40, 36)
    xe, ze = c._early_line(x, z, c._bend_shape(x, z), 0.16)
    assert np.allclose(xe, 0.01, atol=1e-6) and (np.diff(ze) > 0).all()


# ---- enough steering when the bend starts before the first dash in view (2026-12-27) ----
@pytest.mark.parametrize("side", [1, -1])
def test_sharp_corner_right_ahead_gets_enough_steering(side):
    """Dashes as measured in run 20261227_171003 at 11.67 s: the corner is closer than the first dash in view."""
    x = side * np.array([0.015, 0.051, 0.090, 0.125])
    z = np.array([0.076, 0.089, 0.088, 0.085]) + 0.037
    s = np.r_[0, np.cumsum(np.hypot(np.diff(x), np.diff(z)))]
    q = np.arange(0, s[-1], 0.01)
    x, z = np.interp(q, s, x), np.interp(q, s, z)
    c = controller(bend_plan=1, bend_arc_m=0.12)
    sh = c._bend_shape(x, z)
    before = c._bend_steer(x, z, 0.25, sh)[1]
    after = c._bend_arc(x, z, 0.25, sh, before)
    assert side * before < 4.0                                              # the fault: hardly any steering
    assert side * after > 7.0


def test_arc_never_takes_steering_away_and_leaves_gentle_lines_alone():
    c = controller(bend_plan=1, bend_arc_m=0.12)
    x, z = _bend_ahead(0.08)
    sh = c._bend_shape(x, z)
    assert c._bend_arc(x, z, 0.2, sh, 30.0) == 30.0
    for x, z in ((np.full(36, 0.02), np.linspace(0.05, 0.40, 36)), _circle(0.60)):
        assert c._bend_arc(x, z, 0.2, c._bend_shape(x, z), 0.5) == 0.5


# ---- turbo and measured speed (D-075, owner 2026-12-27) ----
TURBO = dict(bend_plan=1, turbo_margin_m=0.012, turbo_early_max_m=0.14, bend_v_max_mps=0.35, bend_a_lat=0.45,
             bend_right_lock_deg=36.0, bend_right_understeer=16.0)


def test_turbo_arc_is_gentler_and_faster_but_stays_inside_the_road():
    c = controller(**TURBO)
    x, z = _bend_ahead(0.15)
    sh = c._bend_shape(x, z)
    for width in (0.10, 0.07):
        c._road_w, c._arc_len = width, None
        xe, ze = c._widest_arc(x, z, sh)
        arc = np.abs(c._bend_shape(xe, ze)[2]).max()
        off = np.hypot(xe[:, None] - x[None], ze[:, None] - z[None]).min(axis=1).max()
        assert off <= width / 2 - 0.0158 - 0.012 + 0.003                    # room to the edge is kept
        assert arc < np.abs(sh[2]).max() and c.bend_speed(arc) >= c.bend_speed(np.abs(sh[2]).max())


def test_faster_through_gentle_bends_than_through_sharp_ones():
    c = controller(**TURBO)
    v = [c.bend_speed(k) for k in (3.0, 6.0, 9.0, 12.0)]
    assert v == sorted(v, reverse=True) and v[0] > 1.4 * v[-1]


def _drive_straight(real, **kw):
    """The car really drives ``real`` m/s at a throttle for which the model expects 0.20 m/s."""
    c = controller(bend_plan=1, **kw)
    thr = c.p.model.throttle_for(0.20)
    for i in range(60):
        t = 0.05 * i
        c._record(t, Command(0.0, thr))
        c._note_travel(t, real * t)
    return c, c._predict_motion(2.6, 2.9)[1] / 0.3


@pytest.mark.parametrize("real", [0.14, 0.28])
def test_predicted_movement_follows_the_measured_speed(real):
    c, v = _drive_straight(real, measured_speed=1)
    assert v == pytest.approx(real, rel=0.12)
    _, v_old = _drive_straight(real)
    assert v_old == pytest.approx(0.20, rel=0.05)                           # off by default: the model's speed


def test_a_standing_car_does_not_change_the_speed_model():
    c, _ = _drive_straight(0.0, measured_speed=1)
    assert c._v_scale == 1.0


@pytest.mark.parametrize("real, stronger", [(0.12, True), (0.28, False)])
def test_stronger_throttle_only_while_slower_than_planned(real, stronger):
    out = []
    for kp in (0.0, 0.15):
        c, _ = _drive_straight(real, bend_kp_up=kp)
        c._goals.append((3.0, 0.20))
        c._t_last, c._last = 3.0, Command(0.0, 0.48)
        out.append(c._shape(Command(0.0, 0.48), 3.05).throttle)
    assert (out[1] > out[0] + 0.004) == stronger
    assert stronger or out[1] == out[0]


# ---- straight push (D-077, owner 2026-12-27) ----
def _push(x, z, v=0.2, steering=0.0, **kw):
    c = controller(**{**TURBO, "bend_end_mps": 0.20, "push_top_mps": 0.45, "push_brake_mps2": 0.30, **kw})
    c._last = Command(steering, 0.48)
    return c._straight_push(c._bend_shape(x, z), x, z, v)


def test_push_only_when_all_of_the_line_in_view_is_straight():
    x, z = np.zeros(38), np.linspace(0.05, 0.42, 38)
    assert 0.28 < _push(x, z) <= 0.45
    for side in (1, -1):
        bx, bz = _bend_ahead(0.25)
        assert _push(side * bx, bz) == 0.0                                  # a bend anywhere in view
    assert _push(x, z, steering=0.7) == 0.0                                 # still turning
    assert _push(x + 0.04, z) == 0.0                                        # beside the line
    assert _push(x[:15], z[:15]) == 0.0                                     # too little in view
    assert _push(x, z, push_top_mps=0.0) == 0.0                             # off by default


def test_push_is_slower_with_less_view_and_at_higher_speed():
    x, z = np.zeros(38), np.linspace(0.05, 0.42, 38)
    assert _push(x[:26], z[:26]) < _push(x, z)
    assert _push(x, z, v=0.4) < _push(x, z, v=0.2)
