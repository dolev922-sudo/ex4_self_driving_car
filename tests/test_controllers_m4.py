"""M4 controllers: sign conventions, latency compensation, hold/lost, speed planner."""

import math

import numpy as np
import pytest

from racelab.controllers.base import ControllerParams, NominalModel, PathController
from racelab.controllers.classical import CONTROLLERS, make_controller
from racelab.core.types import Command

Z = np.linspace(0.06, 0.55, 30)
NAMES = [n for n in CONTROLLERS if n != "arc"]  # arc needs a BEV road grid: tests/test_arc_controller.py


def params(**kw):
    cp = ControllerParams(compensate_latency=False, steer_rate_per_s=1e9, throttle_rate_per_s=1e9, **kw)
    cp.model = NominalModel(camera_ahead_m=0.0)
    return cp


def first(name, x, z=Z, conf=0.9, **kw):
    c = make_controller(name, params(**kw))
    return c.step(x, z, conf, 0.0, frame_age_s=0.0)


@pytest.mark.parametrize("name", NAMES)
def test_straight_centred_path_gives_straight_wheels(name):
    out = first(name, np.zeros_like(Z))
    assert abs(out.command.steering) < 0.02 and out.command.throttle > 0.2 and out.status == "ok"


@pytest.mark.parametrize("name", NAMES)
@pytest.mark.parametrize("side", [-1, 1])
def test_offset_and_curve_steer_towards_the_path(name, side):
    assert np.sign(first(name, side * 0.05 + 0 * Z).command.steering) == side      # path to the side
    assert np.sign(first(name, side * 1.5 * Z ** 2).command.steering) == side      # curve to the side


@pytest.mark.parametrize("name", NAMES)
def test_tighter_curve_is_slower(name):
    gentle = first(name, 0.5 * Z ** 2, v_cap_mps=0.8, latency_speed_k=0.0)
    tight = first(name, 3.0 * Z ** 2, v_cap_mps=0.8, latency_speed_k=0.0)
    assert tight.v_ref < gentle.v_ref


def test_latency_cap_reduces_speed():
    fast = first("pure_pursuit", np.zeros_like(Z), v_cap_mps=0.8, latency_speed_k=0.09, video_latency_s=0.05)
    slow = first("pure_pursuit", np.zeros_like(Z), v_cap_mps=0.8, latency_speed_k=0.09, video_latency_s=0.30)
    assert slow.v_ref < fast.v_ref


def test_dead_reckoning_signs():
    c = make_controller("pure_pursuit", params(actuator_latency_s=0.0))
    for k in range(20):                       # 1 s of right steering at half throttle
        c._record(k * 0.05, Command(1.0, 0.5))
    dx, dz, dyaw = c._predict_motion(1.0, 1.1)
    assert dz > 0 and dyaw > 0 and dx > 0     # forward, turning right


def test_compensation_moves_path_against_ego_motion():
    """Driving straight for the latency means the seen path is closer than it was."""
    cp = params(video_latency_s=0.2, actuator_latency_s=0.0)
    cp.compensate_latency = True
    c = make_controller("pure_pursuit", cp)
    for k in range(40):
        c._record(k * 0.05, Command(0.0, 0.6))
    x = np.full_like(Z, 0.03)
    out = c.step(x, Z, 0.9, 2.0, frame_age_s=0.2)
    assert out.path_xz[:, 1].min() < Z.min() - 0.02


@pytest.mark.parametrize("name", NAMES)
def test_hold_then_lost(name):
    c = make_controller(name, params(hold_s=0.3, video_latency_s=0.0))
    ok = c.step(0.02 + 0 * Z, Z, 0.9, 0.0, frame_age_s=0.0)
    assert ok.status == "ok"
    hold = c.step(np.array([]), np.array([]), 0.0, 0.1, frame_age_s=0.0)
    assert hold.status == "hold" and hold.command.throttle > 0
    lost = c.step(np.array([]), np.array([]), 0.0, 0.6, frame_age_s=0.0)
    assert lost.status == "lost" and lost.command.throttle == 0.0


@pytest.mark.parametrize("name", NAMES)
def test_nan_points_are_ignored(name):
    x = np.zeros_like(Z)
    x[::3] = np.nan
    out = first(name, x)
    assert out.command.is_finite() and out.status == "ok"


@pytest.mark.parametrize("name", NAMES)
def test_rate_limits_and_bounds(name):
    cp = params()
    cp.steer_rate_per_s = 2.0
    c = make_controller(name, cp)
    c.step(np.zeros_like(Z), Z, 0.9, 0.0, frame_age_s=0.0)
    out = c.step(0.3 * Z ** 0 + 2.0 * Z ** 2, Z, 0.9, 0.05, frame_age_s=0.0)
    assert out.command.steering <= 2.0 * 0.05 + 1e-9
    assert -1.0 <= out.command.steering <= 1.0 and 0.0 <= out.command.throttle <= 1.0


def test_steering_mapping_uses_profile_full_scale_not_constant():
    m = NominalModel(steer_full_scale_deg=10.0)
    assert m.steering_for(math.radians(5)) == pytest.approx(0.5)
    assert m.steering_for(math.radians(30)) == 1.0
    assert m.throttle_for(0.0) == 0.0 and m.speed_for(m.throttle_for(0.4)) == pytest.approx(0.4)


def test_base_is_abstract():
    with pytest.raises(NotImplementedError):
        PathController(params()).step(np.zeros_like(Z), Z, 0.9, 0.0, 0.0)


# ------------------------------------------------------------------ corner mode (KI-37)
Z_SHORT = np.linspace(0.03, 0.16, 20)


@pytest.mark.parametrize("name", NAMES)
@pytest.mark.parametrize("side", [-1, 1])
def test_lost_in_a_turn_enters_corner_mode_at_full_lock(name, side):
    c = make_controller(name, params())
    x = side * 6.0 * Z_SHORT ** 2               # path bends hard to one side at its far end
    out = c.step(x, Z_SHORT, 0.9, 0.0)
    assert out.status == "ok" and out.v_ref <= c.p.corner_entry_mps + 1e-9   # slow approach
    t, out = 0.0, None
    for _ in range(40):                          # road lost (camera sees only the kerb)
        t += 0.05
        out = c.step(np.array([]), np.array([]), 0.0, t)
    assert out.status == "corner"
    assert out.command.steering == pytest.approx(side, abs=1e-6)
    assert 0 < out.command.throttle < 0.5
    t += 0.05
    out = c.step(np.zeros(Z.size), Z, 0.9, t)    # road seen again -> normal control
    assert out.status == "ok"


@pytest.mark.parametrize("name", NAMES)
def test_corner_mode_times_out_to_stop_without_auto_resume(name):
    c = make_controller(name, params())
    c.step(6.0 * Z_SHORT ** 2, Z_SHORT, 0.9, 0.0)
    t, out = 0.0, None
    while t < c.p.corner_max_s + 0.5:
        t += 0.05
        out = c.step(np.array([]), np.array([]), 0.0, t)
    assert out.status == "lost" and out.command.throttle == 0.0
    for _ in range(5):                           # still lost: stays stopped
        t += 0.05
        out = c.step(np.array([]), np.array([]), 0.0, t)
        assert out.status == "lost" and out.command.throttle == 0.0


@pytest.mark.parametrize("name", NAMES)
def test_straight_path_lost_does_not_enter_corner_mode(name):
    c = make_controller(name, params())
    c.step(np.zeros(30), Z, 0.9, 0.0)
    t, out = 0.0, None
    for _ in range(20):
        t += 0.05
        out = c.step(np.array([]), np.array([]), 0.0, t)
    assert out.status in ("hold", "lost") and out.status != "corner"


@pytest.mark.parametrize("name", NAMES)
def test_gentle_turn_at_short_range_and_memory(name):
    """Real run 2026-12-21: before a 90-deg turn the visible path was short (~0.09 m) and bent
    only ~8-13 deg. That must arm corner mode, and a frame that misses the bend must not
    forget it (corner_memory_s)."""
    c = make_controller(name, params())
    zs = np.linspace(0.03, 0.09, 15)
    bend = math.tan(math.radians(14.0)) / (2 * zs.max())       # far-end heading ~14 deg right
    c.step(bend * zs ** 2, zs, 0.9, 0.0)
    assert c._turn_dir == 1
    c.step(np.zeros(zs.size), zs, 0.9, 0.05)                    # one frame without the bend
    assert c._turn_dir == 1
    t, out = 0.05, None
    for _ in range(10):
        t += 0.05
        out = c.step(np.array([]), np.array([]), 0.0, t)
    assert out.status == "corner" and out.command.steering == pytest.approx(1.0, abs=1e-6)
    c2 = make_controller(name, params())
    c2.step(bend * zs ** 2, zs, 0.9, 0.0)
    c2.step(np.zeros(Z.size), Z, 0.9, 0.05)                     # long straight road visible
    assert c2._turn_dir == 0


def test_speed_is_low_passed_and_confidence_has_a_floor():
    """Real run 2026-12-21: noisy confidence made the throttle jump; speed is now smoothed."""
    c = make_controller("pure_pursuit", params())
    assert c._smooth_speed(0.0, 0.0) == 0.0
    v = c._smooth_speed(0.4, 0.05)                         # step up: only part of the way
    assert 0.0 < v < 0.4 * 0.2
    v_dn = c._smooth_speed(0.0, 0.10)                      # step down reacts faster
    assert v_dn < v
    x0 = np.zeros(Z.size)
    o_lo = make_controller("pure_pursuit", params()).step(x0, Z, 0.3, 0.0)
    o_hi = make_controller("pure_pursuit", params()).step(x0, Z, 0.9, 0.0)
    assert 0.5 * o_hi.v_ref <= o_lo.v_ref < o_hi.v_ref    # low confidence slows, never to ~0


def test_short_visible_road_slows_the_car():
    """Real runs 2026-12-21: the car reached turns too fast; a short visible road caps speed."""
    p_long = make_controller("pure_pursuit", params())._plan_speed(np.zeros(Z.size), Z, 0.9, "ok")
    zs = np.linspace(0.03, 0.09, 15)
    p_short = make_controller("pure_pursuit", params())._plan_speed(np.zeros(zs.size), zs, 0.9, "ok")
    assert p_short < p_long


def test_turn_hint_caps_speed_and_sets_corner_side():
    """D-040: the road opens to the right ahead -> slow approach, corner mode turns right."""
    zc = np.linspace(0.03, 0.30, 25)
    c = make_controller("pure_pursuit", params())
    c.step(np.zeros(zc.size), zc, 0.9, 0.0)
    free = c.step(np.zeros(zc.size), zc, 0.9, 0.5).v_ref
    c = make_controller("pure_pursuit", params())
    c.step(np.zeros(zc.size), zc, 0.9, 0.0, turn_hint=(1, 0.2))
    o = c.step(np.zeros(zc.size), zc, 0.9, 0.5, turn_hint=(1, 0.2))
    assert o.v_ref <= c.p.corner_entry_mps + 1e-9 < free
    lost = c.step(np.zeros(0), np.zeros(0), 0.0, 0.6)
    assert lost.status == "corner" and lost.command.steering > 0


def test_far_turn_hint_is_ignored_and_forced_corner_is_opt_in():
    zc = np.linspace(0.03, 0.30, 25)
    c = make_controller("pure_pursuit", params())
    assert c.step(np.zeros(zc.size), zc, 0.9, 0.0, turn_hint=(1, 0.5)).status == "ok"
    assert c._hint is None
    c = make_controller("pure_pursuit", params(hint_trigger_m=0.12))
    o = c.step(np.zeros(zc.size), zc, 0.9, 0.0, turn_hint=(-1, 0.10))
    assert o.status == "corner" and o.command.steering < 0
    # the opening passed below the view: keep turning for hint_hold_s, then follow the path
    assert c.step(np.zeros(zc.size), zc, 0.9, 0.3).status == "corner"
    assert c.step(np.zeros(zc.size), zc, 0.9, 1.5).status == "ok"


def test_racing_line_stays_in_corridor_and_is_smoother():
    from racelab.controllers.base import racing_line
    z = np.linspace(0.05, 0.40, 40)
    xc = np.where(z < 0.2, 0.0, ((z - 0.2) / 0.2) ** 2 * 0.15)      # straight, then a right turn
    half = 0.03
    y = racing_line(xc, z, half)
    assert np.all(np.abs(y - xc) <= half + 1e-9)
    assert abs(y[-1] - xc[-1]) < 1e-6                                 # ends on the centre line
    assert y[10] > 0.005                                              # moves early toward the turn
    assert np.abs(np.diff(y, 2)).sum() < np.abs(np.diff(xc, 2)).sum()
    assert np.allclose(racing_line(xc, z, 0.0), xc, atol=1e-6)        # no corridor -> centre


def test_racing_line_off_by_default():
    from racelab.controllers.base import ControllerParams
    assert ControllerParams().racing_frac == 0.0


def _pp():
    return make_controller("pure_pursuit", ControllerParams())


def test_chain_turn_side_is_remembered_until_road_is_lost():
    c = _pp()
    z = np.linspace(0.03, 0.25, 30)
    x = np.zeros_like(z)
    t = 0.0
    for _ in range(5):
        c.step(x, z, 0.9, t, turn_hint=(-1, 0.14, "chain")); t += 0.04
    for _ in range(15):                           # 0.6 s of a short straight-looking path
        c.step(x[:12], z[:12], 0.9, t); t += 0.04
    out = None
    for _ in range(3):
        out = c.step(np.zeros(0), np.zeros(0), 0.0, t); t += 0.04
    assert out.status == "corner" and out.command.steering < -0.5


def test_wide_entry_moves_path_to_outside_of_turn():
    p = ControllerParams(wide_entry_frac=0.5)
    c = make_controller("pure_pursuit", p)
    z = np.linspace(0.03, 0.25, 30)
    x = np.zeros_like(z)
    out = c.step(x, z, 0.9, 0.0, turn_hint=(-1, 0.20, "chain"), road_width=0.07)
    assert out.command.steering > 0.0             # left turn ahead -> keep right first


@pytest.mark.parametrize("name", NAMES)
@pytest.mark.parametrize("side", [-1, 1])
def test_turn_commitment_holds_until_back_on_road(name, side):
    # D-045: after a corner starts, a road seen off-centre / at an angle (the car has not come
    # round yet) must not end the turn; a centred, aligned road does
    c = make_controller(name, params(commit_enable=True))
    c.step(side * 6.0 * Z_SHORT ** 2, Z_SHORT, 0.9, 0.0, turn_hint=(side, 0.3, "line"))
    t = 0.0
    for _ in range(6):                           # road lost in the turn -> corner, commit
        t += 0.05
        out = c.step(np.array([]), np.array([]), 0.0, t)
    assert out.status in ("corner", "commit") and out.command.steering == pytest.approx(side, abs=1e-6)
    for _ in range(6):                           # some road, still at 40 deg to the car
        t += 0.05
        out = c.step(side * (0.03 + math.tan(math.radians(40)) * Z), Z, 0.9, t)
        assert out.status == "commit" and out.command.steering == pytest.approx(side, abs=1e-6)
    t += 0.05
    out = c.step(np.zeros(Z.size), Z, 0.9, t)    # centred and aligned: normal tracking
    assert out.status == "ok"


@pytest.mark.parametrize("name", NAMES)
def test_turn_commitment_times_out_to_stop(name):
    c = make_controller(name, params(commit_enable=True))
    c.step(6.0 * Z_SHORT ** 2, Z_SHORT, 0.9, 0.0, turn_hint=(1, 0.3, "line"))
    t, out = 0.0, None
    while t < c.p.corner_max_s + 0.5:
        t += 0.05
        out = c.step(0.03 + math.tan(math.radians(40)) * Z if t > 0.3 else np.array([]),
                     Z if t > 0.3 else np.array([]), 0.9 if t > 0.3 else 0.0, t)
    assert out.status == "lost" and out.command.throttle == 0.0
    for _ in range(5):                           # a road in view does not restart it
        t += 0.05
        out = c.step(np.zeros(Z.size), Z, 0.9, t)
        assert out.status == "lost" and out.command.throttle == 0.0
    c.reset()                                    # re-arm resets the controller
    assert c.step(np.zeros(Z.size), Z, 0.9, t + 0.05).status == "ok"


@pytest.mark.parametrize("name", NAMES)
def test_no_commitment_without_a_recent_turn_cue(name):
    # a side guessed only from the far end of a fading path does not lock the wheels
    c = make_controller(name, params(commit_enable=True))
    c.step(6.0 * Z_SHORT ** 2, Z_SHORT, 0.9, 0.0)
    t = 0.0
    for _ in range(6):
        t += 0.05
        out = c.step(np.array([]), np.array([]), 0.0, t)
    assert out.status == "corner"
    t += 0.05
    out = c.step(0.03 + math.tan(math.radians(40)) * Z, Z, 0.9, t)
    assert out.status == "ok"                    # any confident road ends the corner, as before
