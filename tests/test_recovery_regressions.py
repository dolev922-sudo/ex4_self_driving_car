"""Recovery R1 regression tests for the verified findings (docs/RECOVERY_PLAN.md)."""

import numpy as np
import pytest

from racelab.controllers.base import ControllerParams
from racelab.controllers.classical import PPGains, PurePursuitController
from racelab.core.latest import LatestValue
from racelab.core.types import Command
from racelab.profile import Profile
from racelab.safety.supervisor import SafetyLimits, SafetySupervisor

PINK = "configs/profiles/pink_v1.json"


def _pp():
    cp = ControllerParams(model=Profile.load(PINK).controller_model(0.037), video_latency_s=0.15)
    return PurePursuitController(cp, PPGains())


def _straight():
    z = np.linspace(0.05, 0.4, 20)
    return np.zeros_like(z), z


# ---------------------------------------------------------------- finding B (P3)
def test_b_history_holds_the_capped_command_not_the_request():
    ctrl = _pp()
    sup = SafetySupervisor(LatestValue(), SafetyLimits(max_throttle=0.5, max_frame_age_s=None))
    sup.arm(True)
    ctrl.p.model.v_max_mps = 0.3        # a slow model: the controller asks for more than the cap
    x, z = _straight()
    t = 0.0
    for _ in range(10):
        out = ctrl.step(x, z, 1.0, t)
        sent = sup.process(out.command).command
        ctrl.note_applied(t, sent)
        t += 0.05
    assert out.command.throttle > 0.5                       # request above the cap ...
    assert max(c.throttle for _, c in ctrl._hist) <= 0.5 + 1e-9   # ... history = what was sent


def test_b_stops_and_manual_commands_enter_the_history():
    ctrl = _pp()
    x, z = _straight()
    ctrl.step(x, z, 1.0, 0.0)
    ctrl.note_applied(0.0, Command.stop())                   # e.g. disarmed / e-stop
    ctrl.note_applied(0.05, Command(-0.7, 0.45))             # manual driving between frames
    assert ctrl._hist[-2] == (0.0, Command.stop())
    assert ctrl._hist[-1] == (0.05, Command(-0.7, 0.45))
    ctrl.note_applied(0.01, Command(1.0, 1.0))               # never rewrites the past
    assert ctrl._hist[-1] == (0.05, Command(-0.7, 0.45))


def test_b_prediction_uses_the_applied_speed():
    """Dead reckoning with the capped throttle predicts less travel than the request would."""
    a, b = _pp(), _pp()
    for c in (a, b):
        c.p.model.v_max_mps = 0.3
    x, z = _straight()
    sup = SafetySupervisor(LatestValue(), SafetyLimits(max_throttle=0.5, max_frame_age_s=None))
    sup.arm(True)
    t = 0.0
    for _ in range(20):
        oa = a.step(x, z, 1.0, t)
        a.note_applied(t, sup.process(oa.command).command)
        b.step(x, z, 1.0, t)                                  # old behaviour: request kept
        t += 0.05
    za = a._predict_motion(0.0, t)[1]
    zb = b._predict_motion(0.0, t)[1]
    assert za < zb


# ---------------------------------------------------------------- finding E (P5) / turn FSM (P6)
def test_e_arclength_target_follows_a_hairpin():
    from racelab.controllers.base import point_at_arclength, point_at_distance
    a = np.linspace(0, np.pi, 60)                        # U-turn to the right, radius 0.08 m
    x, z = 0.08 - 0.08 * np.cos(a), 0.05 + 0.08 * np.sin(a)
    x = np.r_[np.zeros(5), x]; z = np.r_[np.linspace(0.0, 0.05, 5), z]
    ta = point_at_arclength(x, z, 0.20)
    td = point_at_distance(x, z, 0.20)
    assert ta[0] > 0.10 and ta[1] < 0.15                  # on the far side of the turn, close by
    assert abs(td[0] - ta[0]) > 0.02 or abs(td[1] - ta[1]) > 0.02


def _fsm():
    c = _pp()
    c.p.fsm = True
    c.p.compensate_latency = False
    return c


def test_fsm_turns_to_the_seen_side_when_the_road_leaves_the_view():
    c = _fsm()
    a = np.linspace(0, np.pi / 2, 30)                     # path bending 90 deg to the right
    x = np.r_[np.zeros(10), 0.1 - 0.1 * np.cos(a)]; z = np.r_[np.linspace(0.02, 0.1, 10), 0.1 + 0.1 * np.sin(a)]
    c.step(x, z, 1.0, 0.0)
    assert c.fsm_state == "FOLLOW" and c._fsm_side == 1
    out = c.step(np.zeros(0), np.zeros(0), 0.0, 1.0)      # road gone (past hold_s)
    assert c.fsm_state == "TURN" and out.status == "turn" and out.command.steering > 0


def test_fsm_releases_only_on_credible_paths_and_times_out_to_lost():
    c = _fsm()
    a = np.linspace(0, np.pi / 2, 30)
    x = np.r_[np.zeros(10), 0.1 - 0.1 * np.cos(a)]; z = np.r_[np.linspace(0.02, 0.1, 10), 0.1 + 0.1 * np.sin(a)]
    c.step(x, z, 1.0, 0.0)
    c.step(np.zeros(0), np.zeros(0), 0.0, 1.0)
    far = np.full(10, 0.2)                                # a path far to the side: not credible (D2)
    c.step(far, np.linspace(0.05, 0.3, 10), 1.0, 1.05)
    c.step(far, np.linspace(0.05, 0.3, 10), 1.0, 1.10)
    assert c.fsm_state == "TURN"
    xs, zs = _straight()
    c.step(xs, zs, 1.0, 1.15)
    c.step(xs, zs, 1.0, 1.20)
    assert c.fsm_state == "FOLLOW"
    d = _fsm()
    d.step(x, z, 1.0, 0.0)
    d.step(np.zeros(0), np.zeros(0), 0.0, 1.0)
    out = d.step(np.zeros(0), np.zeros(0), 0.0, 1.0 + d.p.fsm_turn_max_s + 0.1)
    assert d.fsm_state == "LOST" and out.command.throttle == 0.0
    out = d.step(xs, zs, 1.0, 9.0)                        # no auto-resume after LOST
    assert d.fsm_state == "LOST" and out.command.throttle == 0.0
