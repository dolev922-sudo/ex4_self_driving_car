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
