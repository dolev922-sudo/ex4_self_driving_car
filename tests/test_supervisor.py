import pytest

from racelab.core.latest import LatestValue
from racelab.core.types import Command
from racelab.safety import SafetyError, SafetyLimits, SafetyState, SafetySupervisor


def sup(**lim):
    out = LatestValue()
    return SafetySupervisor(out, SafetyLimits(**lim)), out


def test_starts_disarmed_and_publishes_stop():  # SR-01
    s, out = sup()
    assert s.state == SafetyState.DISARMED
    assert out.get().command == Command.stop()
    assert s.process(Command(0.5, 0.5), frame_age_s=0.0).command == Command.stop()


def test_arm_requires_authorization():  # SR-09
    s, _ = sup()
    with pytest.raises(SafetyError):
        s.arm(authorized=False)
    assert s.state == SafetyState.DISARMED


def test_armed_passes_and_clamps():  # SR-04
    s, _ = sup(max_abs_steering=0.5, max_throttle=0.2)
    s.arm(True)
    ac = s.process(Command(0.9, 0.9), frame_age_s=0.01)
    assert ac.command == Command(0.5, 0.2)
    ac = s.process(Command(-0.9, -1.0), frame_age_s=0.01)
    assert ac.command == Command(-0.5, 0.0)


def test_estop_latches_and_needs_ack_and_rearm():  # SR-02, SR-08
    s, out = sup()
    s.arm(True)
    s.estop("test")
    assert s.state == SafetyState.ESTOP and out.get().command == Command.stop()
    assert s.process(Command(0.1, 0.1), frame_age_s=0.0).command == Command.stop()
    with pytest.raises(SafetyError):
        s.arm(True)                  # no re-arm without acknowledge
    s.acknowledge()
    assert s.state == SafetyState.DISARMED
    assert s.process(Command(0.1, 0.1), frame_age_s=0.0).command == Command.stop()  # no auto-resume
    s.arm(True)
    assert s.process(Command(0.1, 0.1), frame_age_s=0.0).command == Command(0.1, 0.1)


@pytest.mark.parametrize("kwargs,lim", [
    (dict(request=Command(float("nan"), 0.1), frame_age_s=0.0), {}),
    (dict(request=Command(0.0, float("inf")), frame_age_s=0.0), {}),
    (dict(request=Command(0.0, 0.1), frame_age_s=0.0, deadline_ok=False), {}),
    (dict(request=Command(0.0, 0.1), frame_age_s=0.9), {}),
    (dict(request=Command(0.0, 0.1), frame_age_s=None), {}),
    (dict(request=Command(0.0, 0.1), frame_age_s=0.0, confidence=0.2), {"min_confidence": 0.5}),
    (dict(request=Command(0.0, 0.1), frame_age_s=0.0, confidence=None), {"min_confidence": 0.5}),
])
def test_faults_latch_and_publish_stop(kwargs, lim):  # SR-03
    s, out = sup(**lim)
    s.arm(True)
    ac = s.process(**kwargs)
    assert s.state == SafetyState.FAULT
    assert ac.command == Command.stop() and out.get().command == Command.stop()
    # still stopped on the next good request
    assert s.process(Command(0.0, 0.1), frame_age_s=0.0).command == Command.stop()


def test_frame_age_check_can_be_disabled_for_stand_tests():
    s, _ = sup(max_frame_age_s=None)
    s.arm(True)
    assert s.process(Command(0.0, 0.1)).command == Command(0.0, 0.1)


def test_fault_during_estop_keeps_estop():
    s, _ = sup()
    s.arm(True)
    s.estop("x")
    s.fault("y")
    assert s.state == SafetyState.ESTOP


def test_transitions_logged():
    s, _ = sup()
    s.arm(True)
    s.disarm()
    states = [(t.src, t.dst) for t in s.transitions]
    assert states == [(SafetyState.DISARMED, SafetyState.ARMED),
                      (SafetyState.ARMED, SafetyState.DISARMED)]
