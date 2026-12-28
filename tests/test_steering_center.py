"""--steering-center-raw: neutral trim without touching the lock end points (H-STEER-1)."""

import pytest

from racelab.calibration import ActuatorProfile
from racelab.live.plants import ROOT, with_steering_center


def test_centre_moves_and_locks_stay():
    base = ActuatorProfile.load(ROOT / "configs/vehicles/xk6401_provisional.json")
    p = with_steering_center(base, 110)
    assert p.steering_center_raw == 110
    assert p.steering_raw(-1.0) == base.steering_raw(-1.0)
    assert p.steering_raw(1.0) == base.steering_raw(1.0)
    assert base.steering_raw(-1.0) < p.steering_raw(-0.5) < 110 < p.steering_raw(0.5) < base.steering_raw(1.0)


@pytest.mark.parametrize("bad", [0, 64, 200, 255])
def test_centre_outside_locks_is_rejected(bad):
    base = ActuatorProfile.load(ROOT / "configs/vehicles/xk6401_provisional.json")
    with pytest.raises(ValueError):
        with_steering_center(base, bad)


def test_left_lock_can_be_moved_alone():
    from racelab.live.plants import with_steering_left
    base = with_steering_center(ActuatorProfile.load(ROOT / "configs/vehicles/xk6401_provisional.json"), 108)
    p = with_steering_left(base, 56)
    assert (p.steering_raw(-1.0), p.steering_raw(0.0), p.steering_raw(1.0)) == (56, 108, base.steering_raw(1.0))
    assert all(p.steering_raw(s) == base.steering_raw(s) for s in (-0.9, -0.5, -0.1, 0.4))
    for bad in (0, 47, 108, 150):
        with pytest.raises(ValueError):
            with_steering_left(base, bad)
