import json
from pathlib import Path

import pytest

from racelab.calibration import ActuatorProfile, CalibrationError, PiecewiseMap
from racelab.core.types import Command

ROOT = Path(__file__).resolve().parents[1]
PROVISIONAL = ROOT / "configs" / "vehicles" / "xk6401_provisional.json"


def make(steer_pts=((-1, 64), (0, 100), (1, 192)), dead_band=0.0,
         thr_pts=((0, 128), (1, 138)), stop=128):
    return ActuatorProfile("t", "TEST", PiecewiseMap(tuple(steer_pts)), dead_band,
                           PiecewiseMap(tuple(thr_pts)), stop)


def test_provisional_profile_loads_and_is_marked_provisional():
    prof = ActuatorProfile.load(PROVISIONAL)
    assert prof.status == "PROVISIONAL"
    assert prof.steering_center_raw == 100
    assert prof.to_raw(Command.stop()) == (100, 128)


def test_asymmetric_steering_interpolation_and_clamping():
    prof = make()
    assert prof.steering_raw(-1) == 64 and prof.steering_raw(1) == 192
    assert prof.steering_raw(-0.5) == 82 and prof.steering_raw(0.5) == 146
    assert prof.steering_raw(-5) == 64 and prof.steering_raw(5) == 192


def test_steering_is_monotone_over_domain():
    prof = make(steer_pts=((-1, 40), (-0.3, 90), (0, 100), (0.4, 150), (1, 200)))
    vals = [prof.steering_raw(x / 100) for x in range(-100, 101)]
    assert all(b >= a for a, b in zip(vals, vals[1:]))


def test_decreasing_map_supported():
    prof = make(steer_pts=((-1, 200), (0, 120), (1, 40)))
    assert prof.steering_raw(1) == 40 and prof.steering_raw(-1) == 200


def test_dead_band():
    prof = make(dead_band=0.1)
    assert prof.steering_raw(0.09) == 100 and prof.steering_raw(-0.09) == 100
    assert prof.steering_raw(0.2) != 100


def test_throttle_zero_negative_nan_mean_stop():
    prof = make()
    for t in (0.0, -0.5, float("nan"), float("-inf")):
        assert prof.throttle_raw(t) == 128
    assert prof.throttle_raw(1.0) == 138 and prof.throttle_raw(3.0) == 138


def test_non_finite_steering_rejected():
    with pytest.raises(CalibrationError):
        make().steering_raw(float("nan"))


@pytest.mark.parametrize("pts", [
    ((-1, 64),),                              # too few
    ((-1, 64), (0, 100), (0, 120), (1, 192)),  # duplicate x
    ((-1, 64), (0, 100), (1, 90)),             # non-monotone
    ((-1, 64), (0, 100), (1, 300)),            # out of byte range
])
def test_invalid_maps_rejected(pts):
    with pytest.raises(CalibrationError):
        PiecewiseMap(pts)


def test_profile_validation():
    with pytest.raises(CalibrationError):
        make(steer_pts=((-0.5, 64), (0, 100), (1, 192)))  # does not cover -1
    with pytest.raises(CalibrationError):
        make(steer_pts=((-1, 64), (1, 192)))               # no explicit centre
    with pytest.raises(CalibrationError):
        make(thr_pts=((0, 130), (1, 138)))                 # f(0) != stop


def test_schema_version_checked(tmp_path):
    d = json.loads(PROVISIONAL.read_text())
    d["schema_version"] = 99
    f = tmp_path / "p.json"
    f.write_text(json.dumps(d))
    with pytest.raises(CalibrationError):
        ActuatorProfile.load(f)
