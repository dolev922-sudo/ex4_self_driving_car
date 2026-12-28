"""R1-P2: one experiment profile drives the real-car session and the simulator identically."""

import dataclasses
import math

import pytest

from racelab.controllers.base import NominalModel
from racelab.live.plants import SimPlant
from racelab.live.session import LiveSession, SessionConfig
from racelab.profile import Profile
from racelab.simulation.vehicle import VehicleParams, xk6401_measured

PINK = "configs/profiles/pink_v2.json"


def test_profile_loads_and_is_si():
    p = Profile.load(PINK)
    vp = p.vehicle_params()
    assert vp.steer_full_right_deg != vp.steer_full_left_deg        # asymmetric car
    assert p.camera().height_m == pytest.approx(0.032)              # measured lens height (D-048)
    assert p.controller_name() in ("pure_pursuit", "pid")
    assert p.perception()["auto_width"] is True                     # no mat-specific width constant


def test_measured_preset_is_the_profile():
    assert xk6401_measured() == Profile.load(PINK).vehicle_params()
    assert xk6401_measured(left_lock_deg=12.0).steer_full_left_deg == 12.0


def test_controller_model_matches_simulator_vehicle():
    p = Profile.load(PINK)
    vp, m = p.vehicle_params(), p.controller_model(0.037)
    for steering in (-1.0, -0.4, 0.0, 0.5, 1.0):
        for v in (0.0, 0.15, 0.3):
            d_sim = math.radians(steering * (vp.steer_full_right_deg if steering > 0 else vp.steer_full_left_deg))
            d_sim /= 1.0 + vp.understeer * v * v
            assert m.delta_for(steering, v) == pytest.approx(d_sim)
            assert m.steering_for(m.delta_for(steering, v), v) == pytest.approx(steering)
        dz = vp.throttle_dead_zone + (vp.throttle_dead_zone_lock - vp.throttle_dead_zone) * abs(steering)
        assert m.speed_for(dz - 1e-3, steering) == 0.0 and m.speed_for(dz + 0.05, steering) > 0.0


def test_default_model_unchanged_for_old_configs():
    m = NominalModel()
    assert m.delta_for(1.0) == pytest.approx(math.radians(25.0)) == -m.delta_for(-1.0)
    assert m.throttle_for(0.0) == 0.0 and m.speed_for(0.08) == 0.0


def test_live_session_and_sim_plant_use_the_profile_vehicle():
    p = Profile.load(PINK)
    veh = dict(p.data["vehicle"])
    plant = SimPlant(seed=1, oval_track=True, vehicle=veh, camera_file=p.data["camera"])
    assert dataclasses.asdict(plant.env.vehicle.p) == dataclasses.asdict(p.vehicle_params())
    s = LiveSession(plant, SessionConfig(realtime=False, record=False, vehicle=veh, profile=p.effective()))
    assert s.controller.p.model == p.controller_model(plant.camera.camera_ahead_of_rear_axle_m)


def test_profile_rejects_unknown_vehicle_keys(tmp_path):
    import json
    d = json.loads(Profile.load(PINK).path.read_text())
    d["vehicle"]["steer_limit_deg"] = 20
    f = tmp_path / "bad.json"
    f.write_text(json.dumps(d))
    with pytest.raises(ValueError, match="unknown vehicle keys"):
        Profile.load(f).vehicle_params()


def test_white_profile_sets_the_brightness_checks_and_the_pink_ones_do_not():
    from racelab.profile import Profile
    w = Profile.load("configs/profiles/white_fast.json")
    assert w.surface_light_min() > 0 and w.perception()["params"]["dash_side_light"] > 0
    for name in ("pink_u", "pink_v2_fast"):
        q = Profile.load(f"configs/profiles/{name}.json")
        assert q.surface_light_min() == 0 and "dash_side_light" not in q.perception()["params"]
