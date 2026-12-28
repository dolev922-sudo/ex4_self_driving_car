"""Pink-mat simulator (2026-12-22): photo texture track and the measured vehicle preset."""

from pathlib import Path

import numpy as np
import pytest

from racelab.core.types import Command
from racelab.simulation.vehicle import Vehicle, VehicleParams, xk6401_measured

ROOT = Path(__file__).resolve().parents[1]
PINK = ROOT / "tracks" / "pink_mat.json"


def _drive(vp: VehicleParams, steer: float, thr: float, t: float = 2.0) -> float:
    v = Vehicle(vp)
    v.reset(0.0, 0.0, 0.0)
    v.command(Command(steer, thr))
    for _ in range(int(t / 0.005)):
        v.step(0.005)
    return v.state.v


def test_lock_raises_the_throttle_dead_zone():
    # profile v1 models the 2026-12-22 stall at full lock; v2 (manual-lap VO) found no slow-down at lock
    vp = xk6401_measured(profile="configs/profiles/pink_v1.json")
    assert _drive(vp, 0.0, 0.43) > 0.01            # moves on a straight
    assert _drive(vp, 1.0, 0.43) == pytest.approx(0.0, abs=1e-9)   # stalls at full lock
    assert _drive(vp, 1.0, 0.5) > 0.01             # moves at lock with more throttle


def test_measured_preset_turns_right_sharper_than_left():
    def yaw_rate(s):
        v = Vehicle(xk6401_measured())
        v.reset(0.0, 0.0, 0.0)
        v.command(Command(s, 0.5))
        for _ in range(400):
            v.step(0.005)
        y0 = v.state.yaw
        for _ in range(200):
            v.step(0.005)
        return (v.state.yaw - y0) / 1.0
    r, l = yaw_rate(1.0), yaw_rate(-1.0)
    assert r < 0 < l                                 # + steering = right = negative yaw rate
    assert abs(r) > 1.3 * abs(l)


@pytest.mark.skipif(not PINK.exists(), reason="pink mat track not built")
def test_pink_track_uses_its_photo_texture():
    from racelab.simulation.render import WorldMap
    from racelab.track_studio.spec import TrackSpec
    tr = TrackSpec.load(PINK).to_track()
    assert tr.texture and Path(tr.texture["path"]).exists()
    w = WorldMap(tr)
    assert w.res == pytest.approx(tr.texture["res"])
    # the whole centreline lies on the texture, on pink (not on the floor)
    px = np.round(w.to_px(tr.centre)).astype(int)
    assert (px[:, 0] >= 0).all() and (px[:, 0] < w.w).all() and (px[:, 1] >= 0).all() and (px[:, 1] < w.h).all()
    b, g, r = np.median(w.image[px[:, 1], px[:, 0]], axis=0)
    assert r > g + 30 and r > b                      # pink-ish road under the centreline
