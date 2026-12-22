"""Dash tracker (D-046) on the pink-mat simulator view."""
from pathlib import Path

import pytest

from racelab.perception.dash_tracker import DashTracker

PINK = Path(__file__).resolve().parents[1] / "tracks" / "pink_mat.json"


@pytest.mark.skipif(not PINK.exists(), reason="pink mat track not built")
def test_dash_chain_ahead_on_the_start_straight():
    from racelab.simulation.env import SimEnv
    from racelab.perception.camera import CameraModel
    from racelab.track_studio.spec import TrackSpec
    root = PINK.parents[1]
    cam = CameraModel.load(root / "configs" / "camera" / "xk6401_provisional.json")
    env = SimEnv(TrackSpec.load(PINK).to_track(), cam, seed=0)
    env.reset()
    from racelab.core.types import Command
    obs = None
    while obs is None:
        obs = env.step(Command(0.0, 0.0))
    r = DashTracker(cam).update(obs.image)
    assert len(r.chain) >= 2
    assert r.path is not None and abs(r.heading_change_deg) < 30   # straight ahead
    assert r.turn is None
