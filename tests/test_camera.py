import math

import numpy as np
import pytest

from racelab.perception.camera import CameraModel


@pytest.mark.parametrize("model", ["pinhole", "equidistant"])
def test_roundtrip(model):
    cam = CameraModel(0.032, 120.0, 0.555, model=model)
    x = np.array([-0.2, -0.05, 0.0, 0.1, 0.3])
    z = np.array([0.05, 0.1, 0.2, 0.4, 0.6])
    u, v = cam.ground_to_image(x, z, 1920, 1080)
    x2, z2 = cam.image_to_ground(u, v, 1920, 1080)
    assert np.allclose(x, x2, atol=1e-9) and np.allclose(z, z2, atol=1e-9)


@pytest.mark.parametrize("model", ["pinhole", "equidistant"])
def test_far_points_approach_horizon_and_centre_column(model):
    cam = CameraModel(0.032, 120.0, 0.555, model=model)
    u, v = cam.ground_to_image(np.array([0.0]), np.array([1e6]), 1920, 1080)
    assert abs(v[0] - 0.555 * 1080) < 0.5 and abs(u[0] - 960) < 1e-6


def test_above_horizon_is_nan():
    cam = CameraModel(0.032, 120.0, 0.555)
    x, z = cam.image_to_ground(np.array([960.0]), np.array([100.0]), 1920, 1080)
    assert np.isnan(z[0])


def test_focal_lengths():
    assert math.isclose(CameraModel(0.03, 120, 0.5, model="pinhole").focal_px(1920), 960 / math.tan(math.radians(60)))
    assert math.isclose(CameraModel(0.03, 120, 0.5).focal_px(1920), 960 / math.radians(60))


def test_provisional_config_loads():
    from pathlib import Path
    cam = CameraModel.load(Path(__file__).resolve().parents[1] / "configs/camera/xk6401_provisional.json")
    assert cam.status == "PROVISIONAL" and cam.model == "equidistant"


def test_bad_model_rejected():
    with pytest.raises(ValueError):
        CameraModel(0.03, 120, 0.5, model="nope")
