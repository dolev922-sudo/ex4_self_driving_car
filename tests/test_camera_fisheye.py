"""Opt-in fisheye (Kannala-Brandt) lens model (D-056): round trip and agreement with OpenCV."""

import math
from pathlib import Path

import cv2
import numpy as np
import pytest

from racelab.perception.camera import CameraModel

ROOT = Path(__file__).resolve().parents[1]
INTR = ROOT / "configs/camera/xk6401_intrinsics_20261223.json"
BASE = ROOT / "configs/camera/xk6401_provisional.json"


@pytest.fixture(scope="module")
def cam():
    return CameraModel.load(BASE).with_fisheye(INTR)


def test_default_stays_equidistant():
    assert CameraModel.load(BASE).model == "equidistant"


@pytest.mark.parametrize("size", [(1280, 720), (640, 360)])
def test_round_trip_ground(cam, size):
    W, H = size
    x, z = np.meshgrid(np.linspace(-0.25, 0.25, 11), np.linspace(0.05, 0.8, 16))
    u, v = cam.ground_to_image(x, z, W, H)
    ok = (u >= 0) & (u < W) & (v >= 0) & (v < H)
    assert ok.sum() > 100
    x2, z2 = cam.image_to_ground(u[ok], v[ok], W, H)
    assert np.allclose(x2, x[ok], atol=1e-6) and np.allclose(z2, z[ok], atol=1e-6)


def test_matches_cv2_fisheye(cam):
    W, H = cam.calib_size
    fx, fy, cx, cy = cam.K
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])
    D = np.array(cam.D).reshape(4, 1)
    x, z = np.meshgrid(np.linspace(-0.2, 0.2, 9), np.linspace(0.06, 0.6, 10))
    x, z = x.ravel(), z.ravel()
    u, v = cam.ground_to_image(x, z, W, H)
    # same points in the camera frame (pitched up by p), projected by OpenCV
    p = cam.pitch_rad(W, H)
    h = cam.height_m
    pts = np.stack([x, h * math.cos(p) + z * math.sin(p), -h * math.sin(p) + z * math.cos(p)], 1)
    q, _ = cv2.fisheye.projectPoints(pts[:, None, :], np.zeros(3), np.zeros(3), K, D)
    q = q.reshape(-1, 2)
    assert np.allclose(u, q[:, 0], atol=1e-6) and np.allclose(v, q[:, 1], atol=1e-6)


def test_horizon_row(cam):
    W, H = cam.calib_size
    _, v = cam.ground_to_image(np.array([0.0]), np.array([1e6]), W, H)
    assert abs(float(v[0]) - cam.horizon_frac * H) < 0.5
