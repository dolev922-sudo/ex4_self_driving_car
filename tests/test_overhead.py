"""Overhead camera chain on synthetic pictures: calibration, tracking, camera moved, pose filter, FPV check."""

from __future__ import annotations

import math

import cv2
import numpy as np
import pytest

from racelab.drawdrive.limits import CarLimits
from racelab.overhead.floor import CalibrationError, MovedCheck, calibrate
from racelab.overhead.tracker import MarkerTracker, PoseMeasurement, PoseTrack
from racelab.perception.camera import CameraModel
from racelab.perception.fpv_guard import FpvGuard
from racelab.simulation.overhead import DrawWorld

CAR = CarLimits.load()
AREA = CAR.params.area_m
CAMERA = CameraModel.load("configs/camera/xk6401_provisional.json")


@pytest.fixture(scope="module")
def world():
    return DrawWorld(CAR.vehicle, AREA, CAMERA, seed=3)


@pytest.fixture(scope="module")
def floor(world):
    world.place(0.4, 0.3, 0.5)
    return calibrate(world.empty_views(), AREA, world.layout)


def gray(world, *pose, **kw):
    return cv2.cvtColor(world.over.render(*pose, **kw), cv2.COLOR_BGR2GRAY)


def test_calibration_round_trip_and_unknown_points(world, floor):
    p = np.random.default_rng(0).uniform([0, 0], AREA, (50, 2))
    assert np.abs(floor.to_floor(floor.to_image(p)) - p).max() < 1e-9
    true_px = cv2.perspectiveTransform(p[None], world.over.plane(0.0))[0]      # points never used for the fit
    assert 1000 * np.hypot(*(floor.to_floor(true_px) - p).T).max() < 1.5
    assert floor.height_m == pytest.approx(world.over.C[2], rel=0.08)


def test_calibration_needs_all_corners(world):
    g = gray(world, 0.4, 0.3, 0.0)
    g[:, : g.shape[1] // 2] = 150
    with pytest.raises(CalibrationError, match="not visible"):
        calibrate([g], AREA, world.layout)


def test_tracker_accuracy_everywhere(world, floor):
    tr, rng, pos, ang = MarkerTracker(floor, world.layout), np.random.default_rng(5), [], []
    for _ in range(60):
        x, y, a = rng.uniform(0.04, AREA[0] - 0.04), rng.uniform(0.04, AREA[1] - 0.04), rng.uniform(-math.pi, math.pi)
        m = tr.track(gray(world, x, y, a), 1.0)
        assert m is not None and m.t == 1.0
        pos.append(1000 * math.hypot(m.x - x, m.y - y))
        ang.append(abs(math.degrees(math.atan2(math.sin(m.yaw - a), math.cos(m.yaw - a)))))
    assert np.median(pos) < 2 and max(pos) < 5
    assert np.median(ang) < 1.5 and max(ang) < 6


def test_covered_marker_is_not_a_pose(world, floor):
    assert MarkerTracker(floor, world.layout).track(gray(world, 0.5, 0.4, 0.2, covered=True), 0.0) is None


def test_moved_camera_is_noticed_and_a_still_one_is_not(world, floor):
    chk = MovedCheck(floor, AREA, world.layout)
    assert all(chk.update(gray(world, 0.5, 0.4, 0.0)) < 1.0 for _ in range(4))
    try:
        world.over.set_pose(0.6)
        g = gray(world, 0.5, 0.4, 0.0)
        assert all(d is not None and d > 5.0 for d in (chk.update(g) for _ in range(4)))
    finally:
        world.over.set_pose(0.0)
    for _ in range(5):
        chk.update(np.full((1080, 1920), 150, np.uint8))
    assert chk.unseen == 5


def test_filter_rejects_one_jump_and_reports_a_real_one():
    f = PoseTrack()
    for i in range(10):
        assert f.add(PoseMeasurement(i / 30, 0.1 + 0.004 * i, 0.4, 0.0), i / 30) == "ok"
    assert f.speed() == pytest.approx(0.12, abs=0.001)
    far = [f.add(PoseMeasurement((10 + k) / 30, 0.5, 0.6, 0.0), 1.0) for k in range(3)]
    assert far == ["rejected", "rejected", "jumped"]
    g = PoseTrack()
    g.add(PoseMeasurement(0, 0.1, 0.4, 0.0), 0)
    assert g.add(PoseMeasurement(1 / 30, 0.1, 0.4, math.pi), 0) == "rejected"      # turned round in one frame


class TestFpvGuard:
    def guard(self, world, pose):
        g = FpvGuard(CAMERA, CAR.vehicle.length - CAR.vehicle.rear_overhang)
        for _ in range(8):
            assert not g.blocked(world.fpv.render(*pose), pose, AREA)
        return g

    def test_object_ahead_blocks_and_beside_does_not(self, world):
        pose = (0.4, 0.4, 0.0)
        g = self.guard(world, pose)
        bumper = pose[0] + CAR.vehicle.length - CAR.vehicle.rear_overhang
        try:
            for dx, dy, want in ((0.10, 0.0, True), (0.10, 0.09, False), (0.30, 0.0, False)):
                world.faults.obstacle = (bumper + dx, pose[1] + dy)
                world._apply_faults()
                got = [g.blocked(world.fpv.render(*pose), pose, AREA) for _ in range(6)]
                assert all(got) if want else not any(got), (dx, dy, got)
        finally:
            world.faults.obstacle = None
            world._apply_faults()

    def test_plain_floor_and_tile_joints_do_not_block(self, world):
        g = self.guard(world, (0.2, 0.4, 0.0))
        rng, hits = np.random.default_rng(2), 0
        for _ in range(150):
            pose = (rng.uniform(0.05, 1.45), rng.uniform(0.05, 0.75), rng.uniform(-math.pi, math.pi))
            hits += g.blocked(world.fpv.render(*pose), pose, AREA)
        assert hits == 0                    # includes the corner markers: they are outside the area
