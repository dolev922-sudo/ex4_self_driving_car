"""Dash tracker faults seen in run 20261223_174356, on drawn views (no recording needed)."""

from __future__ import annotations

import math
from pathlib import Path

import cv2
import numpy as np
import pytest

from racelab.perception.camera import CameraModel
from racelab.perception.dash_tracker import Dash, DashParams, DashTracker

ROOT = Path(__file__).resolve().parents[1]
CAM = CameraModel.load(ROOT / "configs" / "camera" / "xk6401_provisional.json")
W, H = 1280, 720
NEW = dict(near_close_px=31, path_memory=True, link_dir_weight=0.85, max_bend_deg=40.0)


def _view(dashes, width=0.006, length=0.032):
    """Pink ground with dark dashes given as (x, z, heading deg from straight ahead)."""
    img = np.full((H, W, 3), (160, 110, 200), np.uint8)
    for x, z, a in dashes:
        s, c = math.sin(math.radians(a)), math.cos(math.radians(a))
        t = np.concatenate([np.linspace(-1, 1, 12), np.linspace(1, -1, 12)]) * length / 2
        w = np.concatenate([np.full(12, 1.0), np.full(12, -1.0)]) * width / 2
        u, v = CAM.ground_to_image(x + t * s + w * c, z + t * c - w * s, W, H)
        cv2.fillPoly(img, [np.stack([u, v], 1).round().astype(np.int32)], (25, 25, 25))
    return img


def _right_bend(z0):
    """Dashes straight ahead, then a sharp right bend that comes back towards the car's distance."""
    return [(0.0, z0, 0), (0.012, z0 + 0.045, 30), (0.05, z0 + 0.075, 70),
            (0.10, z0 + 0.075, 100), (0.145, z0 + 0.055, 118), (0.185, z0 + 0.03, 122)]


def test_dash_right_in_front_of_the_car_is_found():
    img = _view([(0.0, 0.075, 0), (0.0, 0.13, 0), (0.0, 0.185, 0)])
    old = [d.z for d in DashTracker(CAM).find_dashes(img)]
    new = [d.z for d in DashTracker(CAM, DashParams(near_close_px=31)).find_dashes(img)]
    assert not any(z < 0.09 and abs(z - 0.075) < 0.008 for z in old)      # the fault
    assert sum(abs(z - 0.075) < 0.008 for z in new) == 1                  # found once, no duplicates
    assert sum(abs(z - 0.13) < 0.01 for z in new) == 1


@pytest.mark.parametrize("z0", [0.10, 0.09, 0.08, 0.07])
def test_bend_keeps_its_side_while_the_car_approaches(z0):
    t = DashTracker(CAM, DashParams(**NEW))
    for z in np.arange(z0 + 0.03, z0 - 1e-9, -0.005):
        r = t.update(_view(_right_bend(float(z))))
        assert len(r.chain) >= 4
        assert abs(r.chain[0].x) < 0.03                # read from the car outwards ...
        assert r.turn is not None and r.turn[0] == 1   # ... so the bend is to the right


def test_path_under_the_car_does_not_swing_sideways():
    r = DashTracker(CAM, DashParams(**NEW)).update(_view(_right_bend(0.09)))
    near = r.path[r.path[:, 1] < 0.08]
    assert len(near) and np.abs(near[:, 0]).max() < 0.02


def test_defaults_unchanged():
    p = DashParams()
    assert p.near_close_px == 0 and p.path_memory is False


# --- U-turn options (pink_u profile): short chains and the side the line left the view on ---
def _turning_tracker(**kw):
    """A tracker that has just followed a line bending away to the right."""
    from racelab.perception.dash_tracker import Dash
    tr = DashTracker(CAM, DashParams(path_memory=True, link_dir_weight=0.85, max_bend_deg=40, **kw))
    marks = [Dash(0.03, 0.08, 0.7, 0.7, 0.03, 0.006), Dash(0.075, 0.11, 0.9, 0.43, 0.03, 0.006),
             Dash(0.125, 0.125, 0.98, 0.2, 0.03, 0.006)]
    frame = np.zeros((360, 640, 3), np.uint8)
    tr.find_dashes = lambda img: list(marks)
    for _ in range(3):
        res = tr.update(frame)
        assert len(res.chain) == 3
    return tr, frame, Dash


def test_no_new_chain_on_the_other_side_after_the_line_left_the_view():
    for frames, expected in ((0, True), (30, False)):
        tr, frame, Dash = _turning_tracker(exit_side_frames=frames)
        tr.find_dashes = lambda img: []
        for _ in range(5):
            tr.update(frame)
        edge = [Dash(-0.06, 0.08 + 0.045 * i, 0.0, 1.0, 0.03, 0.006) for i in range(3)]
        tr.find_dashes = lambda img: list(edge)
        assert (tr.update(frame).path is not None) is expected


def test_exit_side_expires():
    tr, frame, Dash = _turning_tracker(exit_side_frames=10)
    tr.find_dashes = lambda img: []
    for _ in range(12):
        tr.update(frame)
    edge = [Dash(-0.06, 0.08 + 0.045 * i, 0.0, 1.0, 0.03, 0.006) for i in range(3)]
    tr.find_dashes = lambda img: list(edge)
    assert tr.update(frame).path is not None


def test_one_dash_is_a_path_only_when_tracked_and_allowed():
    for allowed in (0, 1):
        tr, frame, Dash = _turning_tracker(min_chain_tracked=allowed)
        tr.find_dashes = lambda img: [Dash(0.03, 0.08, 0.7, 0.7, 0.03, 0.006)]
        assert (tr.update(frame).path is not None) is bool(allowed)


def test_a_border_between_two_surfaces_is_not_a_dash():
    """The mat's edge against the floor looks like a dark mark; its two sides differ in colour."""
    from racelab.perception.dash_tracker import Dash
    pink, grey = (170, 110, 230), (130, 135, 130)
    H, W = 360, 640
    mark = Dash(0.0, 0.10, 0.0, 1.0, 0.03, 0.006)
    u, _ = CAM.ground_to_image(np.array([0.0]), np.array([0.10]), W, H)
    mat = np.full((H, W, 3), pink, np.uint8)
    border = mat.copy()
    border[:, : int(u[0])] = grey
    tr = DashTracker(CAM, DashParams(side_colour_max=15.0))
    assert tr._same_sides(mat, [mark]) == [mark]
    assert tr._same_sides(border, [mark]) == []


def test_look_ahead_stays_on_when_the_path_curls_back_in_a_u_turn():
    """Run 20261223_183656, 6.57 s: the far leg of the U passes 6 cm ahead again, 17 cm to the side."""
    from racelab.controllers.base import ControllerParams
    from racelab.controllers.classical import PurePursuitController
    a = np.linspace(0.0, math.pi, 40)
    x = 0.08 - 0.08 * np.cos(a)                       # half circle to the right, starting ahead
    z = 0.055 + 0.055 * np.sin(a)
    for px, pz in ((x, z), (np.r_[0.0, x], np.r_[0.03, z])):
        c = PurePursuitController(ControllerParams(turn_lookahead_m=0.2, turn_look_along_path=True))
        c.step(px, pz, 1.0, 0.0, frame_age_s=0.0, turn_hint=(1, 0.16, "chain"))
        assert c._turn_look == pytest.approx(0.2)


@pytest.mark.parametrize("side", [1, -1])
def test_the_turn_side_is_kept_when_a_line_across_the_view_disappears(side):
    """Run 20261223_184709, 3.7 s: the dashes ran sideways, left the view, and the steering let go."""
    from racelab.controllers.base import ControllerParams
    from racelab.controllers.classical import PurePursuitController
    c = PurePursuitController(ControllerParams(path_bend_deg=30.0, turn_lookahead_m=0.2))
    x = side * np.linspace(0.01, 0.14, 20)
    z = 0.05 + 0.002 * np.sin(np.linspace(0, 9, 20))          # flat: x(z) has no useful fit
    t = 0.0
    for _ in range(8):
        c.step(x, z, 0.6, t, frame_age_s=0.0)
        t += 0.04
    none = np.zeros(0)
    for _ in range(12):
        o = c.step(none, none, 0.0, t, frame_age_s=0.0)
        t += 0.04
    assert o.status == "corner"
    assert o.command.steering == pytest.approx(side, abs=0.05)


def test_a_straight_path_is_not_a_turn():
    from racelab.controllers.base import ControllerParams
    from racelab.controllers.classical import PurePursuitController
    c = PurePursuitController(ControllerParams(path_bend_deg=30.0))
    z = np.linspace(0.03, 0.3, 30)
    assert c._path_bend(0.05 * z, z) == 0


def _model(left, right):
    from racelab.controllers.base import NominalModel
    return NominalModel(steer_full_left_deg=left, steer_full_right_deg=right)


@pytest.mark.parametrize("left,right,weak", [(18.0, 38.0, -1), (38.0, 18.0, 1), (25.0, 25.0, 0), (24.0, 26.0, 0)])
def test_the_weak_side_comes_from_the_vehicle_model(left, right, weak):
    from racelab.controllers.base import ControllerParams
    from racelab.controllers.classical import PurePursuitController
    assert PurePursuitController(ControllerParams(model=_model(left, right)))._weak_side() == weak


@pytest.mark.parametrize("side,earlier", [(-1, True), (1, False)])
def test_turns_to_the_weak_side_start_earlier(side, earlier):
    """Run 20261223_184954, 10 s: the left bend (wide radius) was started as late as a right one."""
    from racelab.controllers.base import ControllerParams
    from racelab.controllers.classical import PurePursuitController
    z = np.r_[np.linspace(0.03, 0.2, 18), np.full(12, 0.2)]          # straight, then a square bend
    x = side * np.r_[np.zeros(18), np.linspace(0.01, 0.15, 12)]
    out = []
    for weak in (0.0, 0.32):
        c = PurePursuitController(ControllerParams(model=_model(18.0, 38.0), path_bend_deg=30.0,
                                                   turn_lookahead_m=0.2, weak_turn_lookahead_m=weak))
        for i in range(10):
            o = c.step(x, z, 1.0, 0.04 * i, frame_age_s=0.0)
        out.append(side * o.command.steering)
    assert (out[1] > out[0] + 0.1) == earlier


def test_refound_line_must_lie_on_the_remembered_path():
    """Run 20261224_153155, 19.0 s: between two roads the line was read from its far end."""
    img = _view([(0.02, 0.10, 0), (0.02, 0.15, 0), (0.02, 0.20, 0)])
    beside = np.array([[-0.10, z] for z in np.linspace(0.0, 0.25, 30)])
    for shift, found in ((0.12, True), (0.0, False)):
        t = DashTracker(CAM, DashParams(**NEW, memory_tol_m=0.03))
        t.memory = (beside + [shift, 0.0], 0.05)
        assert (t.update(img).path is not None) == found
    t = DashTracker(CAM, DashParams(**NEW))                       # off by default
    t.memory = (beside, 0.05)
    assert t.update(img).path is not None


# ---- white mat on a grey floor (recordings of 2026-12-21) ----
@pytest.mark.parametrize("light,kept", [(0.0, True), (0.68, False)])
def test_marks_beside_dark_ground_are_no_dashes_on_a_white_mat(light, kept):
    img = np.full((720, 1280, 3), 175, np.uint8)
    img[:, :600] = 95                                                # grey floor on the left, same colour (none)
    t = DashTracker(CAM, DashParams(side_light_min=light))
    t._light = 175.0
    on_floor, border, on_mat = (Dash(x, 0.14, 0.0, 1.0, 0.03, 0.006) for x in (-0.06, -0.008, 0.06))
    out = t._same_sides(img, [on_floor, border, on_mat])
    assert any(d is on_mat for d in out)
    assert any(d is on_floor for d in out) == kept and any(d is border for d in out) == kept


def test_the_chain_is_completed_towards_the_car():
    line = [Dash(0.0, z, 0.0, 1.0, 0.03, 0.006) for z in (0.06, 0.12, 0.18, 0.24)]
    beside = Dash(0.09, 0.06, 0.0, 1.0, 0.03, 0.006)                 # does not lead into the chain
    t = DashTracker(CAM, DashParams(back_fill=True))
    out = t._back_fill(line + [beside], line[2:])
    assert [d.z for d in out] == [0.06, 0.12, 0.18, 0.24] and all(d.x == 0.0 for d in out)


def test_pencil_lines_beside_the_dashes_are_ignored_when_asked():
    img = np.full((H, W, 3), 175, np.uint8)
    dark = _view([(0.0, 0.08, 0), (0.0, 0.14, 0), (0.0, 0.20, 0)])
    img[dark[..., 2] < 100] = 30
    faint = _view([(-0.02, 0.10, 0), (-0.02, 0.16, 0)])
    img[faint[..., 2] < 100] = 130                                   # as wide as a dash, but faint
    thin = _view([(0.02, 0.10, 0)], width=0.0015)
    img[thin[..., 2] < 100] = 30                                     # dark, but thin
    xs = lambda **k: {round(d.x, 2) for d in DashTracker(CAM, DashParams(**k)).find_dashes(img)}  # noqa: E731
    assert xs() >= {0.0, -0.02, 0.02}
    assert xs(min_contrast=70.0, link_contrast=28.0, min_width_m=0.003) == {0.0}
