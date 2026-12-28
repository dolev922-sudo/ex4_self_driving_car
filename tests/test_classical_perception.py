"""Known-answer tests for the colour-agnostic detector on synthetic frames (NFR-08)."""

import numpy as np
import pytest

from racelab.perception.camera import CameraModel
from racelab.perception.classical import ClassicalLaneDetector, DetectorParams, robust_quadratic_fit
from synth import render

CAM = CameraModel(0.032, 120.0, 0.555, model="equidistant")   # measured lens height (recovery R1)
W = 0.14                                                         # measured road width

COLOURS = {   # (road, ground, line, centre line) — RGB
    "dark_road_white_lines": ((60, 60, 60), (40, 140, 40), (255, 255, 255), (255, 255, 255)),
    "blue_road_white_lines": ((40, 60, 160), (200, 190, 150), (255, 255, 255), (255, 255, 255)),
    "pink_road_black_lines": ((230, 120, 180), (30, 30, 30), (0, 0, 0), (0, 0, 0)),
    "gray_road_yellow_lines": ((128, 128, 128), (90, 60, 30), (250, 220, 0), (250, 220, 0)),
    "light_road_dark_ground": ((220, 220, 210), (20, 20, 40), (90, 90, 90), (90, 90, 90)),
}


def centre_at(est, z):
    xz = est.center_xz
    assert len(xz) > 0, "no centreline"
    return float(np.interp(z, xz[:, 1], xz[:, 0]))


def run(frames, params=None):
    det = ClassicalLaneDetector(CAM, params or DetectorParams(work_width=640))
    est = None
    for f in frames:
        est = det.detect(f)
    return est, det


@pytest.mark.parametrize("name", list(COLOURS))
@pytest.mark.parametrize("offset", [-0.026, 0.0, 0.033])
def test_centre_offset_recovered_for_any_colours(name, offset):
    road, ground, line, cl = COLOURS[name]
    frames = [render(CAM, offset_m=offset, road=road, ground=ground, line=line, center_line=cl, seed=i)
              for i in range(5)]
    est, det = run(frames)
    assert est.valid, f"conf={est.confidence}"
    assert abs(centre_at(est, 0.16) - offset) < 0.013
    assert abs(det._width - W) < 0.02             # road width learned from both edges


def test_heading_recovered():
    yaw = np.radians(10)  # road turns right relative to the car
    frames = [render(CAM, heading_rad=yaw, seed=i) for i in range(5)]
    est, _ = run(frames)
    x1, x2 = centre_at(est, 0.10), centre_at(est, 0.23)
    assert abs(np.arctan2(x2 - x1, 0.13) - yaw) < np.radians(4)


def test_dashed_centreline_does_not_split_the_road():
    """D-010: whole road width is the lane; the dashed centre line lies inside it."""
    frames = [render(CAM, offset_m=0.0, dash_len=0.013, dash_gap=0.013, seed=i) for i in range(4)]
    est, det = run(frames)
    assert abs(det._width - W) < 0.02


def test_no_road_gives_low_confidence():
    rng = np.random.default_rng(0)
    frames = [rng.integers(0, 255, (360, 640, 3), dtype=np.uint8) for _ in range(5)]
    est, _ = run(frames)
    assert not est.valid


def test_robust_fit_rejects_outliers():
    z = np.linspace(0.05, 0.5, 60)
    x = 0.02 + 0.1 * z
    x[50:] += 0.15  # far points jump onto another road
    fn, z_far = robust_quadratic_fit(np.stack([x, z], 1), np.ones_like(z), 0.5, 0.02)
    assert abs(fn(np.array([0.3]))[0] - (0.02 + 0.03)) < 0.005
    assert z_far < z[50]


def test_seed_component_drops_same_colour_area_behind_a_solid_line():
    """KI-41: white margin beyond a black edge line is not road (lines are walls)."""
    from racelab.perception.classical import _seed_component
    m = np.zeros((40, 60), np.uint8)
    m[:, 20:35] = 1          # the car's road
    m[:, 37:60] = 1          # same colour outside a 2-cell solid line
    for z in range(0, 40, 8):
        m[z:z + 4, 27] = 0   # dashed centre line: its gaps keep the road in one piece
    out = _seed_component(m, 0, 5, 24, 31)
    assert out[:, 20:35].sum() == m[:, 20:35].sum()
    assert out[:, 37:].sum() == 0


def test_seed_component_keeps_mask_when_seed_patch_is_empty():
    from racelab.perception.classical import _seed_component
    m = np.zeros((20, 20), np.uint8)
    m[:, 12:] = 1
    m[:, :8] = 1
    assert np.array_equal(_seed_component(m, 0, 4, 9, 11), m)


def test_line_in_seed_patch_does_not_widen_the_colour_model():
    """Real run 2026-12-21: a dark line entering the seed patch blew the L variance up."""
    det = ClassicalLaneDetector(CAM, DetectorParams(seed_inlier_update=True))
    rng = np.random.default_rng(0)
    road = np.column_stack([rng.normal(188, 3, 400), rng.normal(127, 1, 400), rng.normal(129, 1, 400)])
    assert det._update_model(road)
    var0 = det._cov[0, 0]
    line = np.column_stack([rng.normal(40, 5, 200), rng.normal(127, 1, 200), rng.normal(129, 1, 200)])
    for _ in range(10):
        det._update_model(np.vstack([road, line]))
    assert det._cov[0, 0] < 2 * var0


@pytest.mark.parametrize("road_w", [0.10, 0.14, 0.22])   # SI; 0.065 was in the old camera scale
def test_auto_width_learns_any_road_width(road_w):
    """Unknown road: the width is measured at start, with no prior (pink road, black lines)."""
    road, ground, line, cl = COLOURS["pink_road_black_lines"]
    frames = [render(CAM, road_w=road_w, road=road, ground=ground, line=line, center_line=cl, seed=i)
              for i in range(25)]
    est, det = run(frames, DetectorParams(work_width=640, auto_width=True, auto_width_frames=20))
    cal = det.width_calibration
    assert cal is not None and cal["ok"], cal
    inner = road_w - 2 * 0.008                 # measured between the edge lines (render edge_w)
    assert abs(cal["width_m"] - inner) < 0.15 * inner
    assert det._range == pytest.approx((0.7 * cal["width_m"], 1.5 * cal["width_m"]))


def test_auto_width_falls_back_when_inconsistent():
    det = ClassicalLaneDetector(CAM, DetectorParams(auto_width=True, auto_width_frames=10))
    for k in range(10):
        det._calibrate_width(0.05 if k % 2 else 0.20)
    assert det.width_calibration["ok"] is False
    assert det._width == DetectorParams().road_width_init_m
    assert det._range == DetectorParams().road_width_range_m


def test_auto_width_restarts_on_reset():
    det = ClassicalLaneDetector(CAM, DetectorParams(auto_width=True, auto_width_frames=3))
    for _ in range(3):
        det._calibrate_width(0.07)
    assert det.width_calibration["ok"] and det._width == pytest.approx(0.07)
    det.reset()
    assert det.width_calibration is None and det._width is None


def _band_mask(det, w, open_from=None, side=1):
    nz, nx = det.zs.size, det.xs.size
    m = np.zeros((nz, nx), np.uint8)
    road = np.abs(det.xs) <= w / 2
    m[:, road] = 1
    if open_from is not None:
        far = det.zs >= open_from
        ext = (det.xs > 0) if side > 0 else (det.xs < 0)
        m[np.ix_(far, ext)] = 1               # the edge line ends: the road opens to one side
    return m, np.ones((nz, nx), bool)


@pytest.mark.parametrize("side", [1, -1])
def test_turn_hint_when_the_road_opens_to_one_side(side):
    # narrow road (office / pink mats): with a 0.14 m road the +-0.26 m view cannot show an
    # opening of open_k = 1.5 widths, so the cue does not fire there (D-040)
    det = ClassicalLaneDetector(CAM, DetectorParams(work_width=640, road_width_init_m=0.065,
                                                   road_width_range_m=(0.045, 0.1)))
    m, valid = _band_mask(det, 0.065, open_from=0.2, side=side)
    det._scan(m, valid)
    assert det._turn_hint is not None and det._turn_hint[0] == side
    assert abs(det._turn_hint[1] - 0.2) < 0.02


def test_no_turn_hint_on_a_plain_or_slightly_wider_road():
    det = ClassicalLaneDetector(CAM, DetectorParams(work_width=640, road_width_init_m=0.065,
                                                   road_width_range_m=(0.045, 0.1)))
    det._scan(*_band_mask(det, 0.065))
    assert det._turn_hint is None
    det._scan(*_band_mask(det, 0.11))         # ordinary widening (oblique row in a curve)
    assert det._turn_hint is None
