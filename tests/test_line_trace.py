"""Mid-range line tracing in the image (D-044) on synthetic camera frames."""
import cv2
import numpy as np
import pytest

from racelab.perception.camera import CameraModel
from racelab.perception.line_trace import TraceParams, trace_mid_range, walk_line

W, H = 1280, 720
K = 0.032 / 0.0209               # geometry drawn in SI for the measured camera height (R1)
WIDTH = 0.07 * K
PINK = (150, 110, 220)          # BGR


@pytest.fixture(scope="module")
def cam():
    return CameraModel.load("configs/camera/xk6401_provisional.json")


def road_centre(turn: int, z_bend: float = 0.13 * K, radius: float = 0.12 * K, n: int = 400):
    """Centre line: straight to z_bend, then an arc of `radius` to the right (+1) / left (-1)."""
    s = np.linspace(0, 0.6 * K, n)
    x, z = np.zeros(n), s.copy()
    if turn:
        a = np.clip((s - z_bend) / radius, 0, np.pi / 2)
        beyond = s > z_bend
        x[beyond] = turn * radius * (1 - np.cos(a[beyond]))
        z[beyond] = z_bend + radius * np.sin(a[beyond])
        past = s > z_bend + radius * np.pi / 2
        x[past] += turn * (s[past] - z_bend - radius * np.pi / 2)
        z[past] = z_bend + radius
    return np.stack([x, z], 1)


def offset(c, d):
    t = np.gradient(c, axis=0)
    t /= np.linalg.norm(t, axis=1, keepdims=True)
    return c + np.stack([t[:, 1], -t[:, 0]], 1) * d      # +d = to the right


def draw(cam, img, xz, thick=4, dashed=False):
    u, v = cam.ground_to_image(xz[:, 0], xz[:, 1], W, H)
    ok = np.isfinite(u) & np.isfinite(v)
    pts = np.stack([u[ok], v[ok]], 1)
    if dashed:
        s = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(xz[ok], axis=0).T))])
        on = (s % (0.04 * K)) < 0.02 * K
        for i in range(len(pts) - 1):
            if on[i]:
                cv2.line(img, tuple(np.int32(pts[i])), tuple(np.int32(pts[i + 1])), (20, 20, 20), thick)
    else:
        cv2.polylines(img, [np.int32(pts).reshape(-1, 1, 2)], False, (20, 20, 20), thick)


def frame(cam, turn, with_dash=True):
    img = np.full((H, W, 3), PINK, np.uint8)
    img[: int(cam.horizon_row(H, W))] = (120, 120, 120)
    c = road_centre(turn)
    draw(cam, img, offset(c, -WIDTH / 2 - 0.004 * K))
    draw(cam, img, offset(c, WIDTH / 2 + 0.004 * K))
    if with_dash:
        draw(cam, img, c, dashed=True)
    return img, c


def call(cam, img, c, **kw):
    lab = cv2.cvtColor(np.full((1, 1, 3), PINK, np.uint8), cv2.COLOR_BGR2LAB)[0, 0]
    zs = np.linspace(0.06 * K, 0.10 * K, 9)
    lefts = [(-WIDTH / 2, z) for z in zs]
    rights = [(WIDTH / 2, z) for z in zs]
    why = {}
    r = trace_mid_range(img, cam, float(lab[0]), 3.0, kw.pop("lefts", lefts), kw.pop("rights", rights),
                        np.array([0.0, 0.10 * K]), np.array([0.0, 1.0]), WIDTH, TraceParams(**kw), why)
    return r, why


@pytest.mark.parametrize("turn", [1, -1])
def test_curve_at_medium_range_gives_turn_and_bent_path(cam, turn):
    img, c = frame(cam, turn)
    r, why = call(cam, img, c)
    assert r is not None, why
    assert r.turn is not None and r.turn[0] == turn, (r.turn, why)
    assert 0.10 * K < r.turn[1] < 0.30 * K
    # the path bends the right way and follows the true centre line
    assert np.sign(r.path[-1, 0]) == turn
    d = np.min(np.hypot(*(r.path[:, None, :] - c[None, :, :]).transpose(2, 0, 1)), axis=1)
    assert np.median(d) < 0.25 * WIDTH, (np.median(d), why)
    assert "+" in r.used                     # more than one line agreed


def test_straight_road_gives_no_turn(cam):
    img, c = frame(cam, 0)
    r, why = call(cam, img, c)
    assert r is not None, why
    assert r.turn is None
    assert np.abs(r.path[:, 0]).max() < 0.2 * WIDTH


def test_edges_alone_still_trace_the_curve(cam):
    img, c = frame(cam, 1, with_dash=False)
    r, why = call(cam, img, c)
    assert r is not None and r.turn is not None and r.turn[0] == 1, why
    assert "dash" not in r.used


def test_no_lines_no_trace(cam):
    img = np.full((H, W, 3), PINK, np.uint8)
    r, why = call(cam, img, None)
    assert r is None and why["all"] == "no line"


def test_boundary_from_the_wrong_place_is_rejected(cam):
    # seed points far from any line: no line may be invented next to them
    img, c = frame(cam, 1, with_dash=False)
    zs = np.linspace(0.06 * K, 0.10 * K, 9)
    r, why = call(cam, img, c, lefts=[(-0.2 * K, z) for z in zs], rights=[(0.2 * K, z) for z in zs])
    assert r is None or "left" not in r.used and "right" not in r.used, why


def test_walk_line_stops_at_a_junction():
    dark = np.zeros((200, 200), np.uint8)
    dark[20:190, 98:102] = 1                 # a thin vertical line ...
    dark[60:70, 20:180] = 1                  # ... crossed by a wide band
    p = TraceParams(step_px=3.0, search_px=(8, 8))
    pts = walk_line(dark, (100, 185), (0, -1), v_horizon=0.0, v_stop=10.0, p=p)
    assert pts[-1][1] > 60                   # did not run through the band
    assert len(pts) > 10
