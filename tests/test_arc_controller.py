"""Opt-in arc-selection controller (PROPOSED, D-054): behaviour on synthetic BEV road grids."""

import numpy as np

from racelab.controllers.arc import ArcController, ArcGains
from racelab.controllers.base import ControllerParams
from racelab.perception.classical import DetectorParams

DP = DetectorParams()


def grid(road):
    """road(x, z) -> bool over the detector's BEV grid; everything visible."""
    cell = DP.cell_m
    xs = np.arange(-DP.x_half_m, DP.x_half_m + 1e-9, cell)
    zs = np.arange(DP.z_min_m, DP.z_max_m + 1e-9, cell)
    X, Z = np.meshgrid(xs, zs)
    mask = road(X, Z).astype(np.uint8)
    return mask, np.ones_like(mask, bool), float(xs[0]), float(zs[0]), cell


def ctrl():
    c = ArcController(ControllerParams(compensate_latency=False), ArcGains())
    c.reset()
    return c


def step(c, g, t=0.0):
    return c.step(np.array([0.0, 0.0]), np.array([0.1, 0.2]), 1.0, t, frame_age_s=0.0, road_grid=g)


def test_straight_road_goes_straight():
    g = grid(lambda X, Z: np.abs(X) < 0.06)
    out = step(ctrl(), g)
    assert out.status == "ok" and abs(out.command.steering) <= 0.2


def test_road_bending_right_steers_right():
    # circle of radius 0.25 m to the right of the car, road 0.12 m wide
    r = np.hypot
    g = grid(lambda X, Z: np.abs(r(X - 0.25, Z + 0.04) - 0.25) < 0.06)
    out = step(ctrl(), g)
    assert out.command.steering > 0.2


def test_no_free_arc_while_turning_continues_then_latches_lost():
    c = ctrl()
    c._last = type(c._last)(0.8, 0.5)
    blocked = grid(lambda X, Z: np.zeros_like(X, bool))
    outs = [step(c, blocked, t=0.05 * k) for k in range(400)]
    assert outs[0].status in ("hold", "turn")
    assert any(o.status == "turn" for o in outs)
    assert outs[-1].status == "lost" and outs[-1].command.throttle == 0.0
    # latched: a good road afterwards does not resume without reset
    good = grid(lambda X, Z: np.abs(X) < 0.06)
    assert step(c, good, t=30.0).status == "lost"
