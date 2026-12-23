"""Lane memory (D-055, opt-in): labels lines by the remembered centre and keeps the centre from one edge."""

import numpy as np

from racelab.controllers.lane_memory import LaneMemory

CELL, X0, Z0, NZ, NX = 0.005, -0.3, 0.04, 60, 120
W = 0.12


def _grid(*line_xs):
    dark = np.zeros((NZ, NX), bool)
    for x in line_xs:
        j = int(round((x - X0) / CELL))
        dark[:, j:j + 2] = True                      # a long, 2-cell-wide line along z
    valid = np.ones_like(dark)
    return (valid, valid, X0, Z0, CELL, dark)


def _init(mem):
    z = np.linspace(0.05, 0.30, 26)
    mem.update(None, W, np.zeros_like(z), z, 1.0, 0.0)


def test_left_edge_alone_gives_centre():
    mem = LaneMemory()
    _init(mem)
    obs = mem.update(_grid(-0.07), W, np.zeros(0), np.zeros(0), 0.0, 0.0)  # edge 1 cm further left
    assert obs is not None and obs.labels.get("left", 0) > 0
    assert abs(float(np.median(obs.x)) - (-0.01)) < 0.004


def test_far_line_is_ignored():
    mem = LaneMemory()
    _init(mem)
    obs = mem.update(_grid(-0.06, 0.20), W, np.zeros(0), np.zeros(0), 0.0, 0.0)  # 0.20: another leg
    assert obs is not None and set(obs.labels) == {"left"}
    assert abs(float(np.median(obs.x))) < 0.004


def test_implausible_jump_is_rejected():
    mem = LaneMemory()
    _init(mem)
    # a single long line at +0.11 would be the right edge 5 cm off: larger than the gate, rejected
    assert mem.update(_grid(0.11), W, np.zeros(0), np.zeros(0), 0.0, 0.0) is None
    assert abs(float(np.median(mem.path[0]))) < 0.004  # memory kept
