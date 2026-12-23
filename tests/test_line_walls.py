"""KI-50 opt-in line walls: long enclosed line pieces are not filled, dashes are."""

import numpy as np

from racelab.perception.classical import _fill_enclosed


def _grid():
    mask = np.ones((60, 60), np.uint8)
    valid = np.ones_like(mask, bool)
    return mask, valid


def test_default_fill_erases_every_enclosed_piece():
    mask, valid = _grid()
    mask[10:50, 30] = 0          # 40-cell line piece, road colour on both sides
    mask[20:25, 10] = 0          # 5-cell dash
    out = _fill_enclosed(mask, valid)
    assert out.min() == 1


def test_max_len_keeps_long_line_and_fills_dash():
    mask, valid = _grid()
    mask[10:50, 30] = 0
    mask[20:25, 10] = 0
    out = _fill_enclosed(mask, valid, max_len=10, near_rows=60)
    assert (out[10:50, 30] == 0).all()
    assert (out[20:25, 10] == 1).all()


def test_long_piece_starting_beyond_near_rows_is_filled():
    mask, valid = _grid()
    mask[40:58, 30] = 0          # starts at row 40, beyond near_rows=30 (smeared far range)
    out = _fill_enclosed(mask, valid, max_len=10, near_rows=30)
    assert (out[40:58, 30] == 1).all()
