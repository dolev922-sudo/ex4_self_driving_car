"""Simulator ground truth — PRIVILEGED.

Only evaluators, label generators and reward functions may import this module.
Controllers and perception must not (enforced by tests/test_no_privileged_access.py).
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class GroundTruth:
    t: float
    x: float
    y: float
    yaw: float
    v: float
    delta: float
    s: float                 # arc length along the centreline
    lateral: float           # signed offset of the rear axle from the centreline (+ right)
    heading_error: float     # vehicle yaw - track heading (rad)
    on_road: bool            # all footprint corners inside the road edges
    max_corner_offset: float  # largest |offset| of a footprint corner (m)
