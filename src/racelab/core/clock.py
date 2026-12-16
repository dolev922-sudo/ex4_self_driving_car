"""Single host clock for all timestamps (monotonic, seconds)."""

from __future__ import annotations

import time


def now() -> float:
    """Monotonic host time in seconds (high resolution, never goes backwards)."""
    return time.perf_counter()
