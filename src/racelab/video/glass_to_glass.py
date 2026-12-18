"""Glass-to-glass latency measurement logic (no stopwatch; ARCHITECTURE §5).

The laptop screen toggles a large patch between black and white and records the host
time of every toggle. The car camera looks at the screen; for every received frame we
measure the mean brightness of a region of interest, detect transitions with
hysteresis, and pair each detected transition with the most recent screen toggle of
the same polarity. latency = t_frame_received - t_toggle.

Includes monitor refresh + camera exposure + encode + Wi-Fi + decode. The monitor's
scan-out (~1 refresh period) is a known positive bias and is reported, not hidden.
"""

from __future__ import annotations

import statistics
from dataclasses import dataclass, field

import numpy as np


def roi_brightness(image: np.ndarray, roi: tuple[int, int, int, int] | None = None) -> float:
    """Mean grey level in ``roi`` = (x, y, w, h); whole image if None."""
    if roi is not None:
        x, y, w, h = roi
        image = image[y:y + h, x:x + w]
    if image.ndim == 3:
        return float(image.mean())
    return float(np.asarray(image, dtype=np.float32).mean())


@dataclass
class LatencyMatcher:
    """Pairs screen toggles with detected brightness transitions."""

    max_latency_s: float = 3.0
    hysteresis: float = 0.25          # fraction of (hi - lo) band
    calibrate_frames: int = 20        # learn lo/hi from the first frames
    toggles: list[tuple[float, bool]] = field(default_factory=list)  # (t, is_white)
    samples: list[float] = field(default_factory=list)
    _cal: list[float] = field(default_factory=list)
    _lo: float | None = None
    _hi: float | None = None
    _state: bool | None = None        # current detected polarity (True = white)
    unmatched: int = 0
    _last_matched_t: float = float("-inf")  # each toggle may be matched at most once

    def on_toggle(self, t: float, is_white: bool) -> None:
        self.toggles.append((t, is_white))
        if len(self.toggles) > 10_000:
            del self.toggles[:5000]

    def on_frame(self, t_receive: float, brightness: float) -> float | None:
        """Feed one frame; returns a latency sample if a transition was detected."""
        if self._lo is None:
            self._cal.append(brightness)
            if len(self._cal) >= self.calibrate_frames:
                lo, hi = min(self._cal), max(self._cal)
                if hi - lo < 20:  # not seeing the pattern yet: keep calibrating
                    self._cal = self._cal[-self.calibrate_frames:]
                    return None
                self._lo, self._hi = lo, hi
                self._state = brightness > (lo + hi) / 2
            return None
        band = self._hi - self._lo
        up = self._lo + band * (0.5 + self.hysteresis)
        down = self._lo + band * (0.5 - self.hysteresis)
        new_state = self._state
        if not self._state and brightness >= up:
            new_state = True
        elif self._state and brightness <= down:
            new_state = False
        if new_state == self._state:
            return None
        self._state = new_state
        # Most recent toggle with matching polarity that happened before this frame and
        # has not been matched yet. A transition with no fresh toggle (e.g. the camera's
        # auto-exposure drifting a steady patch across the threshold) is spurious: pairing
        # it with an older toggle would report latency + one toggle period (~3 s).
        for t_tog, white in reversed(self.toggles):
            if t_tog <= self._last_matched_t:
                break
            if t_tog <= t_receive and white == new_state:
                lat = t_receive - t_tog
                if lat <= self.max_latency_s:
                    self._last_matched_t = t_tog
                    self.samples.append(lat)
                    return lat
                break
        self.unmatched += 1
        return None

    def summary(self) -> dict:
        s = sorted(self.samples)
        if not s:
            return {"n": 0, "unmatched": self.unmatched}
        return {
            "n": len(s),
            "unmatched": self.unmatched,
            "median_ms": 1000 * statistics.median(s),
            "p95_ms": 1000 * s[min(len(s) - 1, int(round(0.95 * (len(s) - 1))))],
            "min_ms": 1000 * s[0],
            "max_ms": 1000 * s[-1],
        }
