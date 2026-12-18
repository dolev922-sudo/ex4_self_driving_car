"""Lap counting and race validity (evaluator side; uses ground truth).

A lap counts when the cumulative forward progress along the centreline passes another
full track length. Progress is accumulated from wrapped arc-length differences, so
cutting across the infield (a jump in s), driving backwards, or leaving the road is
detected instead of being counted.
"""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class RaceEvent:
    t: float
    kind: str        # lap | departure | shortcut | wrong_way
    detail: str = ""


@dataclass
class LapCounter:
    track_length: float
    max_step: float = 0.10           # m of progress per update; more = shortcut/teleport
    wrong_way_tol: float = 0.15      # m driven backwards before flagging
    progress: float = 0.0
    best_progress: float = 0.0
    laps: int = 0
    lap_times: list[float] = field(default_factory=list)
    events: list[RaceEvent] = field(default_factory=list)
    valid: bool = True
    _s_prev: float | None = None
    _t_lap_start: float = 0.0
    _off_road: bool = False

    def reset(self, s0: float, t0: float = 0.0) -> None:
        self.progress = self.best_progress = 0.0
        self.laps = 0
        self.lap_times.clear()
        self.events.clear()
        self.valid = True
        self._s_prev = s0
        self._t_lap_start = t0
        self._off_road = False

    def update(self, t: float, s: float, on_road: bool) -> None:
        L = self.track_length
        if self._s_prev is None:
            self.reset(s, t)
            return
        ds = s - self._s_prev
        if ds > L / 2:
            ds -= L
        elif ds < -L / 2:
            ds += L
        self._s_prev = s
        if abs(ds) > self.max_step:
            self.valid = False
            self.events.append(RaceEvent(t, "shortcut", f"jump {ds:+.3f} m"))
            return
        self.progress += ds
        if self.progress < self.best_progress - self.wrong_way_tol:
            if not any(e.kind == "wrong_way" for e in self.events[-1:]):
                self.events.append(RaceEvent(t, "wrong_way", f"{self.progress - self.best_progress:+.2f} m"))
            self.valid = False
        self.best_progress = max(self.best_progress, self.progress)
        if not on_road and not self._off_road:
            self.valid = False
            self.events.append(RaceEvent(t, "departure"))
        self._off_road = not on_road
        while self.progress >= (self.laps + 1) * L:
            self.laps += 1
            self.lap_times.append(t - self._t_lap_start)
            self._t_lap_start = t
            self.events.append(RaceEvent(t, "lap", f"{self.lap_times[-1]:.2f} s"))

    @property
    def departures(self) -> int:
        return sum(1 for e in self.events if e.kind == "departure")
