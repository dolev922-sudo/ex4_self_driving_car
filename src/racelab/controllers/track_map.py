"""Learn a closed track while driving it (Smart Turbo, D-078).

Input is only what the car measures itself: distance and heading from the floor motion, and how far the centre line is
to its side. Two laps give a map of the bends along the lap; after that the place is found from the bends of the last
``match_m``. The map gives
- ``bold``: 0 = plan as Turbo ... 1 = fully bold; up after every clean lap, back to 0 when the car nearly left the road;
- a speed factor per place: up after a clean pass, down where the car ran wide or weaved;
- a small steering correction per bend where the car is off to the same side again and again.
The camera stays in charge of the steering. If the bends do not fit the map, nothing of it is used until the place is
found again. The map is thrown away at every start.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

CELL = 0.01                      # m


@dataclass
class TrackMapParams:
    lap_min_m: float = 1.2
    lap_max_m: float = 8.0
    lap_corr: float = 0.75       # bends of two laps must agree this well
    lap_turn_tol_deg: float = 60.0   # a closed lap turns by a multiple of 360 deg (measured 352-396)
    match_m: float = 0.80        # the place is found from the bends of this stretch
    match_corr: float = 0.60     # worse for ``lost_m``: the map does not fit
    find_corr: float = 0.85      # to find the place again anywhere on the lap
    lost_m: float = 0.20
    search_m: float = 0.10       # the place may be corrected by this much at once
    gain_max: float = 1.6
    gain_min: float = 0.6
    up: float = 0.06             # factor added after a clean pass
    down: float = 0.10           # ... taken off after a wide pass
    clean_m: float = 0.018       # line at most this far to the inside of the bend: clean
    wide_m: float = 0.022        # further than this: the car ran wide
    inside_m: float = 0.032      # line this far to the outside: the car cuts the bend (Turbo's arc runs up to ~15 mm inside)
    straight_free_m: float = 0.010    # on a straight the offset to either side counts, less this much (weaving)
    cause_m: float = 0.25        # a wide place is caused by the speed over this stretch before it
    serious_m: float = 0.060     # this far outside in a bend, or the line lost there for ``serious_lost_m``:
    serious_lost_m: float = 0.06      # nearly off the road -> no bolder than Turbo until a whole lap was clean again
    give_up: int = 2             # after this many such events: never faster than Turbo again in this drive
    bold_step: float = 0.5       # bolder by this much after every lap without such an event (0 = Turbo, 1 = full)
    steer_k: float = 40.0        # curvature (1/m) learnt per metre of sideways error, each pass
    steer_keep: float = 1.0      # part of the learnt steering kept from lap to lap (< 1: fades when not needed)
    steer_max: float = 4.0       # at most this much
    steer_lag_m: float = 0.12    # steering here moves the car sideways this much further on
    steer_dead_out_m: float = 0.008   # smaller errors to the outside teach nothing ...
    steer_dead_in_m: float = 0.025    # ... to the inside: Turbo's arc is meant to run inside
    lost_err_m: float = 0.05     # a lost line counts as this much to the outside


class TrackMap:
    def __init__(self, params: TrackMapParams | None = None) -> None:
        self.p = params or TrackMapParams()
        self.yaw: list[float] = []       # heading at every cm driven (the last KEEP of all lists)
        self.cells = 0                   # cm driven in all
        self._last: tuple[float, float] | None = None
        self._e: list[float] = []        # per cm driven: offset (+ = line on the right), 1 = line lost
        self._lost: list[float] = []
        self._k: list[float] = []        # curvature per cm driven, 3 cm behind the car
        self.length = 0                  # lap length in cells; 0 = not known yet
        self.corr = 0.0
        self.pos = 0.0                   # place of the newest cell on the map
        self.ok = False
        self._bad = 0
        self.bold = 0.0                  # 0 = plan as Turbo, 1 = full bold planning
        self.events = 0                  # near-departures so far
        self._clean = 0                  # cells since the last step or near-departure
        self._blind = 0

    # ------------------------------------------------------------------ input
    def note(self, travel_m: float, turned_rad: float, offset_m: float | None) -> None:
        """One frame. ``offset_m``: centre line to the side of the car (+ = right), None = line not seen."""
        if self._last is None:
            self._last, self._origin = (travel_m, turned_rad), travel_m
            self.yaw.append(turned_rad)
            return
        s0, y0 = self._last
        if travel_m < s0:
            return
        while (self.cells + 1) * CELL <= travel_m - self._origin:
            self.cells += 1
            s1 = self.cells * CELL + self._origin
            f = (s1 - s0) / (travel_m - s0) if travel_m > s0 else 1.0
            self.yaw.append(y0 + min(1.0, max(0.0, f)) * (turned_rad - y0))
            self._e.append(0.0 if offset_m is None else float(offset_m))
            self._lost.append(1.0 if offset_m is None else 0.0)
            self._cell()
        self._last = (travel_m, turned_rad)

    def _cell(self) -> None:
        n = self.cells
        if len(self.yaw) >= 7:
            self._k.append((self.yaw[-1] - self.yaw[-7]) / (6 * CELL))
        keep = 2 * int(self.p.lap_max_m / CELL) + 10
        for a in (self.yaw, self._e, self._lost, self._k):
            if len(a) > keep + 200:
                del a[:-keep]
        if not self.length:
            if n % 5 == 0:
                self._find_lap()
            return
        self.pos = (self.pos + 1.0) % self.length
        if n % 3 == 0:
            self._locate()
        self._learn()

    # ------------------------------------------------------------------ lap
    def _find_lap(self) -> None:
        p, k = self.p, np.asarray(self._k)
        lo, hi = int(p.lap_min_m / CELL), min(int(p.lap_max_m / CELL), len(k) // 2)
        best = (0.0, 0)
        for n in range(lo, hi + 1):
            turn = abs(math.degrees(self.yaw[-1] - self.yaw[-1 - n]))
            m = round(turn / 360.0)
            if m < 1 or abs(turn - 360.0 * m) > p.lap_turn_tol_deg:
                continue
            c = _corr(k[-n:], k[-2 * n:-n])
            if c > best[0]:
                best = (c, n)
        c, n = best
        if c < p.lap_corr or n > hi - 5:                 # still getting better: the second lap is not complete
            return
        self.length, self.corr, self.pos, self.ok = n, c, float(n - 1), True
        self.k = 0.5 * (k[-n:] + k[-2 * n:-n])
        e, lost = (np.asarray(a)[-2 * n:].reshape(2, n) for a in (self._e, self._lost))
        self.gain, self.steer = np.ones(n), np.zeros(n)
        self._wide = [self._outwards(e[1, j], j, lost[1, j]) for j in range(n)]
        self._off = [self._weave(e[1, j], j, self._wide[j], lost[1, j]) for j in range(n)]
        for j in range(n):
            self._judge(j)
        run = int(p.serious_lost_m / CELL)
        near = [j for j in range(n) if p.serious_m < self._wide[j] < 1.0 or min(self._wide[max(0, j - run):j + 1]) >= 1.0]
        self.events = int(bool(near))
        self.bold = 0.0 if near else p.bold_step
        self._clean = 0

    def _outwards(self, e: float, j: int, lost: float) -> float:
        """How far the car is outside the line in the bend at place j (- = inside); a lost line counts as wide."""
        k = float(np.take(self.k, range(j - 3, j + 13), mode="wrap").mean())
        return 0.0 if abs(k) <= 1.5 else 1.0 if lost else e * math.copysign(1.0, k)

    def _weave(self, e: float, j: int, wide: float, lost: float) -> float:
        """What counts against the speed: too far outside in a bend, to either side on a straight."""
        k = float(np.take(self.k, range(j - 3, j + 13), mode="wrap").mean())
        return 1.0 if lost else wide if abs(k) > 1.5 else max(0.0, abs(e) - self.p.straight_free_m)

    # ------------------------------------------------------------------ place
    def _locate(self) -> None:
        p, w = self.p, int(self.p.match_m / CELL)
        q = np.asarray(self._k[-w:])
        if len(q) < w:
            return
        here = int(round(self.pos))
        r = int(p.search_m / CELL)
        shifts = range(-r, r + 1) if self.ok else range(-(self.length // 2), self.length - self.length // 2)
        best, at = -2.0, 0
        for d in shifts:
            c = _corr(q, np.take(self.k, range(here + d - w + 1, here + d + 1), mode="wrap")) - 0.004 * abs(d) * self.ok
            if c > best:
                best, at = c, d
        self.corr = best
        if self.ok:
            self._bad = 0 if best >= p.match_corr else self._bad + 3
            if self._bad * CELL > p.lost_m:
                self.ok = False
                return
            at = max(-2, min(2, at))                     # follow smoothly
        elif best >= p.find_corr:
            self.ok, self._bad = True, 0
        else:
            return
        self.pos = (self.pos + at) % self.length

    # ------------------------------------------------------------------ learning
    def _learn(self) -> None:
        j = int(self.pos) % self.length
        self._wide[j] = self._outwards(self._e[-1], j, self._lost[-1])
        self._off[j] = self._weave(self._e[-1], j, self._wide[j], self._lost[-1])
        self._blind = self._blind + 1 if self._wide[j] >= 1.0 else 0
        if self.p.serious_m < self._wide[j] < 1.0 or self._blind * CELL >= self.p.serious_lost_m:
            if self._clean * CELL > 0.5:             # one event counts once
                self.events += 1
            self.bold, self._clean = 0.0, 0
            if self.events >= self.p.give_up:
                self.gain = np.minimum(self.gain, 1.0)
        else:
            self._clean += 1
            if self._clean % self.length == 0 and self.events < self.p.give_up:
                self.bold = min(1.0, self.bold + self.p.bold_step)
        if not self.ok:
            return
        self.k[j] += 0.2 * (self._k[-1] - self.k[j])
        self._judge((j - int(self.p.cause_m / CELL)) % self.length)

    def _judge(self, j: int) -> None:
        """Place j, once the car is ``cause_m`` past it."""
        p, n = self.p, self.length
        ahead = [self._wide[(j + i) % n] for i in range(int(p.cause_m / CELL))]
        worst = max(self._off[(j + i) % n] for i in range(int(p.cause_m / CELL)))
        inside = min(ahead[: 15])
        if worst > p.wide_m:
            self.gain[j] = max(p.gain_min, self.gain[j] - p.down)
        elif worst < p.clean_m and inside > -p.inside_m:
            self.gain[j] = min(p.gain_max if self.events < p.give_up else 1.0, self.gain[j] + p.up)
        i = int(p.steer_lag_m / CELL)
        e = float(np.mean([min(p.lost_err_m, max(-p.lost_err_m, self._wide[(j + i + a) % n])) for a in range(-2, 3)]))
        e = e - p.steer_dead_out_m if e > p.steer_dead_out_m else e + p.steer_dead_in_m if e < -p.steer_dead_in_m else 0.0
        side = math.copysign(1.0, float(np.take(self.k, range(j + i - 3, j + i + 13), mode="wrap").mean()))
        self.steer[j] = max(-p.steer_max, min(p.steer_max, p.steer_keep * self.steer[j] + p.steer_k * e * side))

    # ------------------------------------------------------------------ output
    def speed_gain(self, ahead_m: float = 0.0) -> float | None:
        """Factor for the place ``ahead_m`` in front of the newest measurement; None = place not known."""
        return self._at(self.gain, ahead_m, 5) if self.ok else None

    def steer_trim(self, ahead_m: float = 0.0) -> float:
        """Curvature (1/m, + = right) to add at this place: what the camera steering got wrong here every lap."""
        return self._at(self.steer, ahead_m, 3) if self.ok else 0.0

    def bend(self, ahead_m: float = 0.0) -> float | None:
        """Curvature (1/m, + = right) of the road at that place; None = place not known."""
        return self._at(self.k, ahead_m, 4) if self.ok else None

    def bends_to(self, side: float, back_m: float = 0.30, ahead_m: float = 0.10, k: float = 4.0) -> bool:
        """Is there a sharp bend to ``side`` (+ = right) just behind or ahead? The car may still be turning in it."""
        j = int(self.pos)
        near = np.take(self.k, range(j - int(back_m / CELL), j + int(ahead_m / CELL) + 1), mode="wrap")
        return bool((near * side > k).any())

    def _at(self, a: np.ndarray, ahead_m: float, r: int) -> float:
        j = int(self.pos + ahead_m / CELL)
        return float(np.take(a, range(j - r, j + r + 1), mode="wrap").mean())


def _corr(a: np.ndarray, b: np.ndarray) -> float:
    a, b = a - a.mean(), b - b.mean()
    d = math.sqrt(float(a @ a) * float(b @ b))
    return float(a @ b) / d if d > 1e-9 else 0.0
