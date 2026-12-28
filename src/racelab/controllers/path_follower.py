"""Follow an open path with a measured global pose (Draw-and-Drive, D-066).

Input is only what the overhead camera gives: a pose with its capture time, plus the commands
sent since. The pose is first moved forward to the moment the next command acts
(``PosePredictor``), then the steering is path curvature (feed-forward, read slightly ahead
because the wheels lag) plus the linear form of Pure Pursuit on the remaining error:

    kappa = kappa_path + 2 / Ld^2 * offset + 2 / Ld * heading error

``PathController`` (lane following) is not used here: it mostly deals with lost lines, which a
global pose does not have. No ground truth, no oracle import.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from racelab.controllers.base import NominalModel
from racelab.core.types import Command


@dataclass
class FollowerParams:
    lookahead_m: float = 0.10           # ASSUMPTION (simulator)
    steer_lag_s: float = 0.20           # PROVISIONAL (D-061, D-065)
    actuator_latency_s: float = 0.12    # PROVISIONAL
    presteer_s: float = 0.35            # standing start: turn the wheels before driving off
    speed_window_s: float = 0.24        # the measured speed is a mean over this time
    speed_ki: float = 2.0               # throttle correction from the measured speed
    speed_trim_max: float = 0.06
    search_ahead_m: float = 0.10        # progress window: a path may cross itself
    throttle_max: float = 0.5


class PosePredictor:
    """Moves a measured pose from its capture time to a later time with the commands sent since.

    The measured speed is a mean over the recent past, so it is late when the car sets off: the
    change that the commands should have made since then is added (0 for a car that is held).
    """

    def __init__(self, model: NominalModel, p: FollowerParams) -> None:
        self.m, self.p = model, p
        self._cmds: deque[tuple[float, Command]] = deque(maxlen=200)
        self._delta = 0.0               # wheel angle estimate (rad, + = right) at _t_delta
        self._t_delta: float | None = None
        self._vm = 0.0                  # speed the commands should give, at _t_delta
        self._vms: deque[tuple[float, float]] = deque(maxlen=40)
        self.speed = 0.0                # estimate at the end of the last prediction

    def note(self, t: float, cmd: Command) -> None:
        """A command that was really sent (approved by the supervisor) at time t."""
        self._cmds.append((t, cmd))

    def _acting(self, t: float) -> Command:
        lag = self.p.actuator_latency_s
        for tc, c in reversed(self._cmds):
            if tc + lag <= t + 1e-9:
                return c
        return Command.stop()

    def _lock(self, steering: float) -> float:
        return math.radians(steering * self.m._side_deg(steering > 0))

    def _model_speed(self, vm: float, t: float, h: float) -> float:
        c = self._acting(t)
        return vm + (self.m.speed_for(c.throttle, c.steering) - vm) * min(1.0, h / self.m.speed_tau_s)

    def predict(self, x: float, y: float, yaw: float, v: float, t_pose: float, t_to: float,
                dt: float = 0.03) -> tuple[float, float, float]:
        # wheel angle at the capture time: carried along with the same lag
        if self._t_delta is None:
            self._t_delta = min([t_pose] + [t for t, _ in self._cmds])      # earlier commands count too
        while self._t_delta < t_pose - 1e-9:
            h = min(dt, t_pose - self._t_delta)
            self._delta += (self._lock(self._acting(self._t_delta).steering) - self._delta) * min(1.0, h / self.p.steer_lag_s)
            self._vm = self._model_speed(self._vm, self._t_delta, h)
            self._t_delta += h
            self._vms.append((self._t_delta, self._vm))
        recent = [q for tq, q in self._vms if tq > t_pose - self.p.speed_window_s] or [self._vm]
        base = v - sum(recent) / len(recent)
        delta, vm, t = self._delta, self._vm, t_pose
        while t < t_to - 1e-9:
            h = min(dt, t_to - t)
            delta += (self._lock(self._acting(t).steering) - delta) * min(1.0, h / self.p.steer_lag_s)
            vm = self._model_speed(vm, t, h)
            v = max(0.0, base + vm)
            k = -math.tan(delta / (1 + self.m.understeer * v * v)) / self.m.wheelbase_m
            x += v * math.cos(yaw) * h
            y += v * math.sin(yaw) * h
            yaw += v * k * h
            t += h
        self.speed = max(0.0, base + vm)
        return x, y, yaw


@dataclass(frozen=True)
class FollowOutput:
    command: Command
    s: float                # progress along the path (m)
    offset_m: float         # + = the car is left of the path
    done: bool


class PathFollower:
    def __init__(self, xy: np.ndarray, s: np.ndarray, heading: np.ndarray, curvature: np.ndarray,
                 speed: np.ndarray, model: NominalModel, params: FollowerParams | None = None,
                 v_start: float = 0.12) -> None:
        self.p = params or FollowerParams()
        self.m = model
        self._x, self._y = xy[:, 0].tolist(), xy[:, 1].tolist()
        self._s, self._h = s.tolist(), heading.tolist()
        self._k, self._v = curvature.tolist(), speed.tolist()
        self._ds = self._s[-1] / max(1, len(self._s) - 1)
        self.v_start = v_start
        self.predictor = PosePredictor(model, self.p)
        self._i = 0
        self._trim = 0.0
        self._t0: float | None = None
        self._t_last: float | None = None

    def _index(self, s: float) -> int:
        return max(0, min(len(self._s) - 1, int(round(s / self._ds))))

    def _progress(self, x: float, y: float) -> int:
        i0, n = self._i, len(self._s)
        i1 = min(n, i0 + int(self.p.search_ahead_m / self._ds) + 1)
        best, bd = i0, float("inf")
        for i in range(max(0, i0 - 4), i1):
            d = (self._x[i] - x) ** 2 + (self._y[i] - y) ** 2
            if d < bd:
                best, bd = i, d
        self._i = max(self._i, best)
        return best

    def step(self, x: float, y: float, yaw: float, v: float, t_pose: float, t: float) -> FollowOutput:
        """Pose measured at ``t_pose`` (capture time); the command is sent at ``t``."""
        p = self.p
        if self._t0 is None:
            self._t0 = t
        x, y, yaw = self.predictor.predict(x, y, yaw, v, t_pose, t + p.actuator_latency_s)
        v_now = self.predictor.speed
        i = self._progress(x, y)
        h = self._h[i]
        dx, dy = x - self._x[i], y - self._y[i]
        off = -dx * math.sin(h) + dy * math.cos(h)          # + = left of the path
        along = dx * math.cos(h) + dy * math.sin(h)
        eh = math.atan2(math.sin(yaw - h), math.cos(yaw - h))
        s = self._s[i]
        # the plan starts and ends at zero speed, which the car cannot hold: it drives at least v_start
        v_ref = max(self._v[i], self.v_start)
        rest = self._s[-1] - s - max(0.0, along)
        done = rest <= max(0.004, v_now * p.actuator_latency_s)
        k_ff = self._k[self._index(s + v_now * p.steer_lag_s)]
        ld = p.lookahead_m
        kappa = k_ff - 2.0 / (ld * ld) * off - 2.0 / ld * eh           # + = left
        delta = -math.atan(self.m.wheelbase_m * kappa)                   # + = right
        steering = self.m.steering_for(delta, max(v_now, self.v_start))
        dt = 0.0 if self._t_last is None else max(0.0, min(0.2, t - self._t_last))
        self._t_last = t
        if done:
            cmd = Command(steering, 0.0)
        elif t - self._t0 < p.presteer_s:
            cmd = Command(steering, 0.0)
        else:
            if t - self._t0 > p.presteer_s + 0.8:         # not while it is still picking up speed
                self._trim += p.speed_ki * (v_ref - v) * dt * 0.5
                self._trim = max(-p.speed_trim_max, min(p.speed_trim_max, self._trim))
            thr = self.m.throttle_for(v_ref, steering) + self._trim
            cmd = Command(steering, max(0.0, min(p.throttle_max, thr)))
        return FollowOutput(cmd, s, off, done)

    def note_applied(self, t: float, cmd: Command) -> None:
        self.predictor.note(t, cmd)
