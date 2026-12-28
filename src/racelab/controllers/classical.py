"""Classical path-following controllers on the shared pipeline (M4).

* ``PurePursuitController`` - geometric; speed-scheduled lookahead.
* ``PIDController``        - PID on the lateral error at a preview distance + heading
                             term + curvature feed-forward.
* ``MPCController``        - linear time-varying MPC on the path-error dynamics of the
                             kinematic bicycle (unconstrained QP solved in closed form,
                             steering saturated after the solve), with a steering-rate
                             penalty. Horizon/weights are tuning values.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from racelab.controllers.base import (ControllerParams, PathController, fit_path, point_at_arclength,
                                      point_at_distance)


# ---------------------------------------------------------------------- Pure Pursuit
@dataclass
class PPGains:
    lookahead_m: float = 0.16
    lookahead_per_mps: float = 0.10     # Ld = lookahead + k * v
    min_lookahead_m: float = 0.08


class PurePursuitController(PathController):
    name = "pure_pursuit"
    complexity = 1

    def __init__(self, params: ControllerParams | None = None, gains: PPGains | None = None) -> None:
        self.g = gains or PPGains()
        super().__init__(params)

    def _steer(self, x, z, v, t):
        arc = getattr(self, "_arc_look", 0.0)
        if arc > 0 and not self.p.fsm:
            # remembered road shape: the target lies along the path, not at a distance (in a U-turn
            # the far leg is as close as the near one)
            tgt = point_at_arclength(x, z, max(arc, self.g.min_lookahead_m))
            if tgt is None:
                return 0.0, 0.0, None
            kappa = 2.0 * tgt[0] / max(1e-6, tgt[0] ** 2 + tgt[1] ** 2)
            return math.atan(self.p.model.wheelbase_m * kappa), kappa, tgt
        L = max(self.g.min_lookahead_m, self.g.lookahead_m + self.g.lookahead_per_mps * v,
                0.0 if self.p.fsm else getattr(self, "_turn_look", 0.0))
        tgt = point_at_arclength(x, z, L) if self.p.fsm else point_at_distance(x, z, L)
        if tgt is None:
            return 0.0, 0.0, None
        tx, tz = tgt
        kappa = 2.0 * tx / max(1e-6, tx * tx + tz * tz)
        return math.atan(self.p.model.wheelbase_m * kappa), kappa, tgt


# ---------------------------------------------------------------------- PID
@dataclass
class PIDGains:
    preview_m: float = 0.12
    kp: float = 6.0        # rad per m of lateral error at the preview point
    ki: float = 0.0
    kd: float = 0.25       # rad per (m/s)
    k_heading: float = 0.6
    feedforward: float = 1.0
    i_limit: float = 0.05  # m·s


class PIDController(PathController):
    name = "pid"
    complexity = 2

    def __init__(self, params: ControllerParams | None = None, gains: PIDGains | None = None) -> None:
        self.g = gains or PIDGains()
        super().__init__(params)

    def _reset_impl(self) -> None:
        self._i = 0.0
        self._e_prev: float | None = None
        self._t_prev: float | None = None

    def _steer(self, x, z, v, t):
        g = self.g
        a, b, c = fit_path(x, z)
        zp = g.preview_m
        e = a + b * zp + c * zp * zp              # path x at the preview distance (+ = path to the right)
        slope = b + 2 * c * zp
        kappa_path = 2 * c / (1 + slope * slope) ** 1.5
        dt = 0.0 if self._t_prev is None else max(0.0, t - self._t_prev)
        de = 0.0 if (self._e_prev is None or dt <= 0) else (e - self._e_prev) / dt
        if dt > 0:
            self._i = max(-g.i_limit, min(g.i_limit, self._i + e * dt))
        self._e_prev, self._t_prev = e, t
        delta = (g.kp * e + g.ki * self._i + g.kd * de + g.k_heading * math.atan(slope)
                 + g.feedforward * math.atan(self.p.model.wheelbase_m * kappa_path))
        kappa = math.tan(delta) / self.p.model.wheelbase_m
        return delta, kappa, (e, zp)


# ---------------------------------------------------------------------- MPC
@dataclass
class MPCGains:
    horizon: int = 12
    dt: float = 0.05
    q_lat: float = 400.0        # weight on lateral error (1/m²)
    q_head: float = 4.0         # weight on heading error (1/rad²)
    r_delta: float = 0.05       # weight on steering angle
    r_rate: float = 1.0         # weight on steering change between steps
    min_speed: float = 0.08     # model speed floor (m/s) so the problem stays controllable
    terminal_factor: float = 4.0


class MPCController(PathController):
    name = "mpc"
    complexity = 3

    def __init__(self, params: ControllerParams | None = None, gains: MPCGains | None = None) -> None:
        self.g = gains or MPCGains()
        super().__init__(params)

    def _reset_impl(self) -> None:
        self._delta_prev = 0.0

    def _steer(self, x, z, v, t):
        g, m = self.g, self.p.model
        a, b, c = fit_path(x, z)
        v = max(g.min_speed, v)
        N, h = g.horizon, g.dt
        # errors of the car relative to the path at z=0 (+ = car right of path / pointing right)
        e_y0 = -a / math.sqrt(1 + b * b)
        e_psi0 = -math.atan(b)
        # path curvature along the horizon (arc length ~ v t)
        s = v * h * np.arange(N)
        slope = b + 2 * c * s
        k_ref = 2 * c / (1 + slope * slope) ** 1.5
        # discrete error dynamics:  e_y+ = e_y + v h e_psi ;  e_psi+ = e_psi + v h (u/L - k_ref)
        # with u = delta (small-angle: tan(delta) ~ delta)
        A = np.array([[1.0, v * h], [0.0, 1.0]])
        B = np.array([0.0, v * h / m.wheelbase_m])
        W = np.array([0.0, -v * h])
        # stacked prediction  E = Phi e0 + Gam u + Psi k_ref
        nx = 2
        Phi = np.zeros((N * nx, nx))
        Gam = np.zeros((N * nx, N))
        Psi = np.zeros((N * nx, N))
        Ak = np.eye(2)
        powers = [np.eye(2)]
        for _ in range(N):
            powers.append(A @ powers[-1])
        for i in range(N):
            Phi[i * nx:(i + 1) * nx] = powers[i + 1]
            for j in range(i + 1):
                Gam[i * nx:(i + 1) * nx, j] = powers[i - j] @ B
                Psi[i * nx:(i + 1) * nx, j] = powers[i - j] @ W
        del Ak
        q = np.tile([g.q_lat, g.q_head], N)
        q[-2:] *= g.terminal_factor
        Q = np.diag(q)
        D = np.eye(N) - np.eye(N, k=-1)          # steering differences
        R = g.r_delta * np.eye(N) + g.r_rate * D.T @ D
        f = Phi @ np.array([e_y0, e_psi0]) + Psi @ k_ref
        d0 = np.zeros(N)
        d0[0] = self._delta_prev
        H = Gam.T @ Q @ Gam + R
        rhs = -(Gam.T @ Q @ f) + g.r_rate * (D.T @ d0)
        u = np.linalg.solve(H, rhs)
        dmax = math.radians(m.steer_full_scale_deg)
        delta = float(np.clip(u[0], -dmax, dmax))
        self._delta_prev = delta
        kappa = math.tan(delta) / m.wheelbase_m
        tgt = point_at_distance(x, z, 0.15)
        return delta, kappa, tgt


CONTROLLERS = {
    "pure_pursuit": PurePursuitController,
    "pid": PIDController,
    "mpc": MPCController,
}

from racelab.controllers.arc import ArcController  # noqa: E402  (PROPOSED, opt-in, D-054)

CONTROLLERS["arc"] = ArcController


def make_controller(name: str, params: ControllerParams | None = None, **gains) -> PathController:
    cls = CONTROLLERS[name]
    gcls = {"pure_pursuit": PPGains, "pid": PIDGains, "mpc": MPCGains}[name]
    return cls(params, gcls(**gains) if gains else None)


__all__ = ["PurePursuitController", "PIDController", "MPCController", "PPGains", "PIDGains",
           "MPCGains", "CONTROLLERS", "make_controller", "field"]
