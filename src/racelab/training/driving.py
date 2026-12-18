"""Driving-policy training (M7): expert data -> behaviour cloning (DAgger) -> PPO.

* Expert: the tuned classical controller (``configs/controllers/<expert>.json``) inside the
  fast ``PathEnv``; its steering on the *same* latency-compensated path is the label.
* BC + DAgger: the student drives (mixed with the expert at rate ``beta``), the expert
  labels every visited state, the dataset is aggregated, the MLP is refit (fixes the
  covariate shift of plain BC).
* PPO (clipped surrogate, GAE) fine-tunes the BC policy with domain randomisation and a
  curriculum (``easy`` -> ``full`` -> ``hard``). Reward = progress along the track,
  minus lateral error and steering jerk, large penalty + end on leaving the road.
* Rollouts run in worker processes with numpy inference; the learner is torch (CPU is
  enough for a 2x64 MLP).

Outputs ``models/driving/<name>.npz`` + ``.json`` model card (local, not in git).
"""

from __future__ import annotations

import json
import math
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from racelab.controllers.base import ControllerParams, NominalModel
from racelab.controllers.learned import (DELTA_MAX, N_FEAT, LearnedController, MLPWeights, decode_action,
                                         features)

ROOT = Path(__file__).resolve().parents[3]
CTRL_DIR = ROOT / "configs" / "controllers"
HIDDEN = (64, 64)


# ---------------------------------------------------------------------- controllers used in rollouts
def expert_spec(name: str):
    from racelab.benchmark.run import ControllerSpec
    d = json.loads((CTRL_DIR / f"{name}.json").read_text())
    return ControllerSpec(name, d.get("params", {}), d.get("gains", {}))


def learned_params(expert: str, latency: float) -> ControllerParams:
    """Same pipeline settings (speed planner, gates, rate limits) as the expert."""
    d = json.loads((CTRL_DIR / f"{expert}.json").read_text())
    from dataclasses import replace
    cp = ControllerParams(**d.get("params", {}))
    return replace(cp, video_latency_s=latency, model=NominalModel(camera_ahead_m=0.037))


class RolloutController(LearnedController):
    """Student controller that records (obs, action, logp, expert label) per decision.

    mode: "expert" (expert drives), "dagger" (student drives with prob 1-beta),
          "ppo" (Gaussian exploration around the student's mean)."""

    def __init__(self, params, weights: MLPWeights | None, expert=None, mode="ppo", beta=0.0,
                 log_std: np.ndarray | None = None, rng: np.random.Generator | None = None,
                 reward_cfg: dict | None = None) -> None:
        self.w = weights
        self.expert, self.mode, self.beta = expert, mode, beta
        self.log_std = log_std if log_std is not None else np.log(np.array([0.1, 0.2], np.float32))
        self.rng = rng or np.random.default_rng()
        self.rc = reward_cfg or {}
        self.buf: dict[str, list] = {k: [] for k in ("obs", "act", "logp", "label", "rew", "done")}
        self._pending = False
        from racelab.controllers.base import PathController
        PathController.__init__(self, params)

    def _reset_impl(self) -> None:
        super()._reset_impl()
        self._prev_steer = 0.0
        if self.expert is not None:
            self.expert.reset()

    def _steer(self, x, z, v, t):
        obs = features(x, z, v, self.p.model.v_max_mps, self._last.steering, self._conf)
        label = None
        if self.expert is not None:
            d_exp, _, _ = self.expert._steer(x, z, v, t)
            label = np.array([np.clip(d_exp / DELTA_MAX, -0.999, 0.999), 0.0], np.float32)
        if self.mode == "expert" or (self.mode == "dagger" and (self.w is None or self.rng.random() < self.beta)):
            act = label.copy()
            logp = 0.0
            store = act
        else:
            mean = self.w(obs) if self.w is not None else np.zeros(2, np.float32)
            if self.mode == "ppo":
                std = np.exp(self.log_std)
                u = mean + std * self.rng.standard_normal(2).astype(np.float32)
                act = np.clip(u, -1, 1)
                logp = float(-0.5 * np.sum(((u - mean) / std) ** 2) - np.sum(self.log_std) - math.log(2 * math.pi))
                store = u
            else:
                act, logp = mean, 0.0
                store = act
        self.buf["obs"].append(obs)
        self.buf["act"].append(store)
        self.buf["logp"].append(logp)
        self.buf["label"].append(label if label is not None else np.zeros(2, np.float32))
        self.buf["rew"].append(0.0)
        self.buf["done"].append(False)
        self._pending = True
        delta, self._scale = decode_action(np.clip(act, -1, 1))
        return delta, math.tan(delta) / self.p.model.wheelbase_m, None

    def on_step(self, ds: float, d: float, half: float, offroad: bool) -> None:
        """Reward for the last control period (called by PathEnv)."""
        if not self.buf["rew"]:
            return
        rc = self.rc
        r = rc.get("progress", 20.0) * ds - rc.get("lateral", 0.05) * (d / half) ** 2
        r -= rc.get("jerk", 0.02) * abs(self._last.steering - self._prev_steer)
        self._prev_steer = self._last.steering
        if offroad:
            r -= rc.get("offroad", 10.0)
            self.buf["done"][-1] = True
        self.buf["rew"][-1] += r


def _rollout_job(args) -> dict:
    """Worker: play ``n`` episodes, return transitions and episode stats."""
    (weights_blob, log_std, mode, beta, expert, stage, seed, n, pool_n, reward_cfg) = args
    from racelab.training.driving_env import STAGES, PathEnv, TrackPool
    pool = TrackPool(pool_n)
    env = PathEnv(pool, STAGES[stage], seed)
    rng = np.random.default_rng(seed + 1)
    w = None
    if weights_blob is not None:
        layers, mean, std = weights_blob
        w = MLPWeights([(np.asarray(a), np.asarray(b)) for a, b in layers], np.asarray(mean), np.asarray(std), {})
    out = {k: [] for k in ("obs", "act", "logp", "label", "rew", "done", "ep_end")}
    eps = []
    for _ in range(n):
        lat_guess = 0.15
        ctrl = RolloutController(learned_params(expert, lat_guess), w, expert_spec(expert).build(lat_guess, 0.037),
                                 mode=mode, beta=beta, log_std=log_std, rng=rng, reward_cfg=reward_cfg)
        st = env.run(ctrl)
        T = len(ctrl.buf["obs"])
        for k in ("obs", "act", "logp", "label", "rew", "done"):
            out[k].extend(ctrl.buf[k])
        out["ep_end"].extend([False] * max(0, T - 1) + [True] if T else [])
        eps.append({"offroad": st.offroad, "progress_m": st.progress_m, "t": st.t, "laps": st.laps,
                    "mean_abs_lat": st.sum_abs_lat / max(1, st.steps), "tight": st.info["tight"],
                    "latency": st.info["latency"]})
    return {k: (np.asarray(v, np.float32) if k not in ("done", "ep_end") else np.asarray(v, bool))
            for k, v in out.items()} | {"eps": eps}


def _collect(pool_ex, weights: MLPWeights | None, log_std, mode, beta, expert, stage, seed, episodes, workers,
             pool_n=48, reward_cfg=None) -> dict:
    blob = None
    if weights is not None:
        blob = ([(W.tolist(), b.tolist()) for W, b in weights.layers], weights.obs_mean.tolist(), weights.obs_std.tolist())
    per = max(1, math.ceil(episodes / workers))
    jobs = [(blob, log_std, mode, beta, expert, stage, seed * 1000 + i, per, pool_n, reward_cfg) for i in range(workers)]
    parts = list(pool_ex.map(_rollout_job, jobs))
    cat = {k: np.concatenate([p[k] for p in parts if len(p[k])]) if any(len(p[k]) for p in parts) else np.zeros(0)
           for k in ("obs", "act", "logp", "label", "rew", "done", "ep_end")}
    cat["eps"] = [e for p in parts for e in p["eps"]]
    return cat


def summarize(eps: list[dict]) -> dict:
    return {"episodes": len(eps), "offroad_rate": float(np.mean([e["offroad"] for e in eps])),
            "progress_m": float(np.mean([e["progress_m"] for e in eps])),
            "speed_mps": float(np.sum([e["progress_m"] for e in eps]) / max(1e-6, np.sum([e["t"] for e in eps]))),
            "mean_abs_lat_m": float(np.mean([e["mean_abs_lat"] for e in eps]))}


# ---------------------------------------------------------------------- torch nets
def _mlp(n_in, n_out, hidden=HIDDEN):
    import torch.nn as nn
    layers, d = [], n_in
    for h in hidden:
        layers += [nn.Linear(d, h), nn.Tanh()]
        d = h
    layers.append(nn.Linear(d, n_out))
    return nn.Sequential(*layers)


def to_weights(net, mean, std, meta) -> MLPWeights:
    lin = [m for m in net if m.__class__.__name__ == "Linear"]
    return MLPWeights([(m.weight.detach().cpu().numpy().astype(np.float32), m.bias.detach().cpu().numpy().astype(np.float32))
                       for m in lin], mean.astype(np.float32), std.astype(np.float32), meta)


def fit_bc(obs: np.ndarray, label: np.ndarray, epochs: int = 60, seed: int = 0, log=print):
    import torch
    torch.manual_seed(seed)
    mean, std = obs.mean(0), obs.std(0) + 1e-3
    X = torch.tensor((obs - mean) / std)
    Y = torch.tensor(np.arctanh(np.clip(label, -0.995, 0.995)))      # fit pre-tanh targets
    net = _mlp(N_FEAT, 2)
    opt = torch.optim.Adam(net.parameters(), lr=3e-3)
    n = len(X)
    for ep in range(epochs):
        perm = torch.randperm(n)
        tot = 0.0
        for i in range(0, n, 512):
            idx = perm[i:i + 512]
            loss = ((torch.tanh(net(X[idx])) - torch.tanh(Y[idx])) ** 2).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
            tot += float(loss.detach()) * len(idx)
    log(f"  BC fit: {n} samples, final mse {tot / n:.5f}")
    return net, mean, std


@dataclass
class DrivingTrainConfig:
    expert: str = "mpc"
    workers: int = 16
    bc_episodes: int = 64
    dagger_iters: int = 4
    dagger_episodes: int = 64
    ppo_iters: int = 60
    ppo_episodes: int = 48
    ppo_epochs: int = 6
    clip: float = 0.2
    gamma: float = 0.99
    lam: float = 0.95
    lr: float = 3e-4
    curriculum: tuple = (("easy", 10), ("full", 30), ("hard", 20))   # (stage, iterations)
    eval_episodes: int = 64
    seed: int = 0


def evaluate(pool_ex, w, expert, stage, seed, episodes, workers) -> dict:
    data = _collect(pool_ex, w, None, "dagger" if w is not None else "expert", 0.0, expert, stage, seed, episodes,
                    workers)
    return summarize(data["eps"])


def train_driving(cfg: DrivingTrainConfig, out_dir: str | Path, log=print) -> Path:
    import torch
    t0 = time.time()
    rng = np.random.default_rng(cfg.seed)
    history = []
    with ProcessPoolExecutor(cfg.workers) as ex:
        # ---------------- expert data + BC
        log(f"[expert] {cfg.expert}: collecting {cfg.bc_episodes} episodes")
        data = _collect(ex, None, None, "expert", 1.0, cfg.expert, "full", 1, cfg.bc_episodes, cfg.workers)
        exp_stats = summarize(data["eps"])
        log(f"  expert full-stage: {exp_stats}")
        O, Lb = [data["obs"]], [data["label"]]
        net, mean, std = fit_bc(np.concatenate(O), np.concatenate(Lb), seed=cfg.seed, log=log)
        w = to_weights(net, mean, std, {})
        for it in range(cfg.dagger_iters):
            beta = 0.5 * (1 - it / max(1, cfg.dagger_iters))
            d = _collect(ex, w, None, "dagger", beta, cfg.expert, "full", 100 + it, cfg.dagger_episodes, cfg.workers)
            O.append(d["obs"])
            Lb.append(d["label"])
            net, mean, std = fit_bc(np.concatenate(O), np.concatenate(Lb), seed=cfg.seed, log=log)
            w = to_weights(net, mean, std, {})
            s = summarize(d["eps"])
            history.append({"phase": "dagger", "iter": it, "beta": beta, **s})
            log(f"[dagger {it}] beta={beta:.2f} {s}")
        bc_eval = evaluate(ex, w, cfg.expert, "full", 900, cfg.eval_episodes, cfg.workers)
        log(f"[BC] eval full: {bc_eval}")
        bc_weights = w

        # ---------------- PPO
        pi = net
        vf = _mlp(N_FEAT, 1)
        log_std = torch.nn.Parameter(torch.log(torch.tensor([0.08, 0.15])))
        opt = torch.optim.Adam([*pi.parameters(), *vf.parameters(), log_std], lr=cfg.lr)
        mean_t, std_t = torch.tensor(mean), torch.tensor(std)
        sched = [s for s, k in cfg.curriculum for _ in range(k)][: cfg.ppo_iters]
        best = (bc_eval["offroad_rate"], -bc_eval["speed_mps"])
        best_w = bc_weights
        for it, stage in enumerate(sched):
            w = to_weights(pi, mean, std, {})
            d = _collect(ex, w, log_std.detach().numpy().astype(np.float32), "ppo", 0.0, cfg.expert, stage,
                         2000 + it, cfg.ppo_episodes, cfg.workers)
            obs = torch.tensor((d["obs"] - mean) / std)
            act = torch.tensor(d["act"])
            old_logp = torch.tensor(d["logp"])
            rew, done, ep_end = d["rew"], d["done"], d["ep_end"]
            with torch.no_grad():
                val = vf(obs).squeeze(-1).numpy()
            adv = np.zeros_like(rew)
            last = 0.0
            for i in reversed(range(len(rew))):
                if ep_end[i]:
                    nxt, last = (0.0 if done[i] else val[i]), 0.0     # time-limit end: bootstrap
                else:
                    nxt = val[i + 1]
                delta = rew[i] + cfg.gamma * nxt * (0.0 if done[i] else 1.0) - val[i]
                last = delta + cfg.gamma * cfg.lam * (0.0 if (done[i] or ep_end[i]) else last)
                adv[i] = last
            ret = torch.tensor(adv + val)
            adv_t = torch.tensor((adv - adv.mean()) / (adv.std() + 1e-8))
            n = len(obs)
            for _ in range(cfg.ppo_epochs):
                perm = torch.randperm(n)
                for i in range(0, n, 1024):
                    idx = perm[i:i + 1024]
                    mu = torch.tanh(pi(obs[idx]))
                    std_ = torch.exp(log_std)
                    logp = (-0.5 * (((act[idx] - mu) / std_) ** 2).sum(-1) - log_std.sum() - math.log(2 * math.pi))
                    ratio = torch.exp(logp - old_logp[idx])
                    a = adv_t[idx]
                    pl = -torch.min(ratio * a, torch.clamp(ratio, 1 - cfg.clip, 1 + cfg.clip) * a).mean()
                    vl = ((vf(obs[idx]).squeeze(-1) - ret[idx]) ** 2).mean()
                    loss = pl + 0.5 * vl - 0.001 * log_std.sum()
                    opt.zero_grad()
                    loss.backward()
                    torch.nn.utils.clip_grad_norm_([*pi.parameters(), *vf.parameters()], 0.5)
                    opt.step()
                with torch.no_grad():
                    log_std.clamp_(math.log(0.02), math.log(0.5))
            s = summarize(d["eps"])
            history.append({"phase": "ppo", "iter": it, "stage": stage, "std": torch.exp(log_std).tolist(), **s})
            log(f"[ppo {it:3d} {stage:4s}] offroad {s['offroad_rate']:.2f} speed {s['speed_mps']:.3f} "
                f"lat {1000 * s['mean_abs_lat_m']:.1f} mm  std {np.round(torch.exp(log_std).detach().numpy(), 3)}")
            if (it + 1) % 10 == 0 or it == len(sched) - 1:
                wcur = to_weights(pi, mean, std, {})
                ev = evaluate(ex, wcur, cfg.expert, "full", 900, cfg.eval_episodes, cfg.workers)
                history.append({"phase": "ppo-eval", "iter": it, **ev})
                log(f"  eval full (deterministic): {ev}")
                key = (ev["offroad_rate"], -ev["speed_mps"])
                if key <= best:
                    best, best_w = key, wcur
        final_eval = evaluate(ex, best_w, cfg.expert, "full", 900, cfg.eval_episodes, cfg.workers)
        expert_eval = evaluate(ex, None, cfg.expert, "full", 900, cfg.eval_episodes, cfg.workers)
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    meta = {"status": "TRAINED IN SIM (camera-less PathEnv, domain-randomised); not validated on the real car",
            "expert": cfg.expert, "config": asdict(cfg), "features": "learned.features v1",
            "hidden": HIDDEN, "eval_pathenv_full": {"student": final_eval, "expert": expert_eval, "bc_only": bc_eval},
            "history": history, "date": stamp, "wall_s": round(time.time() - t0, 1)}
    path = out / f"driving_{cfg.expert}_{stamp}.npz"
    best_w.meta = meta
    best_w.save(path)
    bc_weights.meta = {**meta, "status": meta["status"] + " - BC/DAgger only (before PPO)"}
    bc_weights.save(out / f"driving_{cfg.expert}_{stamp}_bc.npz")
    path.with_suffix(".json").write_text(json.dumps(meta, indent=2, default=str), encoding="utf-8")
    log(f"saved {path}  (student {final_eval} vs expert {expert_eval})")
    return path
