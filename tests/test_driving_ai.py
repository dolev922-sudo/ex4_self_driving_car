"""M7: learned controller, fast training env, BC/DAgger/PPO plumbing, benchmark wiring."""

from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from racelab.controllers.base import ControllerParams
from racelab.controllers.learned import (N_FEAT, LearnedController, MLPWeights, decode_action, features)

ROOT = Path(__file__).resolve().parents[1]


def _weights(seed=0, zero=False) -> MLPWeights:
    rng = np.random.default_rng(seed)
    sizes = [N_FEAT, 16, 16, 2]
    layers = [((np.zeros if zero else (lambda s: rng.normal(0, 0.3, s)))((o, i)).astype(np.float32),
               np.zeros(o, np.float32)) for i, o in zip(sizes[:-1], sizes[1:])]
    return MLPWeights(layers, np.zeros(N_FEAT, np.float32), np.ones(N_FEAT, np.float32), {"test": True})


def test_features_fixed_size_and_finite():
    z = np.linspace(0.08, 0.4, 20)
    f = features(0.1 * z, z, 0.2, 0.83, 0.3, 0.9)
    assert f.shape == (N_FEAT,) and np.all(np.isfinite(f))
    f2 = features(np.array([0.0, 0.01, 0.02]), np.array([0.08, 0.1, 0.12]), 0.0, 0.83, 0.0, 0.5)
    assert np.all(np.isfinite(f2)) and np.all(np.abs(f2) <= 4.0 + 1e-6)


def test_mlp_save_load_roundtrip(tmp_path):
    w = _weights(1)
    p = tmp_path / "w.npz"
    w.save(p)
    w2 = MLPWeights.load(p)
    obs = np.random.default_rng(0).normal(size=N_FEAT).astype(np.float32)
    assert np.allclose(w(obs), w2(obs)) and w2.meta == {"test": True}
    assert np.all(np.abs(w(obs)) <= 1)


def test_decode_action_ranges():
    d, s = decode_action(np.array([1.0, -1.0]))
    assert math.isclose(d, math.radians(25)) and math.isclose(s, 0.6)
    d, s = decode_action(np.array([0.0, 0.0]))
    assert d == 0.0 and math.isclose(s, 1.0)


def test_learned_controller_uses_shared_pipeline():
    """Zero network -> straight wheels; lost path -> stop (shared confidence gate)."""
    c = LearnedController(ControllerParams(), _weights(zero=True))
    z = np.linspace(0.05, 0.4, 20)
    out = c.step(np.zeros_like(z), z, 0.9, 0.0, 0.15)
    assert out.status == "ok" and abs(out.command.steering) < 1e-6 and out.command.throttle > 0
    for t in np.arange(0.05, 1.5, 0.05):
        out = c.step(np.zeros(0), np.zeros(0), 0.0, t, 0.15)
    assert out.status == "lost" and out.command.throttle == 0.0


def test_learned_controller_needs_weights():
    with pytest.raises(ValueError):
        LearnedController(ControllerParams(), None)


def test_learned_module_does_not_import_simulation():
    import ast
    tree = ast.parse((ROOT / "src" / "racelab" / "controllers" / "learned.py").read_text())
    mods = [a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names]
    mods += [n.module or "" for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)]
    assert not any("simulation" in m or "torch" in m for m in mods)


# ------------------------------------------------------------------ fast env
@pytest.fixture(scope="module")
def pool():
    from racelab.training.driving_env import TrackPool
    return TrackPool(6)


def test_training_tracks_disjoint_from_benchmark(pool):
    from racelab.benchmark.suite import SUITE_OFFSETS
    from racelab.training.driving_env import TRAIN_SEED0
    assert TRAIN_SEED0 > SUITE_OFFSETS["heldout"] + 100_000
    assert all(t.tags["tight"] in (True, False) for t in pool.tracks)


def test_pathenv_perceived_path_matches_geometry(pool):
    """Noise-free perceived path at a straight-start pose: x(z) near 0, monotone z."""
    from racelab.training.driving_env import EASY, PathEnv
    R = replace(EASY, noise_m=(0, 0), bias_m=(0, 0), dropout_p=(0, 0), z_scale_err=(0, 0), z_far=(0.4, 0.4))
    env = PathEnv(pool, R, 0)
    env._sample()
    tr = env.track
    x, y, yaw = tr.pose_at(0.0, 0.0)
    tr.project(np.array([x, y]))
    xs, zs, conf = env._perceived((x, y, yaw, tr.last_index))
    assert len(xs) == 30 and np.all(np.diff(zs) > 0) and 0.5 <= conf <= 1.0
    assert abs(xs[0]) < 0.01


def test_pathenv_classical_expert_drives(pool):
    from racelab.benchmark.run import ControllerSpec
    from racelab.training.driving_env import EASY, PathEnv
    d = json.loads((ROOT / "configs" / "controllers" / "pid.json").read_text())
    env = PathEnv(pool, replace(EASY, episode_s=8.0), 3)
    for _ in range(3):
        st = env.run(ControllerSpec("pid", d["params"], d["gains"]).build(0.15, 0.037))
        assert not st.offroad and st.progress_m > 0.8


def test_pathenv_offroad_terminates(pool):
    """A controller that always steers full right leaves the road and ends the episode."""
    from racelab.controllers.base import ControlOutput, PathController
    from racelab.core.types import Command
    from racelab.training.driving_env import EASY, PathEnv

    class Right(PathController):          # ignores the path: full right, constant throttle
        def step(self, x, z, conf, t, frame_age_s=None):
            return ControlOutput(Command(1.0, 0.5), None, None, 0.0, 0.3, "ok")
    env = PathEnv(pool, replace(EASY, episode_s=20.0), 1)
    st = env.run(Right(ControllerParams()))
    assert st.offroad and st.t < 20.0


def test_rollout_records_rewards_and_labels(pool):
    from racelab.training.driving import RolloutController, expert_spec, learned_params
    from racelab.training.driving_env import EASY, PathEnv
    env = PathEnv(pool, replace(EASY, episode_s=3.0), 2)
    c = RolloutController(learned_params("mpc", 0.15), _weights(2), expert_spec("mpc").build(0.15, 0.037),
                          mode="ppo", rng=np.random.default_rng(0))
    env.run(c)
    n = len(c.buf["obs"])
    assert n > 10 and all(len(c.buf[k]) == n for k in ("act", "logp", "label", "rew", "done"))
    assert np.all(np.abs(np.asarray(c.buf["label"])[:, 0]) < 1)
    assert abs(sum(c.buf["rew"])) > 0


def test_bc_fit_reduces_error():
    pytest.importorskip("torch")
    from racelab.training.driving import fit_bc, to_weights
    rng = np.random.default_rng(0)
    obs = rng.normal(size=(2000, N_FEAT)).astype(np.float32)
    lab = np.stack([np.tanh(0.5 * obs[:, 2] - 0.3 * obs[:, 9]), np.zeros(2000)], 1).astype(np.float32)
    net, m, s = fit_bc(obs, lab, epochs=30, log=lambda *_: None)
    w = to_weights(net, m, s, {})
    pred = np.stack([w(o) for o in obs[:200]])
    assert np.mean((pred[:, 0] - lab[:200, 0]) ** 2) < 0.01


def test_benchmark_spec_builds_learned(tmp_path):
    from racelab.benchmark.run import ControllerSpec
    p = tmp_path / "w.npz"
    _weights(3).save(p)
    spec = ControllerSpec("learned", {"v_cap_mps": 0.3}, {"weights": str(p)})
    c = spec.build(0.15, 0.037)
    assert isinstance(c, LearnedController) and spec.complexity == 4
    assert c.p.v_cap_mps == 0.3 and c.p.video_latency_s == 0.15
