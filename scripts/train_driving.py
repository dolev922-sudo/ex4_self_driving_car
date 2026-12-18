"""Train the learned driving controller (M7): expert data -> BC/DAgger -> PPO (sim only).

    python scripts/train_driving.py                       # defaults (expert = tuned MPC)
    python scripts/train_driving.py --expert pid --ppo-iters 30 --workers 12

Output: models/driving/driving_<expert>_<time>.npz (+ _bc.npz, + .json model card).
Then compare fairly against the classical controllers with the M4 benchmark:
    python scripts/benchmark.py --no-tune --learned models/driving/<file>.npz
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))


def main() -> None:
    from racelab.training.driving import DrivingTrainConfig, train_driving
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--expert", default="mpc", choices=["mpc", "pid", "pure_pursuit"])
    ap.add_argument("--workers", type=int, default=16)
    ap.add_argument("--bc-episodes", type=int, default=64)
    ap.add_argument("--dagger-iters", type=int, default=4)
    ap.add_argument("--ppo-iters", type=int, default=60)
    ap.add_argument("--ppo-episodes", type=int, default=48)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default=str(ROOT / "models" / "driving"))
    a = ap.parse_args()
    cfg = DrivingTrainConfig(expert=a.expert, workers=a.workers, bc_episodes=a.bc_episodes,
                             dagger_iters=a.dagger_iters, ppo_iters=a.ppo_iters, ppo_episodes=a.ppo_episodes,
                             seed=a.seed)
    train_driving(cfg, a.out, log=lambda s: print(s, flush=True))


if __name__ == "__main__":
    main()
