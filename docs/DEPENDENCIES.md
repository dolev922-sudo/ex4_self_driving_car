# Dependency Compatibility Plan (v0.1)

Checked against pypi.org on 2026-12-15 (Windows `win_amd64` / pure-Python wheel availability).

| Package | Latest (PyPI) | Requires Python | Windows wheel | Use | Group |
|---|---|---|---|---|---|
| numpy | 2.5.5 | ≥3.12 | cp312–cp315 | core | core |
| scipy | 1.18.1 | ≥3.12 | cp312–cp315 | fitting, filters | core |
| opencv-python | 5.1.0.95 | ≥3.6 | abi3 (cp37+) | vision, video | core |
| av (PyAV) | 19.1.0 | ≥3.12 | cp312 abi3 | low-latency RTSP | core |
| fastapi | 0.168.1 | ≥3.11 | pure | API | core |
| osqp | 1.1.3 | ≥3.8 | cp310–cp314 | MPC QP | core |
| optuna | 5.1.0 | ≥3.10 | pure | tuning | train |
| torch | 2.15.0 | ≥3.11 | cp311–cp315 (CPU on PyPI; CUDA builds from download.pytorch.org) | NN | train |
| segmentation-models-pytorch | 0.6.0 | ≥3.10 | pure | U-Net | train |
| gymnasium | 1.4.0 | ≥3.10 | pure | RL env | train |
| stable-baselines3 | 2.9.2 | ≥3.10 | pure | PPO | train |
| cvxpy | 1.9.4 | ≥3.11 | cp311–cp314 | (optional MPC prototyping) | optional |
| **pybullet** | 3.2.7 | – | **none for any 3.2.x release** (sdist only) | optional 3D | optional (conda-forge) |

Decision proposal: **Python 3.12 (64-bit)** on Windows — newest version satisfied by all
core wheels (numpy/scipy ≥3.12, PyAV abi3 cp312) with mature torch support.
Versions will be pinned in `pyproject.toml` (+ lock file) in M1 after an install test
on the target laptop, not blindly to "latest".

Groups (pip extras): `racelab[core]`, `racelab[train]`, `racelab[dev]` (pytest, ruff,
mypy, playwright), `racelab[sim3d]` (pybullet, opt-in).

CUDA: `nvidia-smi` reporting "CUDA 13.x" only means the driver supports that runtime
version; PyTorch CUDA wheels bundle their own runtime, so the CUDA Toolkit is **not**
required. The exact torch CUDA wheel will be chosen after the environment report.

## Environment verification

This Milestone-0 session ran in a Linux cloud container (Python 3.13.18, 4 CPUs,
15 GiB RAM, ffmpeg present, no GPU) — **not** the target laptop. The target laptop must
be checked with:

```
python scripts/env_report.py
```

and the output pasted into `PROJECT_STATUS.md`.
