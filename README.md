# Autonomous Racing Lab — Ex4 "The Amazing Race"

Real-time autonomous control of a miniature FPV RC car (WLToys XK 6401 class) using only
its Wi-Fi camera feed.

## Problem definition
Given the live FPV video of a micro RC car, close a real-time control loop on a laptop
that drives the car around a printed track, completing as many valid laps as possible in
**60 seconds** without leaving the lane and without any human in the loop. Minimum pass:
one complete lap in under 60 s. The track may change, so the system must generalise to
unseen track shapes, colours and markings.

## Scope
In scope:
- Low-latency video acquisition (RTSP) and UDP vehicle control with an independent safety
  supervisor.
- Colour-agnostic lane perception (classical, later neural/hybrid) with centerline,
  Wheel/Speed overlay and per-frame CSV.
- A simulator resembling the real FPV car and camera, with procedural tracks.
- Controllers: Pure Pursuit, PID, MPC; optional learned controller (imitation + PPO).
- Training / tuning mechanisms and reproducible benchmarks (sim and real videos).
- Race recording (original video, overlay video, CSV `time,frame,wheel,speed`).
- A simple smartphone-friendly web app (KISS) served by the laptop.

Out of scope: reverse driving, obstacle avoidance, roads without visible boundaries,
cloud services.

## Status
M1–M7 delivered in software (M1 stand tests done by the owner; physical laps pending) — see
[`PROJECT_STATUS.md`](PROJECT_STATUS.md).

## Quick start (Windows, project venv)
```powershell
py -3.13 -m venv .venv
.venv\Scripts\python.exe -m pip install -e .[video,web,dev]
.venv\Scripts\python.exe -m pytest -q
.venv\Scripts\python.exe scripts/live_server.py --sim        # web app: http://127.0.0.1:8000 (Live, Dashboard, Tracks, Label)
```
Other tools: `scripts/process_video.py` (recorded video → overlay + CSV),
`scripts/sim_run.py` / `scripts/sim_drive.py` (simulator), `scripts/benchmark.py`
(controller tuning + held-out benchmark), `scripts/track_studio.py` (track generator,
editor, image import, feasibility checks; tracks in [`tracks/`](tracks/README.md), incl. the
class mat), `scripts/train_segmentation.py` + `scripts/real_frames.py` (M6 road
segmentation, real-frame annotation and evaluation), `scripts/train_driving.py` (M7 learned
controller: BC/DAgger + PPO), `scripts/stand_test.py` (car on a stand — only per `docs/HIL_STAND_PROCEDURE.md`).

## Documents
| Doc | Content |
|---|---|
| [docs/SRS.md](docs/SRS.md) | Software Requirements Specification |
| [docs/SIMULATOR_REVIEW.md](docs/SIMULATOR_REVIEW.md) | Simulator technical review |
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | Architecture, latency strategy, perception approach |
| [docs/HARDWARE_FACTS.md](docs/HARDWARE_FACTS.md) | Verified facts vs assumptions, protocol |
| [docs/TESTING_STRATEGY.md](docs/TESTING_STRATEGY.md) | Testing strategy |
| [docs/RISK_REGISTER.md](docs/RISK_REGISTER.md) | Risks |
| [docs/DEPENDENCIES.md](docs/DEPENDENCIES.md) | Dependency compatibility plan |
| [PROJECT_PLAN.md](PROJECT_PLAN.md) | Roadmap and milestones |
| [DECISIONS.md](DECISIONS.md) | Decision log |
| [REQUIREMENTS_TRACEABILITY.md](REQUIREMENTS_TRACEABILITY.md) | Assignment → evidence |
| [KNOWN_ISSUES.md](KNOWN_ISSUES.md) | Issues, missing materials |
| [docs/BENCHMARK_V1.md](docs/BENCHMARK_V1.md) | Classical controller benchmark (sim) |
| [docs/HIL_STAND_PROCEDURE.md](docs/HIL_STAND_PROCEDURE.md) | Stand-test procedure for the real car |

## Attribution
Hardware protocol knowledge derives from the instructor's reference implementation
[naomital/my-car-control](https://github.com/naomital/my-car-control). This repository is
licensed under Apache-2.0 (see `LICENSE`).
