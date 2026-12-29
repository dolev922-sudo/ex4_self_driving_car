# Autonomous Racing Lab — Ex4 "The Amazing Race"

Real-time autonomous control of a miniature FPV RC car (WLToys XK 6401 class) using only
its Wi-Fi camera feed.

## Problem definition
Given the live FPV video of a micro RC car, close a real-time control loop on a laptop
that drives the car around a printed track, completing as many valid laps as possible in
**60 seconds** without leaving the lane and without any human in the loop. Minimum pass:
one complete lap in under 60 s. The track may change, so the system must generalise to
unseen track shapes, colours and markings.

## Our best run
One full lap in **7.9 s** on the pink mat, driven by the car itself in Smart Turbo mode, seen from its own camera in real time:

![One autonomous lap from the car's camera: the yellow line is the detected centre of the lane](docs/media/best_lap.gif)

- **6 laps in 60 s, no human help and no safety stop:** 9.2, 8.9, 8.2, 8.1, 7.9 and 7.9 s. The car learns the track in the first two laps, then speeds up.
- About 16 m driven (estimated from the video). The lane was detected in 99.6 % of the frames.
- Yellow: the detected centre line. Wheel: 50 % is straight, above 50 % is right. Speed: throttle, 0-100 %.
- **Demo recording for the submission: [watch the video](https://drive.google.com/file/d/1_GL_Kd7Fmj8Xu2DMxrxnZCdL1eYa0N_D/view)** (this race, 60 s, real car, with the detection drawn on it).
- Race `20261227_192905_car`, data for every frame: [CSV](docs/media/races/20261227_192905.csv). Lap times are taken from the video (about ±0.3 s).

## Result
The car drives full autonomous laps on three real tracks, all well under 60 s:

| Track | Lap time | Laps in 60 s |
|---|---|---|
| Pink mat, easy layout (Smart Turbo) | ~8.0 s once learnt | 6 |
| White mat | 18.0–18.8 s | 3 |
| Pink mat with two U-turns | ~37 s from standing start | 1 (not reliable yet) |

How this was measured, its limits and what failed: **[docs/REPORT.md](docs/REPORT.md)**.

## Simulator and real car
The same program reads both: left the real car on the white mat (race `20261224_192121_car`), right our simulator on the same mat,
built from a photo of it. Top: straight; bottom: before a right bend. The simulator changes light and colour on purpose.

![Real car video and simulator with the detected lane centre in yellow](docs/media/real_vs_sim.jpg)

## Race recordings
CSV files (`time,frame,wheel,speed`, one row per video frame): [docs/media/races](docs/media/races).
The original and overlay videos of all six races are too large for Git: **[videos on Google Drive](https://drive.google.com/drive/folders/14e8BnKvNtXPw7anIDdMof6Q64QTWgRER?usp=drive_link)**.

## Scope
In scope:
- Live video from the car (RTSP) and UDP control with an independent safety supervisor.
- Lane detection without a fixed road colour; yellow centre line, wheel and speed on the video.
- A simulator that resembles the car and its camera, with generated, drawn and photographed tracks.
- Controller tuning, training experiments and benchmarks.
- Race recording: original video, overlay video, CSV `time,frame,wheel,speed`.
- A simple web app for phone and computer, served by the laptop.

Out of scope: reverse driving, obstacle avoidance, roads without visible boundaries, cloud services.

## Quick start (Windows)
```powershell
py -3.13 -m venv .venv
.venv\Scripts\python.exe -m pip install -e .[video,web,dev]
.venv\Scripts\python.exe scripts/live_server.py --sim
```
Open http://127.0.0.1:8000 and press Start. No car is needed.

## On a phone
<img src="docs/media/phone_app.jpg" width="260" alt="The web app on a phone: video, wheel and speed, E-STOP, Start and Stop">

Connect the phone to the same network as the laptop and start with:
```powershell
.venv\Scripts\python.exe scripts/live_server.py --sim --host 0.0.0.0
```
Open the address printed in the terminal (it contains an access code) in the phone's browser; replace `<laptop-ip>` with the
laptop's IPv4 address (run `ipconfig`). Nothing to install.
With the real car the laptop is on the car's Wi-Fi, so it needs a second connection (for example a cable) to the phone's network;
this combination was not tested. The laptop's own browser always works.

## Driving the real car
Connect the laptop to the car's Wi-Fi, put the car on the track between the lines, keep the area clear, then:
```powershell
.venv\Scripts\python.exe scripts/live_server.py --car --i-confirm-safe-environment
```
Confirm in the terminal, open http://127.0.0.1:8000, choose Normal, Turbo or Smart Turbo and press Start. **Space = E-STOP.**
Settings for the other tracks: [configs/profiles/README.md](configs/profiles/README.md).
Each race is saved in `recordings/races/`. First time with a car: [docs/HIL_STAND_PROCEDURE.md](docs/HIL_STAND_PROCEDURE.md).

## Other tools
| Command | Purpose |
|---|---|
| `scripts/process_video.py <video>` | Overlay and CSV for a recorded video |
| `scripts/sim_run.py`, `scripts/sim_drive.py` | Simulator: batch runs / by hand |
| `scripts/benchmark.py` | Tune and compare controllers |
| `scripts/export_race.py <race id>` | Copy a race for handing in |
| `scripts/train_driving.py`, `scripts/train_segmentation.py` | Training experiments (not used for driving) |
| `python -m pytest -q` | All tests |

## Documents
| Doc | Content |
|---|---|
| [docs/REPORT.md](docs/REPORT.md) | **Results report** |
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
