# Project Plan — Autonomous Racing Lab (Ex4)

Status: **AI work (M6/M7) frozen by owner (D-030), focus is M9 physical laps; M1–M8 merged to main (`7b2301f`); M8 web app delivered (awaiting owner approval); M1–M7 merged to main (PR #3); M6 + M7 delivered (M6 real-frame metric needs owner labels); M1 stand tests done (2026-12-17); M2 overlays awaiting review; physical laps pending (M9).** Every milestone ends with tests,
documentation updates, a commit and a stop for owner approval.

## Priority classes

- **P0 – needed to pass** (assignment "must" + minimum physical lap)
- **P1 – strongly recommended** (robustness for an unknown track, competitive laps)
- **P2 – advanced extensions** (only after P0 is safe)

| Area | P0 | P1 | P2 |
|---|---|---|---|
| Comms & latency | protocol, heartbeat, safety, latency measurement | low-latency backend, NVDEC eval | latency compensation model |
| Video overlay | classical centerline + Wheel/Speed overlay + per-frame CSV | confidence overlay | — |
| Simulation | planar-world sim, kinematic model, camera artefacts, lap counter | dynamic model, domain randomisation | PyBullet backend |
| Control | Pure Pursuit (+ speed planner) | PID, MPC, Optuna tuning | Hybrid AI (BC + PPO, residual) |
| Perception | colour-agnostic classical + tracking | neural U-Net + hybrid | real-image domain adaptation |
| Tracks | procedural generator | manual editor | image import |
| Training/benchmark | Optuna tuning + scenario benchmark (counts as "training mechanism") | segmentation training | IL/RL curriculum |
| Web app | Live Race page (video, overlay, start, E-stop, status) + manual joystick | Simple/Advanced, calibration wizard, history | full studios, training dashboard |
| Docs | README, SRS, review, testing, report, demo recording | Hebrew guide | full developer/API docs |

## Milestones (order as specified, with notes)

| # | Milestone | Key outputs | Exit criteria |
|---|---|---|---|
| 0 | Research & planning | this plan, SRS, review, registers | owner approval |
| 1 | Hardware comms & latency | `racelab.hardware` (codec, heartbeat sink, mock car), RTSP backends + glass-to-glass tool, safety supervisor v1, differential UDP test tool, CLI drive test | unit tests green; mock HIL green; **owner-run** stand tests: packets move wheels, failsafe behaviour recorded, latency table per backend. Follow-up (2026-12-21, not yet run): UDP vs TCP, decoder threading, display decoupled from control, NVDEC measure-only, read-only check for a second RTSP stream (ARCHITECTURE §5) |
| 2 | Recorded video processing | file source (PTS), classical perception, Pure-Pursuit recommendation, overlay MP4 + CSV | runs on supplied real track videos at ≥20 FPS; overlay reviewed by owner; CSV rows == frames |
| 3 | Simulation | vehicle model, planar renderer, camera artefacts, procedural tracks, lap counter, headless + interactive | sim frame visually comparable to real; 1000+ FPS headless measured or explained |
| 4 | Classical driving | PID, Pure Pursuit, MPC, speed planner, benchmark v1, minimal web Live page | ≥95 % clean races on held-out sim suite for best controller (or honest result); early physical low-speed baseline if approved |
| 5 | Track Studio | advanced generator, editor, image import | tracks round-trip save/load; feasibility checks tested |
| 6 | Perception AI | synthetic dataset, annotation workflow, U-Net, hybrid | IoU/centerline error on real held-out frames vs classical |
| 7 | Driving AI | expert data, BC, PPO, curriculum, DR, model registry | fair benchmark vs classical; deploy only if better under ranking policy |
| 8 | Web application | Simple/Advanced, all modules, joystick, dashboards | Playwright smoke tests on desktop + phone viewport |
| 9 | Sim-to-real | calibration, low-speed tests, controller selection, recorded races | ≥1 recorded valid lap < 60 s (physical, observed) |
| 10 | Final delivery | report, traceability, demo plan, Hebrew guide | all P0 rows of traceability have evidence |

**Recommended adjustment (needs approval):** run a *thin vertical slice* early — after
M4, do a low-speed physical lap with the classical pipeline (part of M9's ladder) before
starting M5–M7, so the pass criterion is secured first.

## Acceptance

Primary (physical): ≥1 valid autonomous lap < 60 s, no lane departure, no human
steering/throttle, real FPV input, full recording (original, overlay, CSV, metadata).
Engineering targets: SRS §5. Failing targets are reported with measured values.

## Benchmark & controller ranking policy (deterministic)

Lexicographic over held-out suite: (1) zero safety violations, (2) lane-retention rate,
(3) first-lap success rate, (4) mean valid laps / 60 s, (5) mean best lap time,
(6) deadline-miss rate. Ties → simpler controller (PP < PID < MPC < AI).

## Calibration plan (owner measurements needed)

1. Confirm geometry table (mm values) — ruler/caliper.
2. Track widths, mass (kitchen scale ±1 g).
3. Steering sweep raw 0–255 step 8 on a stand; top-down phone photo per step; angle
   extracted by the calibration tool → monotone piecewise map, dead-band, limits.
4. Turning circles at low throttle for ~5 steering values each side → radius, verifies
   the map under load.
5. Throttle: straight runs over a 1 m tape mark per throttle step (phone video at known
   FPS) → speed map, dead-zone, acceleration.
6. Camera: checkerboard (printed) → intrinsics/distortion (fisheye model); mount
   pose from a known floor pattern.
   Status 2026-12-23: intrinsics done (laptop-screen checkerboard, D-056); mount pose = part B.
   Future option: active-target calibration on the laptop screen laid flat (the screen shows
   lines/dots at known positions; the tool detects them and solves the pose) as a "recalibrate in
   one click" tool — only if the laptop opens to 180° and the patterns stay visible at the
   camera's grazing angle; risk: wheel pressure on the LCD.
7. Latency: glass-to-glass tool; actuator latency via screen flash + wheel in same
   phone slow-motion video.
