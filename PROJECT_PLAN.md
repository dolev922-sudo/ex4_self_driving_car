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

## Extension: Draw-and-Drive (plan approved by the owner 2026-12-27)

Design: `docs/EXT_DRAW_AND_DRIVE.md`. Decisions: D-066 to D-068. Status tags: [V] VERIFIED, [P] PROVISIONAL,
[A] ASSUMPTION, [U] UNKNOWN; the acceptance limits are targets we chose, so all are [A] until met.
One stage at a time; each ends with tests, docs, a status update and a stop for approval. The lane-following code and its
profiles stay unchanged, and the full existing test suite must stay green in every stage.

| Stage | What | Needs | Moves the car? |
|---|---|---|---|
| E0 | Design and plan - **approved** | - | no |
| E1 | Draw, feasibility, fix, simulated preview - **accepted (owner, 2026-12-27)** | nothing | no |
| E2 | Overhead camera, floor calibration, car tracking | Galaxy S24 Ultra over USB, mount, roof card, marked floor area | by hand only |
| E3 | Follow a path in the simulator through a synthetic overhead camera - **delivered 2026-12-27, awaiting owner review** | nothing | no |
| E4 | Real driving, slow, on the floor | E2 + E3 passed, owner approval for each test | **yes** |
| E5 | Change the path while driving | E4 passed; simulator first | yes, after approval |
| E6 | Obstacles (bonus) | E5 | yes, after approval |

E3 does not depend on E2, so it can run first if the camera is late.

### E1 - Draw, feasibility, fix and preview (simulation only)
**Build:** open path class; feasibility checker (speed-dependent radius per side, steering lag, swept body, start pose, board);
speed plan and time; "Fix it"; click a target; simulated drive with the measured model and lag; the Draw & Drive page on a plain
board image; profile `draw_drive.json`.
**Tests:** known answers (left and right circles just above and below each limit, S-bend, start heading off, body over the edge while the
path is inside); minimum radius equals the simulated car's steady circle within 3 %; JSON-safe reports; web API; browser test on desktop
and phone size (draw, colours, reason text, Fix it, preview).
**Accept when:**
- Every known-answer case gets the right colour and reason.
- On 200 random held-out paths: no path that fails the nominal simulated drive is shown green.
- Fix it: >= 90 % of moderately infeasible drawings end non-red, with the largest shift shown; the rest say why not.
- Quick check <= 100 ms and simulated check <= 500 ms (95 % of cases, on the laptop).

**Result (2026-12-27, simulator only, `scripts/draw_eval.py --n 200 --seed 9000`, seeds not used while developing): all met.** Numbers in PROJECT_STATUS.

### E2 - Overhead camera, calibration and tracking (car moved by hand, motor never commanded)
**First:** compare webcam apps over USB (latency, frame rate, focus and exposure lock); installs only with owner approval.
**Build:** USB camera source; latency measurement; calibration wizard with a check point; marker tracker (ArUco and dots); trail on the page.
This stage has no connection to the car's control channel.
**Tests:** synthetic images with known pose (tilt, noise, blur, marker height); homography round trip; camera-moved detection; recorded hand-moved clip replayed.
**Accept when (measured, logged under `recordings/overhead/`):**
- Board check points: error <= 5 mm median, <= 10 mm maximum (at least 8 points).
- Car placed at 10 or more ruler-marked poses: position <= 5 mm median, heading <= 2 deg median and <= 4 deg for 95 %.
- >= 25 poses per second; car found in >= 99 % of frames when moved by hand at up to 0.3 m/s.
- Overhead latency measured (median and 95 %, >= 50 samples). Above 250 ms for 95 %: change the camera before E4.
- One default marker type chosen from this data.

### E3 - Follow a drawn path in the simulator (synthetic overhead camera)
**Build:** synthetic overhead camera; pose predictor; path follower; `DrawSession` with all stop rules; FPV check; `--sim --draw`; recording.
**Tests:** predictor against the true simulated pose (test code only); follower on straight, arcs, S-bend, self-crossing path; no-privileged-access test
extended to the new packages; mock car end to end over UDP. Fault injection: pose lost, frozen camera, pose jump, camera moved, FPV blocked, FPV video
lost, car stuck, control thread stopped, page closed, E-STOP.
**Accept when:**
- 50 held-out green paths with latency 0.15-0.35 s, varied car and noise: >= 95 % finish, largest path error <= 30 mm, no body corner off the board.
- Every injected fault ends in a latched stop within its limit, and nothing restarts without Acknowledge + Start.
- Control loop >= 25 Hz with both videos and the page open.

**Result (2026-12-27, simulator only, `scripts/drive_eval.py --n 50 --seed 7000`, seeds not used while developing): all met.** Numbers in PROJECT_STATUS.

### E4 - Real driving, slow floor tests (owner approval and safe-environment confirmation for EACH step)
Procedure with checklist to be written before the first run (`docs/HIL_DRAW_PROCEDURE.md`). Throttle cap and v_cap as in the design; first at 0.12 m/s [P].
1. **Stand, wheels off the ground:** steering direction right; cover the marker -> stop; E-STOP; page closed.
2. **Stopping:** short straight runs; measure rolling distance after a normal stop and after covering the marker (>= 5 each).
3. **Turning:** steady circles left and right at two or three speeds, on the floor that will be used, measured by the overhead camera. Update the vehicle model and
   HARDWARE_FACTS. This is a new measurement because the existing one has a single speed per side.
4. **Paths:** straight, right arc, left arc, S-bend, one owner-drawn path; three runs each.

**Accept when:** all stop tests pass first; 15 of 15 path runs end without leaving the board, or with a correct safety stop that is explained;
largest path error <= 30 mm and end error <= 30 mm (median over runs); real drives compared with their previews. Results reported as measured, also if missed.

### E5 - Change the path while driving
**Build:** edits ahead of the splice point, plan versions, "Cancel path".
**Tests (simulator first):** 200 random edits while driving: no jump in the command beyond the normal rate limit, a red or outdated edit never replaces the plan,
cancel always stops. **Accept when:** the simulator passes, then 5 owner-approved real edits without leaving the board.

### E6 - Obstacles (bonus)
**Build:** anything that differs from the learned board and is not the car becomes an obstacle, grown by body and margin; planning around it; an obstacle that
appears on the path ahead stops the car first, then a new path is offered. **Accept when:** objects of 3 cm or more are found in >= 95 % of
test images with <= 1 false object per minute, 20 of 20 simulated runs avoid them, then owner-approved real runs with soft objects.
