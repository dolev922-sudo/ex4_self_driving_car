# Project Status

## ▶ Handoff — start here (2026-12-23, end of a long local session)
**Goal now:** one valid autonomous physical lap on the owner's **new, easier track** (pink mat, black
edge lines, black dashed centre line, pink margin outside the lines, road ~21 cm in model units).
**Last live command (best so far, all options opt-in, defaults unchanged):**
```
echo CAR | .venv\Scripts\python.exe -u scripts/live_server.py --car --i-confirm-safe-environment --profile configs/profiles/pink_v2.json --det-param line_walls=1 --det-param region_max_z_m=0.30 --det-param dash_track=1 --det-param dash_link_dir_weight=0.85 --det-param dash_similar_len=0 --det-param dash_max_bend_deg=40 --det-param dash_split=1
```
**Runs on the new track (recordings/races/):**
- `20261223_172348_car` (defaults): 2.5 s. Road region leaked past the right edge line (pink margin
  = road colour, KI-50) → centre biased right → off the mat.
- `20261223_173131_car` (line walls + dash track, chain weight 0.85 / similar 1.8 / bend 30): 11.5 s,
  straight + first right turn OK; in a left bend (~6–7 s) the path jumped to a far part of the track,
  the car crossed out and drove on the outer pink margin, then off the mat.
**Found after run 2 (D-057, not yet tested live):** the dash tracker missed most dashes because far
dashes merge into one long blob in the image (rejected as "too long"). `dash_split=1` re-thresholds
such blobs into dashes; with `dash_similar_len=0`, `dash_max_bend_deg=40` the chain is found in
230/340 recorded frames (was 113/340). **Next:** live run 3 with the command above; then analyse the
left-bend jump (path takes a far road segment) frame by frame.
**Open decisions:** D-056 calibrated lens + pose (Proposed; needs a replay comparison before adoption).
**Helper scripts** (scratch, not in the repo): an arm/watch/disarm script and an MJPEG frame grabber;
re-create if needed (arm = POST /api/arm {"confirm": true}; status = GET /api/status; disarm = POST
/api/disarm; frames = GET /video.mjpg). Safety rules in CLAUDE.md still apply (no car movement
without the owner's go-ahead; "עצור" = POST /api/estop).

| Milestone | State | Date |
|---|---|---|
| M0 Research & planning | ✅ approved (owner started M1) | 2026-12-15 |
| M1 Hardware comms & latency | ✅ stand tests done by the owner 2026-12-17 (link, failsafe, latency, steering range, throttle threshold) | 2026-12-17 |
| M2 Recorded video processing | ✅ delivered — **awaiting owner review of the overlay videos** | 2026-12-16 |
| M3 Simulation | ✅ approved (owner started M4) | 2026-12-16 |
| M4 Classical driving | ✅ delivered — **awaiting owner approval** (sim target 95 % not met: 94 %) | 2026-12-16 |
| M5 Track Studio | ✅ delivered — **awaiting owner approval** (class mat traced; image import fails on the class photo, KI-26) | 2026-12-18 |
| M6 Perception AI | 🧊 frozen by owner (D-030); delivered, synthetic-only U-Net does not transfer to the real mat (KI-29); real-frame metric needs owner labels (KI-30) | 2026-12-18 |
| M7 Driving AI | 🧊 frozen by owner (D-030); delivered, learned controller faster but 92 % vs 94 % clean → not deployed (KI-32) | 2026-12-18 |
| M8 Web application | ✅ delivered — **awaiting owner approval**; Playwright smoke tests pass on desktop + phone (sim); not yet tried on a real phone or with the real car | 2026-12-18 |
| R1 Recovery | 🟥 opened 2026-12-22: one valid physical lap < 60 s (docs/RECOVERY_PLAN.md). P0-P7 delivered (P5/P6 opt-in, D-053) · AI + MPC frozen (D-047) · arc controller evaluated 2026-12-23: **not adopted** (D-054, Proposed) · lane memory (owner idea) evaluated: **not adopted**, opt-in (D-055) · lens + mount pose calibrated (D-056 Proposed: h 29.6 mm, pitch 5.5°, horizon 0.573 H; defaults unchanged; 0.65 factor is not present on the pink mat) | 2026-12-23 |
| M9–M10 | 🟨 M9 started 2026-12-21: real-scale fix (road 0.12-0.16 m measured, D-031), re-tune + benchmark v2 (Pure Pursuit 92 % clean, sim); owner drove the hairpin by hand (slow, full lock) → corner mode (D-032): class mat 2 clean laps ~25 s in sim (nominal car); success depends on the real steering lock → **measure the lock in degrees, then first slow autonomous run on the mat** | 2026-12-21 |

## R1 arc evaluation (2026-12-23, local session, evaluation only — D-054 Proposed)
No default changed, no physical run. Pure Pursuit = current pink_v2 settings.

| Check | Pure Pursuit | arc |
|---|---|---|
| Pink sim, `--live-config`, 10 seeds: valid laps | 0/10 | 0/10 |
| ... clean distance to 1st departure (median, lap 2.96 m) | 0.64 m (v 0.42) / 0.65 m (v 0.10) | 0.62 m / 0.70 m (+clearance x3) |
| Manual-lap replay: side agrees with the human (full-lock frames) | 45 % | 19 % |
| Manual-lap replay: latched LOST (re-armed for the diagnostic) | 0 | 37 |
| Run 7 U-turn (frames 166-208), needed full right | +1.00 (commit) | +0.20..+0.40 |
| Class mat sim, 4 seeds: valid laps | 3/4 (22.2-22.4 s) | 0/4 (1 lap with 2 departures) |
| Held-out 50 (no tuning, includes random style): clean races | 92 % | 62 % |
| Narrow (width 0.10) | not run | not run |
| Control time per frame on real frames, median / p95 / max | 0.4-0.8 / 1.1 / 8 ms | 3-5.5 / 6.8 / 13.7 ms |

- The benchmark ranking put arc first only through lane retention (96 vs 94 %); clean races and
  laps are much worse.
- Also measured: FSM opt-in (D-053) at 0.10 m/s, 10 seeds: no departure before ~0.70-0.78 m, then 1.
- Not tested: physical car; narrow scenario; arc gains are untuned defaults (one variant with
  clearance x3); run 9 wrong-side point (frame not identified) and run 10 stall (open-loop replay
  cannot show motion; arc's 0.5 crawl floor is a design choice, not a result).
- Open: the real blocker remains the road region inside the U-turns (D-053), for every controller.

## M8 summary (2026-12-18, local session)

M1–M7 were merged into `main` (PR #3, merge commit `6b143ce`) at the owner's request
before M8 was committed; M8 followed in merge commit `7b2301f` (2026-12-18).

Owner decision 2026-12-18 (D-030): AI work (M6/M7) is frozen; the next focus is M9,
physical laps on the mat with classical perception + PID/MPC.

### Delivered
- **One app, four pages with shared navigation:** Live (`/`), Dashboard (`/dashboard`),
  Tracks (`/studio`, M5) and Label (`/annotate`, M6), all from `scripts/live_server.py`.
- **Live page, Simple / Advanced view** (remembered per browser):
  - Simple (default, phone-first): video, large E-STOP, Start/Stop, Autonomous/Manual,
    big wheel / speed / laps / last lap tiles, the joystick in manual mode.
  - Advanced: controller (incl. `learned (experimental)` when started with `--learned`),
    perception (classical / hybrid / neural), sim restart / new track, full telemetry,
    30 s live chart of steering / throttle / confidence, link to the last race.
  - Errors show in the page instead of `alert()`; a lost WebSocket shows "disconnected".
- **Phone joystick with dead-man:** throttle only while a finger is on the pad;
  release, pointer cancel, page hidden or window blur → throttle 0 at once; the server
  also drops manual throttle after 0.3 s without messages and on WebSocket close. In
  manual mode on a phone the video, E-STOP, Start/Stop and the joystick fit one screen.
- **Per-race experiment directory** (`recordings/races/<stamp>_<plant>/`, FR-09/FR-24):
  written automatically for every ARMED period: `race.csv` (assignment format
  `time,frame,wheel,speed`, one row per frame), `telemetry.csv`, `meta.json` (plant,
  controller spec, perception, session config, camera, git revision, start/end, laps, end
  state, dropped frames), `original.mp4` + `overlay.mp4` (H.264 via PyAV so they play in the
  browser). Writer thread behind a bounded queue (120 frames); drops are counted, never
  silent. `--no-record` turns it off.
- **Dashboard:** Races (list, chart, files, video), Benchmarks (all `recordings/benchmark`
  runs with the ranking table, best in green), Models (model cards with their validation
  status), System (Python / torch / GPU, profile value statuses, controllers, tracks).
  Read-only; ids and file names are whitelisted.
- **Phone access on the LAN:** `--host 0.0.0.0` prints a session token; every
  state-changing request and the joystick need it (cookie set by opening `/?token=...`
  once). E-STOP never needs it (D-028). Localhost use is unchanged (no token).

### Checks
| Check | Result |
|---|---|
| Playwright smoke tests (`pytest -m e2e`, installed Chrome, headless) | **10/10 pass**: Start → E-STOP → Acknowledge on desktop (1280×800) and phone (390×844, touch); Space = E-STOP; Simple/Advanced toggle; phone joystick dead-man (held throttle 0.6 → 0 after release); E-STOP and joystick inside the phone screen; dashboard tabs + recorded race; navigation across all four pages; no console errors |
| Browser check (in-app browser, sim) | phone layout; 20 s manual race recorded: 400 frames, 0 dropped, overlay video plays in the browser |
| Unit / API tests | 265 passed (13 new web-app tests + 10 e2e) |

Not checked: a real phone on the LAN, and the Live page with the real car (needs the
owner; M9).

## M7 summary (2026-12-18, local session)

### Delivered
- `controllers/learned.py` — learned steering law (2x64 tanh MLP, numpy inference) inside
  the shared M4 pipeline: same inputs as PID/MPC (perceived path, confidence, own command
  history), same gates, latency compensation, speed planner and rate limits; outputs
  steering + speed factor 0.6-1.4 (D-027).
- `training/driving_env.py` — camera-less `PathEnv` (~600-900 decisions/s/core): path made
  from the track and corrupted like the detector output (quadratic fit, delivered late,
  bias/noise/range/dropouts), car/latency randomisation as in the benchmark, curriculum
  stages easy/full/hard. Training tracks: seeds ≥ 500 000, never the class mat.
- `training/driving.py` + `scripts/train_driving.py` — expert data (tuned MPC) → BC →
  DAgger (4 iterations) → PPO (60 iterations, easy→full→hard), parallel rollouts;
  model registry `models/driving/*.npz` + JSON model card (local).
- `benchmark.py --learned <npz>` — fair comparison on the rendered held-out suite with real
  perception in the loop (never tuned on it).

Bug found on the way: the first `PathEnv` handed the controllers the raw centreline
through hairpins (not a function of z); MPC then failed 14/20 episodes while it was fine in
the full simulator. The env now mimics the detector (monotone z, max centre step,
quadratic fit); afterwards all classical controllers behave as in the full simulator.

### Results (SIM ONLY, 2026-12-18)
| Check | Result |
|---|---|
| PathEnv "full" stage, 70 episodes (deterministic) | MPC expert 0 % off-road, 0.264 m/s; BC/DAgger 0 %, 0.263 m/s; **after PPO 0 %, 0.292 m/s** |
| Held-out benchmark, 50 rendered scenarios (seeds 10000-10049) | PID 94 % clean, 3.64 laps/60 s; MPC 94 %, 3.56; **learned 92 %, 3.92 laps/60 s, best lap 13.24 s, first lap 100 %**; 0 safety violations for all |
| Class mat, 20 randomised scenarios (unseen track) | MPC 75 % clean; **learned 60 %** (1.05 laps/60 s, best 29.7 s); PID 40 % |

Ranking policy (safety → lane retention → clean races → laps): **PID stays the default**
(class mat: MPC). The learned controller is faster but leaves the road more often, so it
is **not deployed**. Training wall time ~15 min (14 CPU workers).

## M6 summary (2026-12-18, local session)

### Delivered
- `datasets/synth.py` — endless synthetic road-segmentation data from the M3 renderer with
  pixel-exact labels (same lookup maps, `FpvRenderer.maps`), domain randomisation (tracks
  incl. Studio families and the scaled class mat, random / printed-mat colours, camera
  height/FOV/horizon/roll, exposure, noise, blur, JPEG, shadows, glare, verge clutter and
  road markings, room backdrops; optionally the upper 40 % of the class videos).
- `training/segmentation.py` + `scripts/train_segmentation.py` — U-Net (1.94 M params,
  plain PyTorch 2.14.1+cu130), Dice+BCE, AMP on the RTX 4070, model card JSON.
- `perception/neural.py` — `RoadSegmenter` (CUDA/CPU) and `NeuralLaneDetector`
  (`neural` / `hybrid`) reusing the M2 geometry and tracking (D-026); torch imported lazily.
- Annotation workflow: `datasets/real.py` (frame extraction, polygon annotations, masks,
  clip splits), `/annotate` page (`scripts/real_frames.py annotate`, port 8002; polygon
  add/subtract, undo, model proposal, draft/done), `real_frames.py eval` (IoU image + BEV,
  centreline error) and `proxy` (label-free). 59 real frames extracted (1/s, both videos).
- `sim_run.py --perception classical|neural|hybrid`.

Bugs found on the way: (1) every DataLoader batch was one scene → skewed BatchNorm, val
IoU erratic 0.60-0.82 (model discarded); fixed with a shuffle buffer. (2) Out of memory
with a float buffer and 12 workers (fixed: uint8 buffer).

### Results (2026-12-18)
| Check | Result |
|---|---|
| Synthetic validation (512 frames, disjoint seed) | IoU **0.974** (final model, with mat clutter) |
| Inference | ~12 ms per frame incl. resize on the RTX 4070 (classical 4.4 ms) |
| Real videos, label-free proxy (712 + 736 frames) | valid estimates: classical 89 % / 89 %, **neural 70 % / 72 %**, hybrid 90 % / 92 %; jumps > 3 cm at 20 cm: 77/71, 130/149, 74/78 |
| Real frames, visual check (12 frames) | network marks much of the printed verge as road and parts of the dark asphalt as not road → **sim-to-real gap** (KI-29) |
| Closed loop, sim, 10 random-colour tracks, PID, latency 0.15 | classical 10/10, neural 10/10, hybrid 10/10 clean (test does not separate them) |
| Real held-out IoU / centreline error (exit criterion) | **not measured** — no owner labels yet (KI-30) |

Conclusion: the pipeline (data, training, detector, annotation, evaluation) works, but a
network trained on synthetic data only is worse than the classical detector on the real
mat; the classical detector stays the default. Next: owner annotates ~40 frames of one
clip (`/annotate`), fine-tune on that clip, evaluate on the other clip.

### Tests
`tests/test_perception_ai.py` (25) and `tests/test_driving_ai.py` (13). Full suite: **242 passed**.

## M5 summary (2026-12-18, local session)

### Delivered
- `track_studio/spec.py` — `TrackSpec`: closed centripetal Catmull-Rom through control
  points, width, style, provenance; JSON schema v2 (superset of the sim's v1 file, so
  `Track.load` reads it); reverse / set start / recentre (D-022).
- `track_studio/feasibility.py` — checks from `VehicleParams` (no hard-coded limits):
  per-side turn radius, road overlap, neighbour clearance, width, mat size, length,
  curvature rate vs servo slew, start straight; each with value, limit and location.
- `track_studio/generator.py` — families `fourier`, `blob`, `fillet` (straights + arcs),
  difficulty 0–1, direction, random colours; rejection until feasible for a given car.
- `track_studio/image_import.py` — top-down image → spec (colour-agnostic constant-width
  ring, line merging, scale from m/px or road width) (D-023).
- Web: `/studio` editor (drag / add / delete points, undo, zoom/pan, generate, import,
  what-if car limits, feasibility list with locations, FPV preview from the sim renderer,
  save / open / delete / download). Standalone `scripts/track_studio.py` (port 8001) and
  inside the Live server. `--track-file` for `sim_run.py`, `live_server.py`, `benchmark.py`.
- **Class mat** (owner request): traced from the top-down photo in the assignment PDF →
  `tracks/class_mat.json` (`scripts/make_class_mat_track.py`, D-024). Automatic import
  fails on that photo (road = mat-border colour, KI-26), so it was traced by hand as
  straights + arcs and checked by overlay. Scale PROVISIONAL (road 0.27 m = 48 px).

### Results (SIM ONLY, measured 2026-12-18)
| Check | Result |
|---|---|
| Image import on rendered mats (5 colour schemes, 4 mm/px) | centreline mean error ≤ 3.4 mm, max ≤ 9.6 mm; width within ±13 % |
| Generator (3 families × 3 difficulties) | all feasible, deterministic; fillet/fourier ≤ 20 attempts, blob mean ~7 |
| Class mat geometry | length 8.90 m; tightest turns R ≈ 0.10 m (left) / 0.126 m (right); parallel roads 0.29 m apart |
| Class mat, nominal sim car, latency 0.15 s | PID 2 clean laps 26.9 / 26.8 s; MPC 28.3 / 27.9 s; Pure Pursuit departs in lap 1 |
| Class mat, 20 randomised scenarios (car ±, latency 0.08–0.30 s, colours, start) | MPC 75 % clean (best lap ~31.8 s), PID 40 %, PP 0 %; 0 safety violations |

The class mat is much harder than the procedural suite (tight U-turns, neighbouring
roads). Part of the randomised failures are geometric: a car with 20° steering has
R_min 0.114 m > the mat's 0.10 m turns. Controllers were tuned on procedural tracks only;
tuning for the class mat is M9 work. Real steering angles and the real road width decide
feasibility (KI-27).

### Tests
`tests/test_track_studio.py` (41): spline, save/load round-trip, v1 compatibility,
invalid specs, reverse/start, per-side radius with an 8° left lock, overlap, width, mat
size, generators (all families/difficulties, deterministic, direction, car limits,
failure), image import (rendered mats, drawing, seed pixel, scale sources, rejection),
class-mat file, web API (generate/build/save/overwrite/list/load/delete, bad input, path
names, size limits, import, FPV), Studio inside the Live app. Full suite: **204 passed**.
Browser check (Track Studio): class mat opens, generate, drag a point (length 4.27 → 4.54 m),
Ctrl+Z restores, feasibility list and FPV preview render; no console errors after the fix
below.

Bug found and fixed in the browser check: feasibility values were numpy scalars →
FastAPI returned 500. `Check` now stores plain Python types (covered by
`test_report_is_json_safe` and the API tests).

## M1 physical stand tests (run by the owner, offline, 2026-12-17)

Logs: `recordings/stand_tests/20261217_*.json`, `recordings/latency/*_20261217_*.json` (local).

| Test | Result | Status |
|---|---|---|
| `diff` | A instructor baseline ✔, B without RTSP ✔, D 50 Hz ✔ → a continuous stream works, RTSP not needed for control, route source 172.16.11.2. C (5 drive packets = 0.25 s, then stop): answered ✘ but the owner says a brief twitch may have been missed → **inconclusive** | A/B/D VERIFIED-USER; C UNKNOWN |
| `failsafe` | wheels stopped ≈ 1.1 s after transmission stopped (single trial, by eye) | VERIFIED-USER |
| video FPS (PyAV) | 25.0 FPS, interval σ 15.6 ms, max 82 ms, open 3.3 s | VERIFIED |
| glass-to-glass (PyAV), 3 runs | median ≈ 146 ms, p95 ≈ 177 ms (69 plausible samples; per-run medians 147.5 / 144.5 / 148.4) — far below the ~1 s seen with the instructor code (KI-2). Second-session artefacts of ~3.3 s traced to auto-exposure + matcher bug, fixed (KI-25) | VERIFIED |
| `steer-sweep` (re-run, structured prompts) | wheels react between raw ≈ 60 and ≈ 204, saturated at ≤ 56 and ≥ 208; 64–96 "straight-ish", 112+ "right"; the step 128 → 136 did not move (owner confirmed — coarse/flat servo step, so the raw→angle curve is not strictly monotone per 8 counts) → left travel ≈ 40 counts vs right ≈ 104 (H-STEER-1 consistent). First run (accidental "v") discarded | VERIFIED-USER (±8 counts; centre and angles still PROVISIONAL) |
| `throttle-steps` (re-run) | 129 still, **130 spins** (wheels unloaded) | VERIFIED-USER |

`stand_test.py` prompts are now structured (steer: moved y/n + l/s/r; throttle: spinning
y/n); answers are validated and stored as fields in the JSON log (compact `yl` accepted).

Calibration profile updated: steering end points 64 / 200 (was the instructor clamp
64 / 192), centre 100 unchanged (PROVISIONAL); stand throttle threshold 130 recorded. With
the current throttle map (0 → 128, 1 → 138) normalized throttle < 0.2 does not move the
wheels; the controllers' nominal dead-zone (0.08) stays an ASSUMPTION until a floor test
measures the loaded threshold (KI-22).

Consequences: controller/live default latency estimate changed 0.10 → 0.15 s (measured);
0.15 s lies inside the benchmark range (0.08–0.30 s). With a 1.1 s firmware failsafe a
Wi-Fi drop lets the car coast ~0.3 m at 0.3 m/s → first physical laps stay slow.

## M4 summary (2026-12-16, local session)

### Delivered
- `controllers/base.py` — shared pipeline (D-019): confidence gate + 0.35 s blind hold,
  latency compensation by dead-reckoning the controller's own commands, speed planner
  (curvature, braking, confidence, latency cap), command mapping, rate limits.
- `controllers/classical.py` — Pure Pursuit (speed-scheduled lookahead), PID (preview
  error + heading + curvature feed-forward), linear MPC on path-error dynamics (QP in
  closed form, steering-rate penalty). Tuned configs in `configs/controllers/`.
- `benchmark/` + `scripts/benchmark.py` — randomized tuning / held-out suites (disjoint
  seeds), lexicographic ranking, random-search tuner, parallel evaluation (D-020).
- `live/` + `web/` + `scripts/live_server.py` — minimal **Live page** (FastAPI, MJPEG,
  WebSocket): video + overlay, E-STOP (button / Space), Start/Stop, Acknowledge,
  autonomous/manual, controller select, joystick (pad or W/A/S/D, 0.3 s release),
  telemetry. Sim plant or real car plant (video thread + M1 heartbeat). Real car needs
  `--car --i-confirm-safe-environment`, typing `CAR`, and a page confirmation; starts
  DISARMED (D-021). Checked in the browser (sim): start → drive → Space E-STOP latched →
  Acknowledge → DISARMED; no console errors.
- Web deps installed in `.venv` (fastapi 0.168.1, uvicorn 0.58.0, websockets 17.4,
  httpx 0.29.0); `pyproject` extra `web`.

### Results (sim only, measured; details `docs/BENCHMARK_V1.md`)
| rank | controller | safety viol. | lane retention | clean races | first-lap success | valid laps / 60 s | mean best lap (s) | deadline miss |
|---|---|---|---|---|---|---|---|---|
| 1 | pid | 0 | 94.0 % | 94.0 % | 98.0 % | 3.64 | 13.84 | 0.03 % |
| 2 | mpc | 0 | 94.0 % | 94.0 % | 98.0 % | 3.56 | 14.45 | 0.03 % |
| 3 | pure_pursuit | 0 | 86.0 % | 86.0 % | 96.0 % | 3.74 | 14.12 | 0.03 % |

**Exit criterion (≥ 95 % clean races, best controller): not met — 94.0 % (PID).**
All PID/MPC failures are random-colour mats where perception confidence drops (KI-18).
Early physical low-speed baseline: not run (laptop not on the car Wi-Fi; M1 stand tests
come first).

### Tests
`python -m pytest -q` → **162 passed** (35 new: controller signs/curves/speed/latency
cap/dead reckoning/compensation/hold-lost/NaN/rate limits; suite determinism and
disjointness; ranking policy; short race; live session on the sim (drive, E-stop latch,
manual timeout, controller switch); car plant end-to-end on the mock car over UDP
(DISARMED = stop, manual throttle clamped to 0.3, E-stop → stop); web API + WebSocket;
real-car arm needs confirmation).

## M3 summary (2026-12-16, local session)

### Delivered (`src/racelab/simulation/`)
- `track.py` — centreline track model (arc length, curvature, projection, save/load),
  Fourier procedural generator with min-radius / self-clearance rejection, oval, random
  mat styles (`TrackStyle.random`, NFR-08).
- `vehicle.py` — kinematic bicycle at the rear axle; servo lag + rate limit, throttle
  dead-zone, speed lag, understeer, actuator latency, left/right steering full-scale as
  separate parameters (no hard-coded limits). Each parameter carries a status.
- `render.py` — track rasterised once to a 2 mm/px texture (road grain, edge lines,
  dashed centre, kerbs on tight bends, grass); FPV frames by per-pixel ground rays from the
  **same `CameraModel` as perception** + `cv2.remap`; camera artefacts (pitch jitter,
  motion blur, defocus, exposure/white balance, vignetting, noise, JPEG blocking).
- `lap_counter.py` — progress-unwrapping lap counter; flags shortcut, wrong way, departure
  (any footprint corner outside the road).
- `env.py` — `SimEnv`: 2 ms physics, 20 FPS camera, video latency (frames delivered only
  after capture + latency), actuator latency, optional frame drops.
- `privileged.py` — ground truth; only evaluators import it (enforced by an AST test).
- `runner.py` — closed loop: rendered frame → M2 classical detector → Pure Pursuit →
  safety supervisor → sim; episode metrics; optional MP4 (FPV overlay + top-down map).
- Scripts: `scripts/sim_run.py` (headless batches, `--bench`), `scripts/sim_drive.py`
  (interactive window: manual W/A/S/D, P = autopilot, N new track, C random colours).

### Results (measured 2026-12-16 on the laptop; SIM ONLY — says nothing about the real car)
Closed loop = M2 perception + Pure Pursuit, 2 laps per track, seeds 0–9, 640×360:

| Scenario | Clean 2-lap runs | Lap time | mean abs lateral |
|---|---|---|---|
| default style, video latency 0.1 s, max throttle 0.5 | **10/10** | 11.1–12.3 s | 3.5–10 mm (seed 8: 27 mm) |
| random colours, latency 0.1 s, throttle 0.5 | 6/10 (0 departures; 4 too slow — low-confidence stops) | 13.6–32 s | 4–12 mm (seed 8: 52 mm) |
| default style, latency **0.2 s**, throttle 0.5 | **0/10** (8 departures) | — | — |
| default style, latency 0.2 s, throttle **0.3** | **10/10** | 21.1–23.4 s | 3.7–56 mm |

→ Video latency sets the safe speed; the M1 g2g measurement is now the key number (KI-17).
All sim lap times are well under 60 s, but they are simulated with ASSUMPTION parameters.

Benchmark (`python scripts/sim_run.py --bench`, OpenCV 4 threads):

| What | Measured |
|---|---|
| physics only (2 ms steps) | ~408 000 steps/s |
| env without camera (50 ms steps incl. lap counter) | ~1 480 steps/s (≈74× real time) |
| render 320×180 clean / with artefacts | ~1 190 / ~350 FPS |
| render 640×360 clean / with artefacts | ~190 / ~80 FPS |
| closed loop 640×360 incl. perception | ~40–50 FPS (≈2× real time) |

"1000+ FPS headless": met for physics, for the camera-less env and for 320×180 clean
rendering; not met at 640×360 with artefacts (cost: noise/JPEG, ~10 ms) or for the closed
loop, which is bound by perception (~8 ms/frame at 640 px). Using all OpenCV threads (32)
was *slower* than 4 on small images (measured), so `SimConfig.cv_threads = 4`.

Realism: a sim frame next to video-1 frame 60 (same camera model, horizon row 0.555·H)
shows matching horizon, dash size, road width and perspective; the real frame has more
blur, glare and a busy background (people, furniture) that the sim backdrop lacks
(KI-19). Image not committed (people in frame).

### Tests
`python -m pytest -q` → **127 passed** (29 new: track geometry/generator/save-load,
vehicle radius/latency/dead-zone/NaN, lap counter incl. shortcut/wrong way/departure,
renderer horizon, sim frame perceived at the right offset, latency semantics, closed-loop
oval lap without departure, no-privileged-import rule, deterministic artefacts).

## M2 summary (2026-12-16, local session)

Input: the 2 track videos found in the owner's OneDrive `ex4` folder
(`2026110811251900.mp4`, `2026110811270800.mp4`; 1920×1080 H.264, ~25 FPS VFR, 712 / 736
frames). The other two listed videos are not in that folder.

### Delivered
- `racelab.video.file_source`: frame iterator with real per-frame PTS (PyAV; OpenCV fallback).
- `racelab.perception.camera`: flat-ground camera model, pinhole + equidistant (fisheye),
  pitch from the horizon row. Config `configs/camera/xk6401_provisional.json` (PROVISIONAL).
- `racelab.perception.classical`: colour-agnostic detector in bird's-eye view — self-learned
  road appearance (Lab Gaussian from a seed patch), enclosed-hole filling for markings,
  width-checked bridging of thin centre lines, row scan with boundary continuity, learned
  road width, robust ridge-regularised quadratic fit, temporal smoothing, confidence.
- `racelab.controllers.pure_pursuit`: Pure Pursuit + curvature/confidence speed planner,
  rate limits; Wheel % = 50 + 50·steering, Speed % = 100·throttle (D-003).
- `racelab.recording`: `frames.csv` (exactly `time,frame,wheel,speed`), `debug.csv`, overlay
  renderer (yellow centreline; orange = low confidence; Wheel/Speed text; confidence bar).
- `racelab.offline` + `scripts/process_video.py` → overlay.mp4, frames.csv, debug.csv,
  metadata.json (input sha256, PTS stats, timings, config snapshot, git commit).

### Results on the two real videos (measured 2026-12-16, laptop)
| Video | Frames = CSV rows | Valid frames | Median conf | Perception median / p95 | Pipeline incl. 1080p decode+encode |
|---|---|---|---|---|---|
| 2026110811251900 | 712 = 712 | 88.9 % | 0.77 | 4.4 / 5.4 ms | 65 FPS |
| 2026110811270800 | 736 = 736 | 88.7 % | 0.77 | 4.2 / 5.3 ms | 65 FPS |

PTS: mean Δt 40.0 ms, σ ≈ 16.6 ms, min 5 ms, max 87–122 ms → VFR confirmed; CSV uses PTS.
Note: OpenCV's container frame count for the 2nd video says 739, but 736 frames decode
(both PyAV and OpenCV); CSV rows = decoded frames.

**Quality (qualitative, no ground truth):** visual review of 24 sampled overlay frames: the
centreline follows the road on straights and normal curves; known failures at junctions /
crossings with extra markings (e.g. video 2 frame 480), and when the car points across
the road. ~10 % of frames have confidence < 0.25 → speed recommendation 0. These are not
accuracy numbers; an annotated real-frame set (M6) is needed for that.

Outputs (git-ignored, on the laptop): `recordings/offline/m2_<video>/`.

### Tests
`python -m pytest -q` → **98 passed**. New: camera round-trips; detector known-answer tests
on synthetic frames for 5 colour schemes × 3 offsets (centre within 2 cm, road width
within 3 cm), heading, dashed centreline, noise-only input → invalid; Pure Pursuit
known answers; end-to-end pipeline on a synthetic video (CSV header/rows/monotone time,
overlay frame count).

## M1 summary (2026-12-16, local session on the owner's laptop)

### Laptop environment (VERIFIED, `python scripts/env_report.py`)
Windows 11 10.0.26300, Python 3.13.14 64-bit (Microsoft Store build), 32 logical CPUs,
15.7 GiB RAM, RTX 4070 Laptop 8 GB (driver 616.92), git 2.56.1.
Installed: numpy 2.5.4, scipy 1.18.1, opencv-python 5.1.0.95, pytest 9.1.1.
Not installed: av (PyAV), torch, fastapi, uvicorn, osqp, optuna, gymnasium, ffmpeg CLI.

### Delivered (software, no hardware touched)
- `pyproject.toml` (src layout, package `racelab`, pytest config).
- `racelab.core`: `Command`/`ApprovedCommand`/`Frame`, `LatestValue` slot, clock.
- `racelab.hardware.protocol`: packet codec, both checksum variants, decode/validation.
- `racelab.calibration`: monotone piecewise steering/throttle profile (JSON, versioned);
  `configs/vehicles/xk6401_provisional.json` = observations only, marked PROVISIONAL.
- `racelab.hardware.udp_link`: heartbeat thread (fixed rate, stale → stop, stop burst on
  close, optional interface binding, jitter stats); `route_source_ip` for H3.
- `racelab.hardware.mock_car`: UDP mock car, worst-case (no firmware failsafe) by default.
- `racelab.safety.supervisor` v1: DISARMED/ARMED/ESTOP/FAULT, latched faults, clamping.
- `racelab.video.sources`: threaded OpenCV + PyAV backends with latest-frame slot.
- `racelab.video.glass_to_glass` + `scripts/latency_g2g.py` (fps and g2g modes).
- `scripts/stand_test.py`: diff / steer-sweep / throttle-steps / failsafe / drive, with
  mock mode and a physical confirmation gate; JSON logs to `recordings/stand_tests/`.
- `docs/HIL_STAND_PROCEDURE.md`: procedure + acceptance criteria per physical test.

### Tests (run 2026-12-16 on the laptop)
`python -m pytest -q` → **60 passed** (~16 s); the timing-sensitive mock-HIL and script
tests were repeated 3× → 15/15 each time. Covered: codec golden vectors, calibration
maps, LatestValue, every supervisor transition and SR-03 fault, heartbeat rate/jitter,
stale→stop, E-stop, shutdown burst, suspend, mock failsafe models, glass-to-glass
matcher on synthetic data (0.4 s and 1.06 s latency recovered within one frame),
CLI dry runs. `latency_g2g.py fps` dry-run on a synthetic file: OK (OpenCV); PyAV
reported "not installed" cleanly.

### Not done in M1 (needs the owner)
- All physical tests (diff, sweep, dead-zone, failsafe, drive) — none executed.
- Real latency table per backend — no measurement exists yet.
- PyAV backend untested (not installed).

## M0 summary

Done:
- Read assignment PDF (2 pages) incl. linked resources list.
- Analysed instructor repo `naomital/my-car-control@e1d820c` (protocol, heartbeat, video).
- Inspected the instructor FPV sample video (ffprobe + 12-frame montage).
- Checked PyPI wheel availability for the planned stack.
- Wrote: SRS, simulator review, architecture, hardware fact register, risk register,
  testing strategy, dependency plan, plan, decisions, traceability, known issues.
- Added `scripts/env_report.py` (read-only environment report). Ran in the cloud
  container only (Linux, Python 3.13.18, no GPU) — **target laptop not yet verified**.

Not done / blocked: see `KNOWN_ISSUES.md` (missing videos/photos, laptop env report).

Tests run in M0: none beyond executing `scripts/env_report.py` (text + `--json` mode)
successfully in the container. No product code exists yet.

## Owner answers (2026-12-15)

- Q1 lane = whole road width; race direction fixed → `DECISIONS.md` D-010.
- Q2 track: only the overhead photo in the assignment PDF; no exact dimensions.
  Planned: owner measures road width once with a ruler (single most important number).
- Q3 videos are on the owner's laptop: `C:\Users\dolev\OneDrive\Documents\...\ex4`
  (not reachable from the cloud session; transfer method pending, see Q10).
- Q4 geometry unit confirmed: millimetres (car ≈ 6.5 cm long).
- Q5 steering trim: pending (owner to look for a trim control in the phone app).
- Q6 Windows Python: 3.13.14 → D-002 revised.
- Q7/Q9 phone: no phone; desktop browser is the race UI → D-011.
- Q10 hardware workflow: owner will run Claude Code locally on the laptop (Claude Desktop).
  Requires the commits to be on GitHub so the laptop can clone them.

## Questions for the owner (blocking items marked ★)

1. ★ Lane definition: must the car stay in **one lane** (between edge and dashed
   centerline) or anywhere on the **whole road**? Race direction fixed?
2. ★ Track: dimensions of the class mat, photo from above, lap length.
3. ★ Upload the 4 videos + photos (or tell me where they are). Commit via Git LFS, or keep
   locally in ignored `references/`?
4. Confirm the geometry values in mm (×10 correction).
5. Did the phone app / remote have a **steering trim**? (explains center ≈100)
6. Windows Python version installed? OK to standardise on Python 3.12?
7. Approve D-001 (custom planar simulator instead of PyBullet as primary)?
8. Approve D-007 (no-build static frontend)?
9. Extra Wi-Fi USB adapter / Ethernet available for the phone link?
10. How will hardware tests be run: you run scripts locally and paste output, or attach the
    laptop to a Claude session via Remote Control?

## Owner answers (2026-12-16)

- Approved everything for M1 and M2 ("יש אישור להכל"). Done: push of M1, project `.venv`
  with `pip install -e .[video,dev]` (PyAV 19.1.0 works; OpenCV + PyAV backends dry-run OK).
- Physical stand tests: approved, but the laptop was on home Wi-Fi (10.0.0.19) — the car
  was not connected, so **none were run**. They need the owner at the car (STAND prompt).

## Working constraints (2026-12-21, from the cloud session)
- ~~No internet while the laptop is on the car Wi-Fi~~ — resolved 2026-12-23 (KI-39): the laptop has
  internet (cable) while on the car Wi-Fi, so hardware sessions can run with Claude live. Still: no
  car movement without the owner's approval; pause OneDrive during recordings/races; re-check g2g
  latency once with internet connected.
- Latency follow-up items and the Windows pre-run checklist: ARCHITECTURE §5, PROJECT_PLAN M1.
- Lane detection on a horizon ROI downscaled to ~320 px: D-033 (accepted, not implemented).

## Questions for the owner (open)

1. ★ Review the overlay videos `recordings/offline/m2_*/overlay.mp4` — acceptable as the
   M2 baseline?
2. ★ Measure the road width of the mat with a ruler (current value 0.27 m is a
   PROVISIONAL estimate from video; it is the single most important number).
3. When at the car: run the stand tests (`docs/HIL_STAND_PROCEDURE.md`), starting with
   `diff`. Note: the laptop has VMware virtual adapters (192.168.111.1, 192.168.204.1) —
   relevant to hypothesis H3; pass `--bind-ip <laptop IP on the car Wi-Fi>` if needed.
4. The other two videos (`Screen Recording …`, `WhatsApp Video …`) are not in the `ex4`
   folder — where are they?

## Next step

- Owner: review M2 overlays; measure road width; run the M1 stand tests at the car
  (the g2g latency result decides the safe speed, see M3 results).
- Recommended next (PROJECT_PLAN "thin vertical slice", needs approval): after the M1
  stand tests, a supervised low-speed physical lap with the Live page (PID, max throttle
  0.3) before M5–M7.
- Otherwise next milestone on approval: **M5 Track Studio**. Perception robustness on
  unusual mat colours (KI-18) is the main gap and belongs to M6.
