# Decision Log

Format: ID · date · status (Proposed / Accepted / Superseded) · decision · alternatives · rationale.

## D-001 · 2026-12-15 · Proposed — Primary simulator: custom planar-world simulator
- Alternatives: PyBullet (preferred in brief), Donkey Sim, Unity, Godot, Webots, F1TENTH Gym.
- Rationale: flat printed track ⇒ homography rendering is exact and fast; real textures;
  pip-only on Windows. PyBullet has **no Windows wheel on PyPI** for any 3.2.x release
  (verified on pypi.org) ⇒ Build Tools or conda needed. PyBullet stays an optional backend.
  See `docs/SIMULATOR_REVIEW.md`.

## D-002 · 2026-12-15 · Revised — Use the installed Python 3.13 (owner has 3.13.14)
- PyPI shows Windows wheels for cp313 for numpy, scipy, torch, osqp, cvxpy; PyAV and
  OpenCV ship abi3 wheels usable on 3.13. Avoids a second Python install (KISS).
- To verify in M1: actual `pip install` on the laptop, incl. a torch CUDA wheel for cp313.
- Fallback: Python 3.12 if any wheel fails.

## D-003 · 2026-12-15 · Proposed — Normalized command interface
- Steering ∈ [−1, 1] (positive = right), throttle ∈ [0, 1]. Raw bytes only in `hardware/`
  via versioned calibration profile with asymmetric, monotone, piecewise mapping.
- Display: Wheel % = 50 + 50·steering, Speed % = 100·throttle (commanded), separate
  "estimated speed m/s" when available.

## D-004 · 2026-12-15 · Proposed — Heartbeat in its own thread
- Instructor code sends inside the video loop (stalls with video). Dedicated thread at a
  configurable rate (default 20 Hz, to evaluate up to 50 Hz) sending the last
  safety-approved command; stop on staleness.

## D-005 · 2026-12-15 · Proposed — Latest-frame slot, no FIFO on the control path
- Recording/UI get bounded drop-oldest queues; counts of dropped frames are logged.

## D-006 · 2026-12-15 · Proposed — Colour-agnostic perception baseline
- Seed-region self-supervised road appearance + polarity-agnostic edges/ridges in
  bird's-eye view + geometric fitting + Kalman tracking; no fixed colour thresholds.

## D-007 · 2026-12-15 · Proposed — Web frontend without a build step
- FastAPI + static HTML/ES modules (+ vendored three.js), MJPEG video, WebSocket telemetry.
- Alternatives: React/Vite, Svelte, Streamlit, NiceGUI. Rationale: no Node toolchain for
  students (KISS), full control of latency-sensitive streams; Streamlit/NiceGUI are
  simpler to write but weaker for real-time video and joystick dead-man control.

## D-008 · 2026-12-15 · Proposed — Package name `racelab`, src-layout
- Instead of `src/core/...` imported as `src.core`.

## D-011 · 2026-12-15 · Accepted (owner) — Desktop browser is the primary race UI
- No phone link during races. The web app stays responsive/mobile-friendly (assignment
  requirement 2), demonstrable on a phone when networking allows; desktop browser on the
  laptop is the supported race path. Networking options for phones deferred.

## D-009 · 2026-12-15 · Proposed — Large files not in Git
- Videos, datasets, checkpoints in ignored folders; reference videos optionally via Git LFS
  (owner decision Q6).

## D-010 · 2026-12-15 · Accepted (owner) — Lane = whole road width, fixed direction
- Lane departure = vehicle footprint (sim) / any wheel (physical) outside the outer road
  boundaries. Centerline markings are optional visual features, never boundaries.
- Target path = road centre by default (configurable racing-line offset later).

## D-012 · 2026-12-16 · Proposed — Calibration profiles as JSON (stdlib), not YAML
- Avoids a PyYAML dependency for M1; schema-versioned (`schema_version: 1`).
  Profiles: `configs/vehicles/*.json`, status field PROVISIONAL/VERIFIED.

## D-013 · 2026-12-16 · Proposed — Safety faults latch (v1)
- Any SR-03 condition (NaN, deadline miss, stale frame, low confidence) moves ARMED →
  FAULT, which publishes stop and requires `acknowledge()` + re-`arm()` (SR-08).
  Conservative; may be relaxed for brief low-confidence dips after real-video tests,
  only by a new decision.

## D-014 · 2026-12-16 · Proposed — Stand tests use a raw override behind the heartbeat
- Raw-byte stand tests (`RawOverrideEncoder`) still go through the heartbeat thread and
  its staleness rule; the only path that bypasses it is the deliberate `diff` case C
  (burst, hypothesis H1) and the `failsafe` silence (SR-10), both stand-only.

## D-015 · 2026-12-16 · Proposed — Perception in bird's-eye view with an equidistant camera model
- The lens is ~32 mm above the floor: the bottom image row is ~3–4 cm ahead and only
  ~12 cm wide, so road edges appear only near the horizon. Image-space width priors failed
  on the real videos; on a metric ground grid road width and marking width are constant.
- Equidistant (fisheye) vs pinhole chosen by comparing bird's-eye renders of a straight-road
  frame (parallel edges, even dash spacing). PROVISIONAL until checkerboard calibration.

## D-016 · 2026-12-16 · Proposed — Markings inside the road: hole filling + width-checked bridging
- Dashed centre lines become enclosed islands in BEV → filled. Thin continuous lines are
  bridged only if the merged run matches the learned road width; generic gap bridging and
  morphological closing are off because they also bridge solid edge lines between two
  adjacent roads (observed on the real track).

## D-017 · 2026-12-16 · Proposed — Sim camera = perception camera (ray map + remap)
- FPV frames are rendered by precomputing, per output pixel, the ground point of its ray
  with the same `CameraModel` used by perception, then sampling a 2 mm/px track texture
  with `cv2.remap`. Lens model, horizon and pitch therefore cannot drift between sim and
  perception; when the camera is calibrated, both change together.
- Flat-floor world only (no 3-D objects); bumps are approximated by vertical image jitter.

## D-018 · 2026-12-16 · Proposed — Sim timing: deliver frames after latency, act after actuator latency
- `SimEnv.step` returns the newest frame whose capture time + `video_latency` has passed,
  and commands act after `actuator_latency`. Both are ASSUMPTION (0.10 s / 0.03 s) until
  the M1 g2g measurement; the instructor code suggested ~1 s (KI-2), so batches must be
  re-run with the measured value.

## D-019 · 2026-12-16 · Proposed — One control pipeline for all classical controllers
- PP, PID and MPC differ only in the steering law. Confidence gate with a short blind
  "hold" (≤ 0.35 s, reduced speed), latency compensation, speed planner, command mapping
  and rate limits are shared (`controllers/base.py`), so the benchmark compares steering
  laws, not plumbing.
- Latency compensation dead-reckons the controller's *own command history* through a
  nominal kinematic model over (estimated frame age + actuator latency). No ground truth.
  The frame age is `now - t_receive + configured video latency` — what the live system
  can compute; the configured latency comes from the M1 g2g measurement.

## D-020 · 2026-12-16 · Proposed — Benchmark v1: randomized held-out suite, lexicographic ranking
- Tuning and held-out scenarios come from disjoint seed ranges; tuners see only tuning
  seeds. Each scenario randomizes track, mat colours, latencies (0.08–0.30 s), latency
  estimate error (±20 %), steering asymmetry/trim, top speed, dead-zone, motor lag,
  understeer and frame drops. Race = 60 s standing start; clean = ≥ 1 lap, no departure,
  no safety fault. Ranking = PROJECT_PLAN policy (safety, retention, first lap, laps/60 s,
  best lap, deadline misses, then simplicity).
- Random search instead of Optuna (not installed); same role as the "training mechanism".

## D-021 · 2026-12-16 · Proposed — Live page: refuse to arm without live video
- `LiveSession.arm()` raises if no camera frame arrived within `max_frame_age_s`.
  Arming first would latch a stale-frame FAULT immediately (found by a test); refusing
  gives the operator a clear message instead. The supervisor still faults on stale video
  once armed. Real-car mode needs `--car --i-confirm-safe-environment`, typing `CAR`, and
  a confirmation in the page; it starts DISARMED (stop packets only). Server binds
  127.0.0.1 by default.

## D-022 · 2026-12-18 · Proposed — Track Studio: control-point specs, per-side feasibility
- A track is edited as a closed loop of control points joined by a **centripetal
  Catmull-Rom** spline (passes through the points, no cusps inside a segment). File =
  JSON schema v2, a superset of the simulator's v1 track file (it also stores the sampled
  centre), so every studio track drives the simulator, the live sim page and the
  benchmark without conversion.
- Feasibility limits come from `VehicleParams` (never hard-coded) and turning radius is
  checked **per side** (left turns vs the left lock, right vs right), because the real
  steering is asymmetric. Errors: turn radius < 1.3 × car minimum, road overlapping
  itself, road narrower than 3 car widths, footprint larger than the mat (if given).
  Warnings: neighbouring stretches closer than 1.6 widths (perception), curvature rate
  above the servo slew limit, no near-straight after the start line, unusual width/length.
- Generator families: `fourier` (M3), `blob` (spline through jittered points), `fillet`
  (polygon with arc corners: straights + constant-radius turns, like printed mats).
  Rejection sampling until feasible; deterministic per seed and family.
- Web editor at `/studio` (standalone `scripts/track_studio.py`, and inside the Live
  server). Track names are restricted to `[A-Za-z0-9_-]` so requests cannot escape the
  tracks folder; saving never overwrites silently.

## D-023 · 2026-12-18 · Proposed — Image import: colour-agnostic "constant-width ring"
- The road is the colour region that forms a ring with a near-constant width (k-means
  colour layers or a user-picked road pixel). The floor/verge around a road is also a
  ring but its width varies, which rejects it. Painted lines are merged back when the
  union is still a constant-width ring. Centreline = midpoints between the outer and inner
  boundary; scale from metres/px, else from a given road width, else the PROVISIONAL
  0.27 m (recorded as an ASSUMPTION in the file).
- Limitation (KI-26): fails when the road has the same colour as the mat border (true
  for the class mat photo). The editor is the fallback; the class mat was traced by hand.

## D-024 · 2026-12-18 · Proposed — Class mat as a reference track
- `tracks/class_mat.json` was traced from the assignment's top-down photo (straights, arcs,
  two Bézier blends), oriented by the mat's chevrons, starting at the chequered line.
  It is the primary sim track for M9 preparation. Scale depends on the real road width
  (owner to measure); all radii and lengths scale with it.

## D-025 · 2026-12-18 · Proposed — Neural road segmentation trained on synthetic data only
- Small U-Net written in plain PyTorch (1.9 M parameters, 320×176 input, no pretrained
  weights, no `segmentation-models-pytorch`): enough capacity for a 2-class mask, ~2 ms on
  the RTX 4070, nothing to download.
- Training data is generated on the fly from the M3 renderer with a pixel-exact label
  (same lookup maps as the image) and heavy domain randomisation: Track Studio families +
  the class mat at random scale, random and "printed-mat" colours, camera height / FOV /
  horizon / roll, exposure, white balance, noise, blur, JPEG, shadows, glare. Above the
  horizon, crops from the upper 40 % of the class videos may be used as room background
  (no road pixels, no labels taken from them).
- Real frames are **not** used for training, so a real-frame score is an honest held-out
  number. Fine-tuning on owner-annotated frames is possible later; then whole clips must
  be held out.
- PyTorch 2.14.1+cu130 in `.venv` (D-002 Python 3.13). torch is imported lazily: the live
  path and all non-neural code run without it.

## D-026 · 2026-12-18 · Proposed — Neural and hybrid lane detectors reuse the M2 geometry
- `NeuralLaneDetector` replaces only the road mask of `ClassicalLaneDetector`; the
  bird's-eye scan, robust fit, width prior, tracking and confidence stay identical, so the
  controllers and the benchmark need no change.
- `neural`: mask = network probability > 0.5 (the colour seed is not required).
  `hybrid`: average of the network probability and the colour mask while the colour seed
  agrees, else the network alone.
- Real-frame labels: polygons drawn by the owner in `/annotate` (model proposal allowed,
  recorded as `model-prefill+manual`); only `status = done` counts. Splits by whole clip.

## D-027 · 2026-12-18 · Proposed — Learned controller = MLP steering law inside the M4 pipeline
- The learned controller (`controllers/learned.py`) gets exactly what PID / MPC get (the
  perceived centreline, its confidence, its own command history) and keeps the shared
  confidence gate, latency compensation, speed planner and rate limits. The 2x64 tanh MLP
  outputs the steering angle and a speed factor (0.6-1.4 x the planner speed). Inference
  is numpy only (no torch on the live path).
- Training (`training/driving.py`): tuned MPC as expert -> behaviour cloning + DAgger
  (expert labels the states the student visits) -> PPO fine-tuning with curriculum
  (easy -> full -> hard ranges) and domain randomisation (car, latency, latency estimate,
  perception noise / bias / dropouts / range). Reward = progress - lateral error - jerk,
  -10 and episode end when the car leaves the road.
- Training runs in a camera-less `PathEnv` (~600-900 decisions/s per core) whose
  "perceived path" is made from the track geometry and corrupted like the detector output
  (quadratic fit, function of z, delivered late). Ground truth is used there only as a
  label/reward source, never by the controller (CLAUDE.md rule; the import test covers
  `controllers/`). Training tracks are seeds >= 500 000 and never the class mat.
- Deployment rule: the learned controller is used only if it beats the classical
  controllers under the M4 ranking policy on the *rendered* held-out benchmark with real
  perception in the loop (`benchmark.py --learned`).

## D-028 · 2026-12-18 · Proposed — One web app; phone access only with a session token
- Live, Dashboard, Track Studio and Label are one FastAPI app (`scripts/live_server.py`)
  with shared navigation; Simple view (default) shows only what a race needs, Advanced
  adds controller / perception / telemetry / chart.
- Default bind stays 127.0.0.1 (D-011). For a phone on the LAN (`--host 0.0.0.0`) the
  server creates a random token; every non-GET request and the joystick WebSocket need
  it (cookie from `/?token=...`, or header `x-racelab-token`). E-STOP is exempt: anyone
  who can open the page can always stop the car.

## D-029 · 2026-12-18 · Proposed — Every ARMED period is recorded as a race directory
- `live/recorder.py` writes `recordings/races/<stamp>_<plant>/` (assignment CSV,
  telemetry, meta with the config snapshot and git revision, original + overlay H.264
  MP4). The control loop only does a non-blocking put into a bounded queue (D-005);
  dropped frames are counted in `meta.json`. Tests redirect the folder to a temp dir.

## D-030 · 2026-12-18 · Accepted (owner) — AI work frozen; focus on physical laps (M9)
- The assignment does not require AI driving: the pass criterion is one autonomous lap of
  the given track in < 60 s, and To-Do 7 asks to *define* a training mechanism and
  benchmark, which M4 tuning + the M6/M7 pipelines already cover.
- Measured so far, the AI parts do not beat the classical stack: neural-only perception
  70-72 % valid estimates on the real videos vs ~89 % classical (hybrid 90-92 %); learned
  controller 92 % vs 94 % clean on held-out sim tracks and 60 % vs MPC 75 % on the class mat.
- Decision: no further AI development. M6/M7 code, models and docs stay as an optional,
  "experimental" path; classical perception + PID/MPC remain the demo defaults (KISS).
- Optional, cheap: the ~40 owner-labelled real frames (KI-30) may still be used to settle
  the M6 real-frame metric. AI work is reopened only if the classical stack fails on the
  real car in M9.

## D-031 · 2026-12-21 · Accepted (owner) — Real metric scale: road 0.14 m, camera ground scale from it
- The owner measured the whole road at 0.12-0.16 m on the same mat as the videos; the
  camera model read ~0.215 m. The camera model keeps its angular part (equidistant 120 deg,
  horizon 0.555 H) and takes an *effective* height of 0.0209 m, which rescales every ground
  distance by 0.6527 and leaves the image mapping (and so the simulator's look) unchanged.
- Everything metric follows the real scale: detector grid and windows (x0.65), road-width
  prior 0.14 m with the tracked width clamped to 0.10-0.20 m (without the clamp the tracker
  could lock onto one lane of ~0.07 m on one video), generated tracks (road 0.14 m, box
  1.2 x 0.8 m, min radius 0.15 m), benchmark road width 0.12-0.16 m, class mat 0.14 m,
  tuning ranges for preview/lookahead (x0.65).
- Benchmark v1 numbers (M4/M7) were at the wrong scale; the controllers are re-tuned and
  the held-out benchmark is re-run (benchmark v2).
- The frozen AI models (M6 U-Net works in image space and is unaffected; M7 learned
  controller uses metric features) are not retrained (D-030).

## D-032 · 2026-12-21 · Accepted (owner) — Corner mode for hairpins the camera cannot see through
- In the shared `PathController` pipeline (all controllers): if the last good path was
  short (< 0.25 m visible) and bent > 30 deg at its far end, the approach speed is capped
  (0.20 m/s), and when the path is then lost the car turns at full lock towards that side at
  0.12 m/s for at most 2.5 s (status `corner`), then stops if the road is not seen again
  (no automatic re-entry). This copies what the owner did by hand on the real mat.
- Chosen over a map-based localisation of the known mat (KISS). Parameters are
  ASSUMPTION values, picked on the nominal class mat run; not tuned.

## D-033 · 2026-12-21 · Accepted (owner) — Lane detection works on a horizon ROI, downscaled to ~320 px
- The detector processes only the image region below the horizon plus a small margin above
  it (default ~5 % of the image height). The horizon row comes from the camera calibration
  and is stored in the config (`horizon_frac` in `configs/camera/*.json`), never a fixed
  pixel number. After cropping, the ROI is downscaled to ~320 px wide.
- Effect: less processing time and fewer false detections (sky, walls, people above the
  horizon). It does **not** reduce camera encode, network or decode latency.
- Status: not yet implemented. Today the detector resizes the full frame to
  `work_width = 960` and the BEV remap only samples rays below the horizon. Before the
  switch to ~320 px, check on both real videos that the far road (~0.3 m ahead) keeps
  enough pixels; the IPM cell size is 3.25 mm.

## D-034 · 2026-12-21 · Accepted (owner asked for it) — Corner trigger tuned on the first real run
- Real race `recordings/races/20261221_194302_car` (second mat): before a ~90 deg right turn
  the visible path was ~0.09 m long and bent only ~7-13 deg at its far end, so D-032's 30 deg
  threshold never armed corner mode and the car stopped.
- New defaults (`ControllerParams`): `corner_heading_deg` 30 -> 8, `corner_entry_vis_m`
  stays 0.25 (0.12 broke the sim class mat), new `corner_memory_s` 0.5 (a detected turn
  survives frames that miss the bend), `corner_max_s` 2.5 -> 4.0 (the real crawl is slow).
- Offline replay of that video through detector + controller: right-turn cue from frame 761,
  never left; at the loss (frame 1320) the controller enters corner mode at full right lock.
  Also fires briefly when the owner's foot occluded the camera (frame ~785).
- Sim regression: class mat 2 clean laps (22.6 / 22.1 s); held-out 50: PP 94 % (unchanged),
  PID 88 % (was 86 %), MPC 76 % (was 68 %). Real closed-loop effect: UNKNOWN until the next run.

## D-035 · 2026-12-21 · Accepted (owner asked for smoother driving) — Smooth speed, per-mat width, higher floor dead zone
- Real run `recordings/races/20261221_200648_car` (white office mat): jerky, inconsistent speed.
  Causes found: (1) speed was scaled linearly by the detector confidence (noisy 0.3-0.9) ->
  throttle jumped; (2) BEV visual odometry on the recorded videos shows the car barely moves
  below raw ~145 (median ~4 mm/s at raw 140, ~0.03-0.05 m/s at raw 147-151; noisy,
  PROVISIONAL), so commands raw 134-148 were mostly crawl/stall; (3) the detector's width
  range (0.10-0.20 m, class mat) does not fit this mat's lane (~0.09 m).
- Changes: planned speed low-pass (`speed_tau_up_s` 0.5, `speed_tau_down_s` 0.15),
  confidence factor floor 0.5 (`conf_speed_floor`), `live_server.py --road-width M`
  (detector init M, range 0.7M-1.5M). Recommended for the office mat: `--road-width 0.09
  --throttle-raw-max 170 --throttle-dead-zone 0.40` (moving commands raw ~148-154).
- Offline replay (detector + controller on the recorded videos): run 194302 no lost frames
  (was 103), run 200648 lost 245 (was 282, after the turn); moving throttle std 1.7-1.8 raw
  (was 2.5-3.0).
- Sim: class mat 2 clean laps (21.8 / 21.2 s); held-out 50: PP 92 % (was 94 %, one race),
  PID 84 % (88 %), MPC 78 % (76 %). Real closed-loop effect: UNKNOWN until the next run.

## D-036 · 2026-12-21 · Accepted (owner: misses turns, wrong road edges, too fast into turns)
- Real run `recordings/races/20261221_202238_car` + replays of the earlier runs. Findings:
  (1) on the white office mat the detector tracks the **whole road** between the two solid
  black lines and drives on the dashed centre line; in camera-model units that road is only
  ~0.055-0.075 m wide (not 0.09 / 0.14), so `--road-width 0.09` clamped it and it jumped
  between edges. The model scale was calibrated on the class-mat videos (another camera
  pose?); on this car it may be ~1.5-2x off - UNKNOWN until a measured road width.
  (2) Approach speeds 0.12-0.2 m/s in the nominal model all mapped to raw ~148-151, i.e.
  no real slowdown before turns.
- Changes: speed cap from the visible road length (`vis_speed_k` 1.5/s x (length - 0.04 m),
  floor `corner_entry_mps`), `live_server.py --param NAME=VALUE` for ControllerParams.
  Recommended for the office mat: `--road-width 0.065 --throttle-raw-max 170
  --throttle-dead-zone 0.40 --param corner_entry_mps=0.06 --param corner_speed_mps=0.08`.
- Offline replay (detector + controller): run 200648 lost frames 245 -> 2, corner mode turns
  right only (correct side); run 194302 no lost frames; commanded raw 146-154.
- Sim: class mat 2 clean laps (23.0 / 22.2 s); held-out 50: PP **98 %** (92 %), PID 86 %
  (84 %), MPC 82 % (78 %). Real closed-loop effect: UNKNOWN until the next run.
- Tried and rejected: closing dashed lines along z (`dash_bridge_m`, kept, default off) - no gain.

## D-037 · 2026-12-21 · Accepted (owner: improve latency) — Cut avoidable delay on the live path
- Measured on real 720p race frames: detection ~3 ms (median, work width 640; 320 px is not
  faster), overlay + JPEG ~2 ms. Processing is not the bottleneck, so D-033's ROI/downscale
  is not needed for speed. The measured g2g ~148 ms (2026-12-17) is camera + Wi-Fi + decode.
- Changes: (1) the heartbeat sends a new approved command at once (min 15 ms spacing)
  instead of waiting for the next 20 Hz tick (saves ~25 ms average, up to 50 ms);
  (2) the car loop wakes on the new frame (no 3 ms polling); (3) `live_server.py
  --rtsp-transport udp|tcp --decoder-threads N --rtsp-url URL`; (4) `latency_g2g.py sweep`:
  one command measures g2g for PyAV UDP/TCP x threads 1/auto and OpenCV, and checks
  read-only whether `live/ch00_0` exists (results `recordings/latency/sweep_*.json`);
  (5) race telemetry now logs frame_age_ms, perception_ms, control_ms, loop_hz.
- Not measured on the car yet (needs the owner offline run, KI-39).
- Owner sweep 2026-12-21 21:07 (`recordings/latency/sweep_opencv_20261221_210710.json`, n = 15
  each, glass-to-glass incl. ~1 monitor refresh): PyAV UDP 1 thread 185 ms median (p95 216;
  ran first), PyAV TCP 1 thread 151 (199), PyAV UDP auto threads 146 (164), OpenCV 747 (790).
  `live/ch00_0` does not exist (RTSP 4xx). With n = 15 the PyAV variants are not clearly
  different (17/12: UDP 1 thread 148 ms, n = 30); PyAV stays the backend, defaults unchanged.
  An earlier sweep at 21:02 got no frames (stream not up) - discarded.
- First race with the change (`recordings/races/20261221_210832_car`): frame age at the
  control step median 0.2 ms (p95 8 ms), perception 14.5 ms median live (3 ms offline: CPU
  shared with decoding), control 1 ms, loop 28 Hz. The run still left the mat at an outer
  edge (KI-41: perception, not latency).

## D-038 · 2026-12-21 · Accepted (owner: line-bounded detection) — Seed-patch fixes, opt-in per mat
- Cause found in race `20261221_210832_car`: a black edge line inside the seed patch widened the
  colour model (L variance x9) and the floor became road (75 % of the BEV) -> left the mat.
- Tried, measured (offline A/B on 5 office races + 2 class videos; sim held-out 50 + class mat
  over 8 noise seeds):
  1. **Seed-connected mask** (`seed_component`, lines as walls): floods on class videos
     26-34 % -> 6-7 % of frames, but held-out PP 98 -> 86 % - sim tracks with a *solid*
     centre line keep only half the road. Unsafe for unknown tracks -> **off** (param kept).
  2. **Inlier-only colour update** (`seed_inlier_update`, below 90 % seed agreement): office
     race 204111 jitter p90 16.6 -> 5.9 mm, floods 9 -> 1 %, at the failure point of 210832 it
     keeps steering right (replay 0.34 vs logged -0.30). Class mat in sim: 3/8 vs 5/8 clean
     (both versions fragile there) -> **opt-in** for the office mat.
  3. Colour re-learn after N rejected seeds: fixed one sim case but learnt floor/hands on real
     races (floods 17-25 %) for every N tried (15-60) -> **rejected**.
- New `live_server.py --det-param NAME=VALUE` (scalar DetectorParams fields).
- Not yet tested on the car.

## D-039 · 2026-12-22 · Accepted (owner: "measure the road width before driving") — Auto road width, opt-in
- `live_server.py --auto-width` (DetectorParams.auto_width): after each Start the detector
  measures the width with no prior for 20 good frames (both edges, >= 5 rows), accepts the
  median if (q75-q25)/median <= 0.25 and 1.5-40 cm, then tracks within (0.7w, 1.5w);
  otherwise it falls back to `--road-width` / the default and says so (terminal + Live page
  "Road width"). While the width is unknown, a thin line with similar-width road runs on both
  sides is treated as a centre line, so the whole road is measured, not one lane.
- Measured (model units; office mat manual setting 0.065):
  - Real race starts (frame 0, car placed on the road): 5 office races -> 0.052-0.081, all
    accepted (before the centre-line rule two locked onto one lane, 0.023).
  - Class-mat videos from frame 0: 0.152 and 0.214 (prior 0.14). Mid-run starts (hands, turns,
    off the mat) can be accepted wrongly (e.g. 0.164, 0.374) -> start on a clear straight.
  - Sim PP, 60 s / 2 laps: class mat 6/8 (fixed 5/8); random tracks 0.14 m 19/20 (20/20);
    0.08 m road 10/12 (fixed 7/12); 0.24 m road 10/12 (fixed 12/12).
- Default stays off (mixed results); recommended for unknown mats. Not yet tested on the car.

## D-040 · 2026-12-22 · Accepted (owner: "sharp turns are missed") — Sharp-turn cue: the road opens to one side
- Pink mat race `20261222_161003_car` (auto width 6.5, accepted): at each hairpin the turn
  was visible ~0.9 s before the car left the road, while steering stayed ~0 and throttle at
  max (0.62). Latency (~150 ms video + ~17 ms processing) is a small part of that. Causes:
  the row-wise centre model cannot represent a 180 deg turn, and the whole sheet is pink, so
  the area beyond the turn also looks like road (no visibility drop, no slow-down).
- Detector (`LaneEstimate.turn_hint`): a scanned row whose road run reaches >= `open_k` (1.5)
  widths beyond the expected edge on one side while the other side stays within 0.35 widths
  "opens" to that side (the inner edge line ended); >= 4 such rows -> (side, nearest z).
  With a 0.14 m road the +-0.26 m view cannot show such an opening: the cue is for narrow
  roads (office/pink mats, ~0.065 model units).
- Controller: an opening within `hint_slow_m` (0.30 m, camera z) caps speed at
  `corner_entry_mps` and sets the corner side, so when the road is lost the existing corner
  mode turns that way. Options measured and left off by default: cutting the path at the
  opening (`hint_cut_path`) and forced full lock when the opening is close (`hint_trigger_m`,
  with `hint_hold_s` 0.6 s).
- Measured: pink race cue frames 222-245 (R, 0.23 -> 0.14 m) before the 259 departure; replay
  approach throttle 0.44 vs 0.62 logged; cue frames on other mat races 0 %, 0.3 %, 8 %, 18 %.
  Sim PP, 20 class-mat seeds (sim is not fully deterministic): no cue 14/20; cue (open_k 1.5,
  slow only) 18/20; forced corner 0/20; open_k 0.6 + slow only 9/20; random tracks 16/16
  for the chosen variant, narrow 0.10 m tracks 12/12.
- Held-out benchmark (50, defaults): PP 98 %, PID 86 %, MPC 82 % - unchanged (0.14 m roads).
- Steering check on the same race (image yaw by phase correlation): straight 0.01 px/frame,
  right 0.5-0.9 -3.2, full right -3.6 (-4.6 five frames later): the steering responds; it
  was not commanded in time. ~37 deg/s yaw at full lock and crawl speed.
- Not yet tested on the car.

## D-041 · 2026-12-22 · Accepted (owner: "follow the dashed line; take turns efficiently") — Dashed centre line tracking; racing line opt-in
- Pink race `20261222_165335_car`: the car did not follow the dashed centre line. The
  detector fills the dashes as road (`_fill_enclosed`) and uses the midpoint of the solid
  edge lines; the low camera sees only one edge line near the car and far edge lines look
  thin, so the centre estimate drifts.
- Detector (`dash_weight` 3.0, on by default): dashes are found in the **camera image**
  (they vanish in the bird's-eye grid at range): dark blobs (L < road L - max(25, 4 sd))
  surrounded >= 70 % by road colour, projected to the ground, <= `dash_max_len_m` 0.08 m,
  elongated (aspect >= 2) along the road direction (<= 35 deg), within 0.3 widths of the
  edge-based centre, >= 2 per frame for 3 consecutive frames. Their median offset from the
  edge-based centre (clipped to 0.2 widths, smoothed, kept 15 frames) shifts the centre
  points onto the dashed line, and the dash points join the fit.
- Measured: dashes used in 28 % / 26 % of frames on the two pink races; overlay shows the
  centre on the dashed line where the edge centre was off. Detect time +4 ms (19 -> 23 ms
  median at 640x360). Sim (solid/dashed sim lines rarely qualify): class mat 18/20, random
  16/16, narrow 12/12 (same as D-040); held-out PP 96 %, PID 86 %, MPC 80 % (was 98/86/82;
  within run-to-run variation seen before). Without the aspect/direction/3-frame rules one
  class-mat seed left the road (false dashes from red-white kerbs).
- Racing line (`racing_frac`, controller): smoothest path inside +-frac * half-width of the
  centre (projected Jacobi on 16 points; starts at the car, ends on the centre), skipped in
  sharp curves (> 4 1/m), during a turn cue or corner mode. Sim PP, 12 class-mat + 12 random:
  off 11/12 (best lap 23.21 s) + 12/12 (10.12 s); 0.3 -> 6/12 (23.51 s) + 12/12 (10.16 s);
  0.6 -> 3/12 + 11/12 (10.33 s). Pure pursuit already cuts corners and the narrow camera view
  hides the exit, so moving to the inside leaves the road; no lap-time gain. Default **off**.
- Not yet tested on the car.
- 2026-12-22 hallway races `20261222_180736_car` / `180812_car`: the second start measured
  0.229 (spread 0.186; whole pink sheet incl. margins) and drove into the mat corner within
  2.5 s. `auto_width_max_spread` 0.25 -> 0.15: that start now falls back to the configured
  width (`--road-width`), all earlier mat starts still pass (spreads 0.00-0.06).
- Same day, first race (width 0.068): four turns passed by losing the road and turning at
  full lock to the cued side; it stopped at a sharp **left** turn: the dash chain turned from
  -30 deg to -85 deg over 0.08-0.16 m, but the quadratic path fit stayed near straight
  (steering -0.1 to -0.19) and no opening cue fired. Left lock is the weak side (floor arcs:
  R_rear ~0.2 m left vs ~0.08 m right, HARDWARE_FACTS section 5).


## D-042 · 2026-12-22 · Accepted (owner: "build it") — Dash chain: sharp-turn cue, chain path, remembered turn side
- Hallway race `20261222_180736_car`, final stop: the dashed line turned left from -30 to
  -85 deg within 0.08-0.16 m, the quadratic path stayed near straight, the opening cue did
  not fire, and the turn side from an earlier cue was forgotten after `corner_memory_s`
  (0.5 s) - the road was lost 0.55 s after the turn was seen. The car held -0.1 and stopped.
- Detector: dashes (D-041) are linked from the nearest confirmed one outward (gap <= 0.07 m,
  <= 60 deg bend per link). A link heading >= `dash_turn_deg` (60 deg) gives a turn cue
  `(side, distance, "chain")`; with `dash_chain_path` the centre path follows the chain
  beyond the first dash and continues 0.08 m along its last heading. `dash_polarity="any"`
  also accepts bright dashes (sim white dashes); default "dark" (black dashes on the mats).
- Controller: a chain cue keeps its side for `chain_memory_s` (1.5 s) while the visible road
  stays shorter than `corner_entry_vis_m` (cleared when the road ahead is long again), so a
  later loss of the road turns that way (corner mode). Options kept off by default:
  `chain_trigger_m` (corner mode as soon as the chain turn is close) and `wide_entry_frac`
  / `wide_entry_sides` (keep to the outside before a sharp turn).
- Replay of the final turn: cue L at 0.14 -> 0.10 m (frames 345-351); at the loss (frame
  366) corner mode full left instead of a stop. Whether the weak left lock makes the turn
  is unknown until a car run.
- Sim (PP; class mat 12 seeds / random 16 / narrow 12; held-out 50 = clean of 50):
  no chain 11/16/12, held-out 48; chain at 40 deg 11/14/11; any polarity 7/13/8;
  chain_trigger 0.12 2/7/4; memory 1.5 s without the long-view reset: held-out 46;
  with the reset (default): held-out 48. Wide entry 0.5 both sides 9/14/11; left only
  12/14/11 (sim steering is symmetric, so it cannot show the benefit for a weak left lock).
- Final defaults: sim class mat 11/12, random 16/16, narrow 12/12 (= no chain); held-out
  PP 96 %, PID 86 %, MPC 78 % (before D-042: 96 / 86 / 80).


## D-043 · 2026-12-22 · Accepted (owner: "it jumped to lines on the horizon with no legal way there") — Only road reachable from the car, once a dashed centre line is seen
- Race `20261222_195854_car`: corner mode (full right) turned the car past the end of a sharp
  right turn; at frame 52 it saw a pink strip beyond the edge line (margin / another part of
  the track), accepted it (confidence 0.95-1.0) and drove along it to the mat corner.
- With `seed_component` the colour mask keeps only road connected to the patch in front of
  the car, so a region beyond a solid line is not road (replay frames 52-56: confidence
  0.27 instead of 0.95, back to corner mode at 58). It stays off for sim tracks with a solid
  centre line (D-038). An automatic switch after `seed_component_auto_frames` frames with a
  confirmed dashed centre line was measured and left **off** by default: held-out PP clean
  45/50 at 10 frames, 47/50 at 40, 48/50 off (sim false dashes); class mat 11/12, random
  16/16, narrow 11/12 at 10. For the pink / office mats use `--det-param seed_component=1`.
- Real races, auto vs off: valid 0.76/0.82, 0.42/0.44, 0.67/0.70, 0.41/0.43, 0.55/0.57;
  centre at 12 cm differs by a median 0.1-2.3 mm (> 2 cm in 2-27 frames per race).
- Tried and dropped: boundary type (thin line vs floor beyond the edge) - far lines blur in
  the bird's-eye grid, so real road also showed "floor" on both sides.

## D-044 — Mid-range road read from the lines in the image (2026-12-22)
- **Why:** on the pink mat the car turned in late. The camera is ~3 cm above the mat, so
  0.12–0.4 m (model units) is ~70 image rows below the horizon. In the bird's-eye grid that
  band smears into one blob, and the row scan (x as a function of z) drops rows where the
  road runs sideways, so a medium-range curve looked straight (path ends ~0.27–0.31 m, dash
  chain ~0.18 m). Tried and rejected: weaker quadratic ridge / temporal smoothing, looser
  outlier threshold, marching the BEV region, relaxing the far-dash ring rule (no change).
- **What:** `perception/line_trace.py` follows the left/right edge lines (seeded by the
  near-range boundary at z 0.06–0.10) and the dashed centre line (seeded by the nearest dash,
  started along the dash's own axis) step by step in the full-resolution image, projects them
  to the ground, builds a centre path parallel to each line and keeps the samples where at
  least two lines agree (one line alone: ≥ 0.06 m long, trusted 0.15 m). Checks: seam gap,
  start direction vs the boundary, offset range, no stepping back down the image, junction
  (run width), cut at 95° heading change. A turn past 45° gives a turn cue kind `"line"`
  (controller keeps its side like a chain cue). `turn_lookahead_m` (PP) looks further along
  the path while such a cue is ahead.
- **Evidence:** real runs 20261222_203831/203539/203115/195854 — right-turn cue from
  0.20 m ahead in the run-4 curve; replay steering +0.25…+0.5 where it was ~0 (with
  `turn_lookahead_m=0.18`, `lookahead_m=0.12`). False cues remain only off-road. Detector
  9–14 ms p50. Sim (12 class mat / 16 random / 12 narrow): baseline 11/16/12, trace only
  11/16/12, trace + turn_lookahead 0.18: 11/15/11.
- **Status:** opt-in (`--det-param line_trace=1`, `--param turn_lookahead_m=0.18`); defaults
  unchanged until a real-car run confirms it.

## D-045 — Turn commitment, steering centre 108, pink-mat simulator (2026-12-22)
- **Why:** real runs on the pink mat: in sharp turns the controller straightened as soon as
  any road reappeared and cut across (run 7, `20261222_211308_car`, the U-turn); the owner's
  manual laps (`20261222_213446_car`) held full right lock ~4 s through each U while the camera
  saw mostly the wall. Driving straight by hand, the car drifted left at steering 0 (raw 100).
- **What:**
  - `ControllerParams.commit_enable` (opt-in): once corner mode starts, keep full lock until
    the car is back on a road (centre ≤ 2 cm and heading ≤ 25° at z 0.02–0.10, confidence
    ≥ 0.6); timeout `corner_max_s` → stop, latched until re-arm. Only for a side a turn cue
    (dash chain / line trace) gave in the last `commit_hint_memory_s` = 0.5 s; a side guessed
    from a fading path does not commit (run 9, `20261222_214414_car`: a 4 s wrong-side lock).
  - The PP turn lookahead also applies to chain cues and is not blocked when the car is on the
    inside of the turn (it is when on the outside).
  - `live_server.py --steering-center-raw N` moves the steering neutral (locks 64/200 stay).
    108 drives straight (yaw −1.6 px/frame vs +14 at 100 in the manual runs).
  - Simulator: `tracks/pink_mat.json` traced from the owner's photo (photo used as texture,
    colours matched to the FPV camera), `VehicleParams` preset `xk6401_measured()`, and
    `sim_run.py --live-config` (the live pink-mat setup). See HARDWARE_FACTS 5.2 / 3.1.
- **Evidence:** replay of run 7: lock held through the U until the road was centred (frame
  204); run 9: no lock at the wrong-side frames; run 8 first turn still commits. Real run 10
  (`20261222_215441_car`): passed the run-9 spot, then stalled at lock with throttle 0.46.
  Simulator with `--live-config --keep-going` shows the same failure kinds (departures,
  shortcuts, long commits).
- **Status:** opt-in flags; not yet a full real lap. Next: dedicated dash detector, evaluated
  against the owner's manual lap and in the pink simulator.

## D-046 — Stand-alone dash tracker, dash-based commit release, recalibrated car model (2026-12-22, WIP)
- **Why:** the owner asked for a centre-line follower that really follows the dashes. On the
  manual lap the old detector had a dash chain in 0–32% of turn frames.
- **What (all opt-in):**
  - `perception/dash_tracker.py`: dark marks (darker than the local background, no colour
    assumed, hysteresis), projected to the ground, dash = short/thin/elongated, chained near→far
    with bend/axis limits; path, heading change, turn cue. 2–3 ms per frame.
    `--det-param dash_track=1` uses its path when it agrees with the road (or there is no road
    fit) and its turn as a "chain" cue; `LaneEstimate.centre_line` carries the near dash line.
  - `commit_release_dash=1`: end a turn commitment only when the dashed line is near (≤ 3 cm) and
    aligned (≤ 25°) or already points to the other side. `corner_min_throttle` (0.5: the car
    stalled at lock with 0.46).
  - `xk6401_measured()`: right lock 27°, left 12°, K_real 30, lock dead zone 0.47 (fits the
    overhead arcs, the manual U-turns ~41°/s, the stall at 0.46). PROVISIONAL.
  - Pink texture: the car in the photo is painted out (`--car-box`).
- **Evidence (manual lap 20261222_213446_car):** chain ≥ 2 in 74% of frames (turn 1 74%, left
  section 85%, U 47%, last right 44%). Pink simulator, `--live-config` +
  `dash_track=1 corner_min_throttle=0.5 commit_release_dash=1 chain_trigger_m=0.20 corner_max_s=6`:
  turn 1 and the first U-turn completed; then a shortcut in the left section (jumps to the
  adjacent road) and wrong way. No full simulated lap yet; not tried on the real car.

## D-048 — SI units throughout; measured camera height (recovery R1, P1, 2026-12-22)
- **Why:** finding C. The camera used an "effective" height of 0.0209 m fitted to an assumed 0.14 m
  class road; the pink mat (taped 0.113–0.124 m) read 0.072 m, and the simulator / live parameters
  were then kept in a 0.73 "camera-model" scale.
- **What:** camera height = measured lens height 0.032 m. All perception length parameters
  (DetectorParams, TraceParams, DashParams, a few literals) converted once by 0.032/0.0209 = 1.531,
  so the image-space behaviour is unchanged. Width prior generic (0.14 m, range 0.08–0.30), never a
  mat constant. Pink track rebuilt in metres from the taped width (lap 2.96 m; the car-length scale
  gives 5.8 % less). `xk6401_measured()` in SI. `sim_run --live-config` in SI with auto width.
- **Evidence:** manual lap, old vs SI: identical valid % and dash-chain % per section; start-straight
  width 0.071 → 0.109 m. 342 tests pass (synthetic geometry in tests converted to SI).
- **Open:** lens model not calibrated (KI-36); class mat width (KI-46); width drift (KI-47); left lock
  12–18° (KI-43). Pink sim with the live setup: 0/3 valid laps (baseline for the next steps).

## D-047 — AI and MPC frozen; classical pipeline only (owner, 2026-12-22)
- **Why:** the assignment does not require neural networks, imitation or reinforcement learning;
  the priority is one reliable physical lap < 60 s, then unseen tracks, then speed.
- **What:** the live session offers classical perception and Pure Pursuit (primary) / PID
  (comparison) only; neural / hybrid perception, the learned controller and MPC are refused with
  HTTP 409 "frozen" and no model is ever loaded; `live_server --learned` removed, `--controller`
  limited to pure_pursuit|pid; the Label page (M6) is no longer in the menu (still served);
  `benchmark.py` defaults to pure_pursuit,pid. All AI / MPC code, models, scripts and tests are kept.
- **Assignment check:** autonomous driving, manual control, e-stop, recording, lap CSV, timing,
  web app, simulator, Track Studio and calibration tools are unaffected.
- **In focus:** camera calibration, low-latency video, colour-independent classical vision, connected
  road + ordered local path, early sharp-turn detection, calibrated asymmetric dynamics, Pure Pursuit,
  PID baseline, adaptive speed, latency compensation, automatic parameter optimisation, physical laps.

## D-049 — One vehicle model, one experiment profile (recovery R1, P2, 2026-12-22)
- **Why:** finding A. The controller predicted with a symmetric 25 deg / 0.83 m/s model while the
  simulator drove the measured asymmetric car; live and sim settings were separate flag lists.
- **What:** `NominalModel` now has the simulator's physics (left/right lock, dead zone rising to full
  lock, understeer) and `NominalModel.from_vehicle(VehicleParams)`. `configs/profiles/pink_v1.json`
  holds camera, car raw settings, vehicle, latency, cap, perception and controller;
  `live_server --profile` and `sim_run --profile` read the same file; `xk6401_measured()` reads it
  too. The effective profile is saved with every race (session meta) and every sim batch.
- **Evidence:** tests check that the controller model equals the simulated car for every command and
  speed, and that the live session and the sim plant build identical models. Pink sim, profile
  pink_v1, 6 seeds: 0 valid laps (one lap 31.6 s with 6 departures) - baseline before P3-P6.

## D-050 — Controller history = transmitted commands (recovery R1, P3, 2026-12-22)
- **Why:** finding B. The ego-motion history stored the controller's request (e.g. throttle 0.546)
  although the supervisor capped it to 0.5, and manual / stop commands never entered it.
- **What:** `PathController.note_applied(t, cmd)`; the live session and the simulator runner call it
  with the supervisor's approved command every loop. It replaces the request recorded at the same t,
  appends later ones, never rewrites the past. History stays bounded (deque 512 + history_s).
- **Evidence:** `tests/test_recovery_regressions.py` (cap, stop/manual, prediction). Pink sim with
  pink_v1: 0/6 valid laps, unchanged as expected (turn logic is P5-P6).

## D-051 — Oracle feasibility check, evaluation only (recovery R1, P4, 2026-12-22)
- `racelab.simulation.oracle` + `scripts/oracle_check.py`: drives the simulated car with privileged
  ground truth (pure pursuit on the centre line or a footprint-safe minimum-curvature line) using the
  vehicle's own command mapping; output is labelled ORACLE and never enters a benchmark or the live
  path. `tests/test_no_privileged_access.py` (referenced since M3 but missing) now enforces that
  controllers / perception / live / web / safety / hardware / video never touch ground truth
  (allow-list: SimPlant.info lap display).
- Result: KI-48. Next: measure the car's turning (left/right lock, understeer) before tuning anything.

## D-052 — Vehicle model from the owner's manual lap; profile pink_v2 (recovery R1, P7, 2026-12-23)
- **Why:** KI-48 - the oracle could not drive the pink track with pink_v1, yet the owner drove it
  manually, so the model was wrong, not the car.
- **What:** `scripts/vehicle_from_video.py` measures turning from recorded drives (no hardware).
  `configs/profiles/pink_v2.json`: right lock 38 / left 18 deg geometric with K=30 (= effective 31 /
  12.5 deg at the measured speeds), v_max 0.6, dead zone 0.40 also at lock. pink_v2 is the default
  for `--live-config`, `xk6401_measured()` and `oracle_check.py`; v1 kept.
- **Evidence (ORACLE, never scored):** pink_v2, left 18: valid laps on the best line at 0.06 / 0.08 /
  0.10 m/s (36.7 / 28.9 / 24.2 s), centre line at 0.06 / 0.08 m/s; faster leaves the road.
  Camera pipeline in the sim with pink_v2: 0/6 valid laps -> the remaining fault is turn detection /
  control (P5-P6), not the car.

## D-053 — Ordered centre path (march) and explicit turn state machine, opt-in (R1-P5/P6, 2026-12-23)
- **Root cause found (diagnostic, oracle drives, perception compared with ground truth):** the
  centre path is the main fault. Error on straights ~7 mm, before / in turns 17-68 mm (road half
  width 59 mm); in sharp turns the detector even marks itself invalid (row-count confidence) and
  inside the U-turns the road region leaks past faint lines. Pure Pursuit aimed 0.09 m ahead
  (straight-line distance) and 0.28 m with a turn hint - across an 8 cm hairpin.
- **What (all off by default, DetectorParams.centre_march / ControllerParams.fsm):**
  `centre_march` walks the ridge of the road region's distance transform from the raw near-car
  centres (fallback: seed), stops when the corridor is too narrow or leaks (wider than 1.6x),
  confidence from its length. `fsm`: FOLLOW (Pure Pursuit, target by ARC LENGTH, speed from path
  curvature) -> TURN (full lock to the side of the last sharp turn seen on the path, crawl) ->
  FOLLOW only after 2 credible paths (start within 0.6 road width of the car), TURN > 4 s -> LOST
  (stop, no auto-resume).
- **Evidence:** static placements every 5 cm: valid 87 % -> 100 %, p90 error 72 -> 62 mm.
  Closed loop pink sim (pink_v2, march + fsm, lookahead 0.05 m, no camera artefacts): laps
  completed 6/12 (34.5-48 s) where all previous configurations stopped at turn 1, but every lap had
  1-6 departures -> 0 valid laps. Remaining fault: the region leak inside the U-turns (car follows a
  straight path through the U). Invalidating leaked frames made it worse (3/12) and was reverted.
- **Next:** a perception fix for the leak (stop the road region at the edge lines even when they are
  faint in the BEV), then per-turn gates. Not yet in any profile; no physical run.

## D-054 — Arc-selection ("tentacles") controller — **PROPOSED, not accepted** (2026-12-23)
- **Proposal (from the cloud session):** instead of fitting a centre line and aiming Pure Pursuit
  at it, roll out ~11 constant-steering arcs of the calibrated (asymmetric) vehicle model, test each
  against the BEV road region (edge lines are walls, leaving the view is "unknown", only road
  connected to the car counts), pick by free distance + small clearance / dash / smoothness terms,
  speed from the chosen arc. When no arc is free: continue the last turning arc at crawl
  (throttle >= 0.5 on the car), commanded-yaw budget 200 deg, then latched LOST.
- **Prototype:** `src/racelab/controllers/arc.py` (`arc`, opt-in; simulator, benchmark and replay
  only, NOT offered by the live server). Detector exposes its BEV road grid
  (`LaneEstimate.road_grid`); arcs are moved to the pose at actuation time (latency), tested with the
  car's 4 body corners; centre-line dashes (small non-road blobs) are not walls.
  `scripts/replay_controller.py` replays recorded drives through any controller (open loop).
- **Evaluation (all measured 2026-12-23; numbers in PROJECT_STATUS "R1 arc evaluation"):**
  pink simulator (`--live-config` camera, vehicle, latency), 10 seeds each, no valid lap for any
  controller; clean distance to the first departure median 0.62-0.70 m for arc vs 0.64-0.65 m for
  Pure Pursuit (lap 2.96 m). Replay of the owner's manual lap: steering side agrees with the human
  in 19 % of human full-lock frames (Pure Pursuit 45 %). On real frames arc never chose more than
  0.4-0.6 of the lock in the U-turns (needed: full lock).
- **Why it under-performs (observed):** free distance in a ~0.3 m wide view rewards gentle arcs
  that stay in the visible road longer, even when they leave the road just beyond the view; the
  sharp arcs that the hairpins need hit the edge line within a few cm, and on real frames the far
  road region is noisy, so the arc enters TURN / LOST often (37 latched stops on the manual lap
  replay). It does not fix the actual root cause found in D-053 (the road region in the U-turns).
- **Status:** not adopted; kept opt-in for reference. Defaults unchanged. No physical run.

## D-055 — Lane memory with line labelling and blind turn continuation — **PROPOSED, opt-in, not accepted** (2026-12-23)
**Idea (owner):** once a turn starts, keep turning in its direction while the dashed line is out of
view; remember the road, label each visible line (left edge / dashes / right edge) by its offset
from the remembered centre, and take the centre from whichever line is seen.
**Implementation:** `controllers/lane_memory.py` (LaneMemory) + `ControllerParams.lane_memory`
(default False). The detector exports dark-line cells as `road_grid[5]`. A confident detector path
re-anchors the memory; corrections larger than 0.4 w in one frame are rejected; implausible widths
(outside 0.07–0.20 m) are ignored. Blind with a turn in progress: hold the last steering at crawl
speed up to 200° of yaw or 4 s, then latched stop (no auto-resume). Lane-mode speed cap 0.10 m/s.
**Measured (sim + replays, 2026-12-23):**
| | pink_v2 baseline | lane memory |
|---|---|---|
| pink sim, 10 seeds, laps | 0/10 | 1/10 (35–38 s, still with departures) |
| first right turn (s≈0.6) passed | 0/10 | ~4/10 (rest leave at s 0.71–0.77) |
| first U-turn (s≈1.3) | — | all that reach it leave (peak 370–410 mm) |
| held-out 50 tracks, clean | 92 % | 78 % |
| manual-lap replay, side agreement | 46 % | 9 % |
**Decision:** kept as opt-in for further work; not adopted (worse on held-out and on real frames).
Not tested on the car.

## D-056 — Calibrated fisheye lens model (intrinsics 2026-12-23) — **PROPOSED, opt-in** (2026-12-23)
**Data:** laptop-screen checkerboard (9×6 inner corners, 26.8 mm squares), 113 live-stream frames
(1280×720), `recordings/calib/intrinsics_20261223_162626/`; recorder `scripts/record_calib.py`
(video only); fit `scripts/calibrate_intrinsics.py` → `configs/camera/xk6401_intrinsics_20261223.json`.
**Result:** fisheye (Kannala-Brandt), RMS 0.49–0.59 px, fx ≈ 576–581 px, HFOV ≈ 112°, VFOV ≈ 68°
(cloud and local fits agree within ~1 % in ground distance; see HARDWARE_FACTS §3).
**Implementation:** `CameraModel(model="fisheye_kb", K, D, calib_size)`; `CameraModel.with_fisheye(file)`
keeps the pose and swaps the lens; a camera JSON may name `intrinsics_file`. Tests
`tests/test_camera_fisheye.py` (round trip, exact match with `cv2.fisheye.projectPoints`).
**Finding:** vs the current equidistant-120° model the ground scale changes by only 0.5–5.5 % →
not the cause of KI-36.
**Decision (proposed):** keep "equidistant" as the default. Switch to the calibrated lens only after
part B (mount height/pitch/roll from a floor target) and an offline replay comparison on recorded races.
**Update 2026-12-23 (part B):** mount pose measured on the pink board (h 29.6 mm, pitch up 5.5°, roll
−0.45°, horizon 0.573 H; `configs/camera/xk6401_pose_20261223.json`, validated by the owner's distance
dots to ~1 mm). Road width on pink-mat races: lens + pose 119–134 mm vs current 105–114 mm vs tape
113–124 mm. Still Proposed: switching changes every metric parameter's meaning by ~+15 % on the
mat, so it needs the offline replay comparison (and re-checked controller/sim gains) before adoption.

## D-057 — Dash tracker: split merged dashes, chain by dash positions — **PROPOSED, opt-in** (2026-12-23)
**Problem (new track, runs 20261223_172348 / _173131):** far dashes merge into one long dark blob in the
image and were rejected as too long to be a dash; one slanted hand-drawn dash bent the chain.
**Change (DashParams / DetectorParams, defaults = old behaviour):** `split_thresholds` / `dash_split`
(re-threshold a long thin blob at 1.25–4× min_contrast, keep the first split with ≥ 2 dashes);
`link_dir_weight` / `dash_link_dir_weight` (0.85: next-link direction from the dash positions, not
one dash's slant); `similar_len_factor` / `dash_similar_len` (length filter, best left 0);
`dash_max_bend_deg` exposed.
**Measured (recorded frames, 340):** chain ≥ 3 dashes in 113 → 230 frames (split + similar 0 + bend
40). Not yet tested in a live run; not tested on the held-out benchmark.

## D-058 — Run 3 fixes: latched path-lost stop; dash chain near the car; no forced turn-in — **latch: on by default; the rest PROPOSED, opt-in** (2026-12-23)
**Problem (run 20261223_174356):** (a) after a lost path the session stayed ARMED and the car drove off
when it was put back by hand; (b) at the first right turn it cut over the inner line, twice;
(c) the dash path was wrong in the bend (owner: frames at 3.0 s and 44.5 s).
**Causes:** (b) `chain_trigger_m` 0.184 forced full lock ~18 cm before the bend while the right turn
radius is ~7 cm, and `commit` held it ~1.1 s although the dashes were visible. (c) A dash close to the
car is wider than the 11 px closing kernel and vanished, so the path was extended back from the next,
slanted dash; the chain start was remembered as x at z 0.12, which a sharp bend crosses twice, so the
chain was read from its far end (wrong side) and then rejected against the leaking road region.
**Change:** `SessionConfig.lost_stop_s` 0.5 / `blind_stop_s` 1.5 (auto mode -> latched FAULT, 0 = off).
Opt-in: `dash_near_close_px` (second kernel close to the car, results merged), `dash_path_memory`
(start the chain along the previous path), `dash_trust_frames` (tracked chain beats the road region).
Run 4 settings: these at 31 / 1 / 2 with `chain_trigger_m=0 commit_enable=0 turn_lookahead_m=0.15`.
**Measured, recordings (chain start < 10 cm from the camera / turn-side flips):** run 3: 566 -> 930 of 1496
frames / 24 -> 0; run 2: 100 -> 216 of 314 / 7 -> 0; manual lap 20261222_213446: 309 -> 454 of 754 / 2 -> 0.
**Measured, simulator (4 synthetic pink tracks, 90 deg bends of 5.5 / 8 cm radius, latency 0.12-0.18 s,
12 runs, new detector):** run 3 controller settings 0/12 laps, 12.2 m in total; run 4 settings 4/12, 24.2 m
(8 cm right bends 3/3, 5.5 cm 1/3). The two tracks with a left bend gave no lap; on the 8 cm one the
oracle also leaves the road at 0.10 m/s, so that is a steering limit.
**Not tested:** the car; `pink_mat` / held-out benchmark with these options. Rejected on the way: one
kernel per image row range (the seam cut dashes; sim departures after ~0.1 m).
**Update after live runs 4 and 5 (2026-12-23):** run 4 (these settings, counter-clockwise) failed at the first, left
bend and later flipped to full left inside a right bend. Changes: `SessionConfig.seen_again_s` 0.3 (single valid
frames no longer restart the latch timers; on by default); `chain_side_lock` (opt-in: the far end of a short path
cannot overrule the side the dashes showed within `chain_memory_s`); profile `pink_v2_fast.json` with all the
options above, `v_cap_mps` 0.16 (throttle 0.464 instead of 0.5) and `turn_lookahead_m` 0.20.
Simulator with that profile's vehicle model (right-bend tracks 5.5 / 8 cm, latency 0.12-0.22 s): 6/8 laps, against
2-3/8 for the other low-speed variants and 0/8 without the speed limit. **Run 5** (clockwise, one run): three full
laps, ~15 s each. Direction, throttle, lookahead and side lock changed together, so the gain cannot be
attributed to one of them. Not tested: repeatability, counter-clockwise with this profile, `pink_mat`, held-out.

## D-059 — U track: follow two dashes, no road-region fall-back in a turn — **PROPOSED, opt-in** (2026-12-23)
**Problem:** with the run 5 profile the simulator leaves the pink U track at the first U-turn (s 1.35 m). There only
one or two dashes stay in view; the detector needed three and fell back to the road region, which leaks over the
edge line. When the dashes left the view on the right, a new chain started on the LEFT, on pieces of the edge line.
**Change (all off by default, on in `configs/profiles/pink_u.json`):** `dash_short_chain` 2 (a tracked chain may
have two dashes), `dash_hold_frames` 30 (report "no lane" instead of the road region while the dashes are out of
view; the controller finishes the turn on its memory), `dash_exit_frames` 30 (no new chain on the other side).
**Measured, real manual lap 20261222_213446 (open-loop replay):** steering on the human's side in 79 % of the full-lock
frames (run 5 profile: 72 %), wrong side 13 % (18 %); in both U-turns the path lies on the dashes in the frames
viewed. Longest time without a lane in the U-turns < 1 s. Run 5 recording: unchanged (22 invalid of 1473).
**Measured, simulator, 0.10 m/s, 12 runs (6 seeds x 2 latencies):** 9 laps, 7 of them with at most 9 mm over the line,
~30 s per lap. A repeat of one of these runs gave 27 mm instead of 8 mm, so treat the counts as rough. 0.13 and 0.16 m/s: 0/6 clean each. Oracle at 0.08-0.10 m/s also touches the line (1-16 mm).
**Risks:** (1) in the simulator the car is without a lane for ~2 s in a U-turn, longer than the 1.5 s safety stop, so a live
run may stop there; (2) throttle ~0.44 may stall at full lock (KI-49); (3) the 5.5 / 8 cm test tracks got worse with
these options, so they stay out of `pink_v2_fast`.
**Tried and rejected:** a one-dash chain (replay 67 % / 27 % wrong side); dropping dashes with small gaps as broken edge
line (run 5 recording: 1428 -> 854 frames with a chain).

**Update after the first live run on the U track (20261223_183656, 9.5 s, no lap):** the first bend was driven well; in
the first U-turn the car left the mat and the latched stop worked ("no valid lane for 1.5 s"). Two causes, both seen
in a replay: (1) the look-ahead was switched off inside the U because the point "6 cm ahead" was found on the far leg
(steering fell to -0.14 at 6.57 s) -> now the first such point along the path (bug fix, only active with
`turn_lookahead_m`); (2) once the dashes left the view, the border mat/floor was chained as dashes and the car was
steered left -> `dash_side_colour` 15 (a mark with different colours on its two sides is not a dash; opt-in) and a new
chain must start on the turn's side (`dash_exit_frames` now 20).
Replay of that run: U entry 0 of 35 frames to the left (was 3), full right kept until 7.7 s. Run 5 recording unchanged.
Manual lap: 79 % / 16 % (was 79 / 13). Simulator, 0.10 m/s, 12 runs: 9 laps, 4 within 10 mm over the line (was 9 and 7).

**Update after U-track runs 2-4 (20261223_184709, _184954, _190054; no lap):** three more controller options, all off by
default and on only in `pink_u`:
- `path_bend_deg` 30: the turn side comes from the heading along the path, not from a fit x(z), which fails when the dashes run
  across the view. Manual lap 81 % / 13 % (was 79 / 16).
- `weak_turn_lookahead_m` 0.30: turns to the side with the clearly smaller lock (taken from the vehicle model) start earlier.
- `turn_look_along_path`: the look-ahead fix above, now opt-in, because it is shared code (owner's concern: no change may
  hurt the other track).

Simulator, 12 runs each: `path_bend_deg` alone 11 laps, plus 0.25 m 11, 0.30 m 12, 0.35 m 12. But every lap is now 30-74 mm
over the line once (mostly ~35 mm near s 2.14 m), where 4 of 12 were within 10 mm before. Not explained yet.
Easy track: `pink_v2_fast` is unchanged. Replay of run 5 with the current code differs from the driven steering by > 0.2 in 34 of
1473 frames (2.3 %); replaying a U run with the same code as driven gives 15 of 359 (4 %), so this is replay noise.

**Update (2026-12-24, offline):** `dash_hold_frames` 1000 in `pink_u`: no fall-back to the road region while the dashes are
gone; the 1.5 s latched stop decides. Simulator: identical results with 30 and 1000 (8 runs), so it neither proves nor disproves the change.
**Simulator vs real car:** the ~35 mm excursion near s 2.14 m is a cut over the INSIDE line in a right U-turn; the real car ran
wide to the OUTSIDE. Measured on the U runs (`vehicle_from_video.py`, PROVISIONAL): full right 0.061-0.066 m rear radius at
0.075-0.091 m/s (model 0.069 m, fits), straight ~0.15 m/s (model 0.10), command -> motion lag 6-8 frames (~0.25-0.3 s).
With these values in the simulated car only (`sim_run.py --plant-param`, new) it still completes the lap in 8 of 8 runs, so the simulator
does not reproduce the real failures; do not tune the U track on it alone. `turn_lookahead_m` 0.14 cuts the excursion to
0-1 mm in 3 of 4 runs but raises the blind time to 1.5 s (= the latched stop), and turns in later: not adopted, 0.20 stays.

## D-060 — Latched stop when the car is not on its start surface — **PROPOSED, on in the two pink profiles** (2026-12-24)
**Problem:** a lifted car stayed ARMED for ~2.5 s because the ceiling gave a "valid" lane (run 20261223_190054).
**Change:** `surface_stop_s` (session; profile `safety.surface_stop_s`; default 0 = off). The median colour (Lab a, b, no brightness) of the
patch in front of the car is learned from the first 10 frames of each autonomous start; if it differs by more than 60 % of its
chroma for 0.4 s -> FAULT, Acknowledge + Start needed. No fixed colour. On a grey mat (chroma < 15) it stays off.
**Checked** on 23 real recordings (offline, not on the car): stops in 14, and in all 14 the frame shows the floor in front of the
car or the car in the air. No stop in the 60 s easy-track run (3 laps) or the 52 s manual U-track lap. The lift is caught at 18.3 s instead of 20.5 s.
**Limits:** useless on grey mats; a car that faces the bare floor for 0.4 s at the mat edge is stopped even if its wheels are on the road.

**Update after run 20261224_141414 (U track, 11.2 s, no lap):** the car was still on the road and turning when the 1.5 s blind
stop fired; the dashes were coming back into view. The owner's photo of the stopped car confirms it: fully
between the lines, about 45 deg of the turn left. New `safety.blind_corner_stop_s` (default 0 = off, 3.0 in `pink_u` only): the blind
limit is 3.0 s while the controller is finishing a turn AND the surface check confirms the start surface; otherwise 1.5 s as before.
This loosens a safety stop. Replay of 20 recorded autonomous drives: every "floor / lifted" stop is unchanged; three old runs that circled
on the mat would stop 1.6 s, 5.3 s and 11.2 s later than before.

**Update after run 20261224_175653 (stopped in U-turn 2 by the 3.0 s limit, still on the road and turning):** new `safety.blind_turning_stop_s`
(default 0 = off, 5.0 in `pink_u` only; controller `corner_max_s` 5.5 to match). The 3.0 s limit is extended only while the measured floor motion shows
>= 10 deg in the last second towards the side steered, <= 120 deg since the line was last seen, and the surface check confirms the start surface.
This loosens a safety stop further. Replay of 18 recorded autonomous drives: no stop changes. The recording ends at the stop, so it cannot show that
the car would have finished the turn. Not driven yet.

## D-061 — Know the turn before it leaves the view: turn planning + remembered road shape — **PROPOSED, opt-in (pink_u only)** (2026-12-24)
**Idea (owner):** the camera sees the whole U before the car is in it; recognise the turn and its shape early and
drive it although the dashes are then out of view. Also the way to higher speed.
**Trigger:** run 20261224_141743 (23.0 s, no lap; best so far): first bend, U-turn 1 and both left bends driven, failed in
U-turn 2. (1) Coming out of the left bend ~7 cm to the inside, the look-ahead point was straight ahead, full right only at
21.3 s; (2) once the dashes were out of view the exit side expired and a floor joint was taken for dashes -> full left.
**Implementation (all default off):**
- `turn_plan_margin_m` (0.03): each frame the turn at full lock is computed ahead (model radius, speed measured from
  the floor, delay 0.15 s + steering time constant 0.20 s, PROVISIONAL fit on that run); full lock starts when starting
  now would already come within the margin of the outside of the dashes. Only the bend counts, not an offset before it.
- `perception/path_memory.py` (`dash_path_memory_m` 0.15): floor optical flow gives the car's motion; the seen dash path is
  moved with it, the far part is kept. `memory_mode` 3: follow it while dashes are in view, full lock when they are not.
- `dash_exit_keep` / `dash_surface_rel`: an unconfirmed chain cannot change the turn side; marks on another ground are dropped.
- Session: status "memory" has the same 3.0 s limit as "corner"; the remembered path never counts as a valid lane.
**Measured on real recordings (replay, not driven):** memory error, autonomous U-track runs: median 4 mm after 0.5 s,
6-10 mm after 1 s, 10-16 mm after 1.5 s, but p90 60-90 mm after 1.5 s -> not trusted for a whole blind U-turn. It drifts
to the inside of turns; `dash_path_yaw_gain` 1.08 (PROVISIONAL) reduces that; the calibrated lens does not explain it.
U-turn 2 of run 141743: full right asked for at ~20.2 s instead of 21.3 s, and no switch to the left.
**Simulator with the measured car (v_max 2.25, left lock 14.3 or 12.5 deg, latency 0.15 / 0.20 s):** before (3 seeds or more)
worst excursion 37-55 mm. Final settings, 8 runs: 7 laps, excursion 9-22 mm in six of them, 66 mm in one; one run stuck at
the start (false first chain). With `memory_mode` 2: 12/12 laps, 7-26 mm, but its blind part was wrong on run 141414.
**Not adopted:** faster straights (`memory_straight_mps` 0.20): 2 of 6 runs left the road (98 and 255 mm). Stays 0 until
a real lap. The frozen MPC (D-047) is not used.
**Easy track:** `pink_v2_fast` unchanged; replay of run 20261223_181004 is identical to before this change.
**Update 2026-12-24, driven once (run 20261224_145708, 11.7 s, no lap) - a bug in this change:** in the middle of U-turn 1 the
planner commanded full LEFT for 0.4 s (8.2-8.6 s) although the dashes in view bent right. The remembered path still held the part the
car had already passed; after cutting the corner it swung ~4 cm to the car's left and was read as the next bend. The car ran wide over the
outer line, then the 3.0 s latched stop fired. It had been replayed before the run, but not checked for the planner's side.
Fix: with dashes in view the remembered path starts at the first of them; the planner can never turn against the bend in view.
Check on six recordings (incl. the manual lap): frames where the planner's side is against the dashes in view: 0
(before the fix: at least the 10 frames of this run). Tests in `tests/test_path_memory.py`.
**Speed hold (`speed_hold_mps` 0.12, pink_u only):** with a charged battery the same throttle 0.44 gave ~0.19-0.21 m/s instead of ~0.15.
The throttle is now trimmed (max +-0.03, learned on straights only) to a speed measured from the floor. Simulator, three battery
levels x latency 0.15/0.20 s x 3 seeds: 18/18 laps, excursion 11-27 mm. 0.15 m/s ran off in the left bend; 0.10 stalled at full lock.
A throttle push against stalling was tried and removed (ran wide in left bends). Risk on the car: may stall at full lock.
**Update 2026-12-24, run 20261224_153155 (22.8 s, no lap):** U-turn 1 was driven with the planner (fixed side). Lost in the left bends
after it. Placed on the track map by floor odometry (PROVISIONAL): on the centre line at 15.7-17.5 s, over the outer line from ~18.5 s,
then between two roads. Three causes, each fixed behind its own option (pink_u only):
1. The planned turn ended once < 60 deg was left: steering eased to about -0.87 at 16.0-17.3 s, radius 0.30 instead of 0.19 m.
   `turn_plan_keep_deg` 30: a turn under way is held.
2. Left turns were predicted too optimistically (-41 mm grew to +33 mm). `turn_plan_k_left` 5.0 1/m (measured 4.0-6.2 in three runs),
   `turn_plan_weak_deg` 40, `turn_plan_weak_margin_m` 0.05. The margin starts the turn only ~1 cm (0.1 s) earlier: further away the
   planned arc does not reach the bend yet. The held lock (1) is the larger effect.
3. At 19.0 s the dashes came back, read from their far end: steering to the right in a left bend. `dash_memory_tol_m` 0.03: a line found
   again must start on the remembered path. Also: no planned turn while the line starts > 8 cm on the other side.
Owner's hypothesis (walls without dashes = not the road): the car was indeed between two roads, but that rule already held there
(confidence 0 at 18.5-18.9 and from 21.7 s); the wrong steering came from real dashes.
Replay of this run: full left held from 14.0 to 20.6 s. Planner side on seven recordings: 3 single frames against the dashes in view.
Simulator (3 battery levels x 2 latencies x 3 seeds): 18/18 laps, excursion 10-22 mm. The simulator did not show this failure before the fix
either, so it is no proof for the real left bend. Not driven yet.
**Update 2026-12-24, run 20261224_154933 (20.2 s, no lap; furthest so far):** U-turn 1 and both left bends were driven, but ~6 cm wide; the
car reached U-turn 2 from outside the line, left the mat and was stopped (1.5 s without a lane; the longer limit does not apply off the mat).
Causes: (a) the planner predicted only 2.2 s, a left bend takes ~4 s, so its end was never seen; (b) the car came out of U-turn 1 about 5 cm
to the left of the line, i.e. on the inside of the next bend, because the lock was eased to 0.3-0.5 in the middle of U-turn 1.
**"Can I make this turn?" (owner's idea), pink_u only:** `turn_check_m` 0.03 - before a bend, 7 start times x 2 lane positions are
simulated with the measured steering. If keeping to the line ends > 3 cm off, the car first keeps `turn_check_shift_m` 0.02 to the OUTSIDE
of that bend (left before a right turn, right before a left turn). For the weak side it also picks the start of full lock.
Synthetic 90 deg left bend: best possible offset 48 mm from the inside, 9 mm from the outside. `turn_plan_horizon_s` 5.0 (weak side only),
`turn_plan_hold_margin_m` 0.05: a U-turn under way is not eased (replay of four runs: lock held through U-turn 1; 0.065 stalled in the simulator).
This is a small look-ahead check, not the frozen MPC (D-047). It costs ~5 ms per frame while a bend is in view and no turn is under way.
New `sim_run.py --start-s / --start-lateral / --start-heading`: started 4.5 cm inside the line right after U-turn 1, the simulator now shows
the same failure as the car - with the old AND the new settings. So the fix depends on leaving U-turn 1 well; from that spot there is no rescue.
The longer lock first stalled the simulated car with a charged battery (3 of 6 laps): the speed hold had lowered the throttle on the straight and
kept it in the turn. The trim no longer lowers the throttle at full lock. Simulator afterwards: 18/18 laps (charged and normal battery with this
change, low battery just before it, where the trim is upwards), excursion 17-30 mm - more than the 10-22 mm before, because the car now cuts the U-turns.
On the car it drifted OUT of them, so this is on purpose, but it is a trade-off and not proven. Not driven yet.
**Update 2026-12-24, run 20261224_164426 (17.3 s, no lap):** U-turn 1 and both left bends driven, off the mat in U-turn 2 (surface latch stopped it).
Full left was commanded without a break from 10.2 to 15.0 s; measured radius 0.187 m (video odometry, PROVISIONAL; right: 0.071 m). The car
again left U-turn 1 about 6 cm to the left of the line, where the left bends cannot be made.
Cause: at 9.07 s the line was seen 15 cm to the right, then went out of view, and the blind-corner rule steered into the NEXT bend (left).
Fix (pink_u only): `rejoin_off_m` 0.04 - steer back to where the line was seen last. Replay: 0.7-1.0 right instead of -0.3..+0.3.
Also: a planned turn now keeps at least the blind-corner throttle (the simulated car stalled at full left with 0.418-0.422).
**Left lock (owner's question: was this the strongest left it can do?):** normalized -1 is raw 64, but the stand sweep saw wheel movement down to
~56 (+-8, by eye), so there may be a little more. New `--steering-left-raw` / profile `car.steering_left_raw` (48 or more), default off, effect on the
car UNKNOWN. Simulator, started 3 cm inside after U-turn 1: 0/4 laps with today's lock, 4/4 with an ASSUMED 18 % larger one.
**Update 2026-12-24, A/B test of the left lock (owner's idea), same code and start place:**
| | run A 20261224_170744 | run B 20261224_170959 |
|---|---|---|
| raw value for full left | 48 | 64 (default) |
| full-left radius, video odometry (90 % range) | 0.165 m (0.149-0.183), only 48 deg of turning | 0.196 m (0.175-0.214) |
| off the line in the left bends | ~3 cm | ~8 cm |
| end | 22.3 s, U-turn 2 | 28.8 s, U-turn 2 |
Points to raw 48 being stronger, but not proven: the ranges overlap and run B almost stood still at times (0.02 m/s, probably a weak battery).
Up to 0.9 left the mapping is unchanged. Not in the profile yet: use `--steering-left-raw 48`.
**U-turn 2, both runs:** the car came in ~5 cm on the inside, turned right at once, then back left, crossed the line steeply and left the mat.
Checked on the line shapes recorded by the camera (kinematic closed loop with the measured radii, delay and latency; no perception errors): the old
rules give the same right-left-right and 7-10 cm outside. `turn_check_inside_m` 0.03: from the inside the turn starts only when the turn check finds
it clearly better than going on; it may only delay a turn. Result: 1-4 cm outside at 0.06, 0.09 and 0.13 m/s; the car still passes 4-10 cm inside.
`stall_boost` 0.04: up to +0.04 throttle when the car hardly moves (< 0.03 m/s for 0.5 s; back down 5x faster - with 0.05 m/s and a slow way down a charged battery ran 60 mm wide). Simulator, very weak battery: 4/4 laps instead of 2/4.
**Driven 2026-12-24, run 20261224_174448 (raw 48): first full lap on the U track**, ~37 s from Start, both U-turns and the left bends passed; 60 s
without a fault. One run, so not yet shown to be repeatable; the edge lines were very likely touched (see PROJECT_STATUS).

## D-062 — White mat: tell the mat from the floor by brightness — **PROPOSED, opt-in (white_fast only)** (2026-12-24)
**Problem:** a white mat on a grey floor has no colour (chroma 1-4), so every check based on colour is off: the dark gap between mat and floor was
followed as dashes (run 20261221_194302), and a lifted car or one on the floor was not recognised.
**Measured** (white-mat runs of 2026-12-21, Lab L 0-255): mat in front of the car ~174; beside real dashes >= 155; beside marks on the floor or at the mat
edge at least one side <= ~115.
**Change (all default off):** `dash_side_light` 0.68: the ground on both sides of a dash must be at least this fraction as light as the other side and
as the start surface (which follows the lighting slowly). `dash_back_fill`: dashes nearer to the car that lead into the chain are added.
`safety.surface_light_min` 0.72: on a start surface without colour, FAULT after 0.4 s below this fraction of its brightness; coloured mats are still judged by
colour. `speed_hold_mps` 0.16 (a charged battery failed 1 of 2 simulator laps without it, 0.20 failed 2 of 2).
**Checked:** surface stop on 12 white-mat recordings: 6 stops, in all 6 the frames show the car lifted or facing the floor; no stop in the others, including
two standing or slow runs that stayed on the mat. Pink replays unchanged (easy track 0 of 1474 frames, U track 0 of 184).
**Update, before and after the first drive (20261224_182730, 20.8 s, no lap):** faint pencil lines beside the dashes were chained while the car stood on the mat ->
`dash_min_contrast` 70, `dash_min_width_m` 0.003. With them the charged battery failed 3 of 4 simulator laps at 0.16 m/s -> speed 0.13 m/s (12 of 12).
In the last bend two dashes were left in view and the detector fell back to the road colour -> `dash_hold_frames`, `dash_short_chain` 2, `dash_exit_*`,
`path_bend_deg` 30 and `turn_look_along_path` as in pink_u (simulator 6 of 6, one set with a slower steering response). Fix not driven yet.
**Limits:** a light floor tile can look like the mat (floor up to L ~157 in one video when it filled the view). Blind turns stay at 1.5 s. Not driven yet.

## D-063 — Faster on the straights, bends as before — **PROPOSED, opt-in (`speed_straight_mps`, off everywhere)** (2026-12-24)
**Wish (owner):** more speed without driving worse. A higher speed everywhere failed in the simulator (white mat, 0.16-0.20 m/s with a charged battery).
**Change:** on the line in view the car may go as fast as it can still slow down to `v_cap_mps` before the first bend (heading 20 deg away) or the end of
the view: braking 0.10 m/s2 by less throttle only (ASSUMPTION), 0.08 m margin, 0.30 s reaction. Only with >= 5 dashes in view and the car within 3 cm of its line.
The throttle trim learned on a fast straight is not used in the bends.
**Simulator, white mat** (0.20 s latency, 3 seeds; largest distance from the line, road half-width 59 mm):
| | charged | slower steering response (0.25 s), harder than measured |
|---|---|---|
| 0.20 m/s | 3/3 laps, 17-19 s, 18-28 mm | 3/3 laps, 49-102 mm |
| 0.25 m/s | 3/3 laps, 16 s, 48-59 mm | 2/3 laps |
| off (0.13 m/s hold) | not run in this set | 3/3 laps, 21-23 s, 29-67 mm |
0.30 m/s ran up to 24 mm out with a charged battery. Replay of the real drive 20261224_182730: the planned speed falls before every bend.
Pink replays unchanged (0 of 1474, 0 of 910 frames). Order on the car: one clean lap without it, then 0.20, then 0.25.
**After run 20261224_184400 (3 laps without it, 18-19 s):** the car already does ~0.17-0.27 m/s on the straights, so 0.20 will save little; it is a check of the
new code. The time is lost in the right bends (~0.05-0.12 m/s): holding ~0.13 m/s there is the next thing to work on.

## D-064 — Bend plan: steering and speed from the measured radius — **PROPOSED, opt-in (`bend_plan`, white_bend only)** (2026-12-24)
**Wish (owner):** measure the angle of the bend, then compute the steering and the ideal speed for it.
**Measured (run 20261224_184400):** the dash line gives the curvature of both right bends as 8-10 1/m in every lap, before the car enters. The car drove
them at 0.06-0.12 m/s (first bend) with one fixed speed setting, and the last one with steering that came in two pushes.
**Change:** steering = curvature of the line where the car will be when the wheels react + correction for offset and heading, converted with the speed the car
really has (understeer). Speed = the fastest at which the lock still reaches 1.1 x the curvature (this binds in the right bends), braking before the bend, cap `bend_v_max_mps`.
Throttle corrections are learned separately for straights and bends, starting at -0.03 / -0.02 (from the real drive).
**Speed measurement fixed on the way (`dash_motion_edges`):** points on the long edge lines do not show motion along them; stretches read at a third of the true
speed. Each point now counts only across the edge it lies on. Simulator: distance 3.20 of 3.30 m (before 2.72). +3 ms per frame.
**Simulator, white mat, 0.20 s latency, 3 seeds each (lap time, largest distance from the line; road half-width 59 mm):**
| | charged | normal | weak | slow steering response (0.25 s) |
|---|---|---|---|---|
| white_fast | 22-23 s, 17-22 mm | (0.15 s latency) 23 s, 18 mm | not run | 22-23 s, 29-52 mm |
| bend plan, 0.17 cap | 20 s, 27-32 mm | 20 s, 18-22 mm | 20-21 s, 13-22 mm | 21 s, 34-40 mm |
| bend plan, 0.20 cap | 17-18 s, 25-40 mm | 18 s, 16-22 mm | (0.15 s latency) 18 s, 16 mm | 19-20 s, 41-87 mm |
**Limits:** radii, understeer and steering lag are PROVISIONAL; the simulator laps of white_fast took 23 s while the real ones took 18-19 s, so the real gain is unknown.
A tighter correction (`bend_fb_m` 0.10) lost the line once in the simulator; 0.12 is used. Pink replays unchanged (0 of 1474, 0 of 910 frames). Not driven yet.

**First drive (20261224_192121, 60 s, no fault, cap 0.17):** three laps again, 18.3 / 18.0 / 18.8 s (white_fast: 18.9 / 18.2 / 17.9; +-0.5 s), so not faster.
Steering activity 22 % lower (0.80 instead of 1.03 per s). Distance from the line: median 11, 95 % 36, max 74 mm (before 8 / 34 / 69), the maximum again in the last right bend.
**Correction:** with the corrected speed measurement both drives did 0.15 m/s in the right bends and 0.19-0.20 on the straights. The "0.06-0.12 m/s in the bends"
given above, in D-063 and in PROJECT_STATUS came from the faulty measurement.

## D-065 — Faster on long straights (`bend_v_straight_mps`) — **PROPOSED, opt-in (white_sprint only)** (2026-12-24)
**Wish (owner):** go faster on long straight lines.
**Measured (runs 175653, 184400, 192121):** delay 0.25 s (video included), then a time constant of ~0.2 s; the strongest slowing seen is ~0.09 m/s2, but it was never asked to brake harder.
**Change:** where the line's curvature over 10 cm is below 1.2 1/m the cap is `bend_v_straight_mps` (0.30); `bend_v_max_mps` (0.17) then holds for bends only. The car brakes
(0.15 m/s2, ASSUMPTION) for the next bend in view and for the end of the view, and speeds up only when it has nearly finished turning.
**Simulator (white mat, 0.20 s latency):** 0.30: 17-19 s instead of 20 s with a normal or charged battery, same distance from the line (18-32 mm); weak battery 18 s, 12-22 mm; slow steering
response 18-19 s, 37-46 mm (0.17: 21 s, 39-40 mm). 0.40 brings nothing more: the view ends ~45 cm ahead.
**Replay of run 192121:** 0.27-0.29 planned on the straight, back to 0.17 before the bends. Not driven yet.

**Cap of 1.0 m/s asked for by the owner (2026-12-24), simulator, 2-3 seeds per setting:** the car then picks the speed from how far it sees. Lap 17.6-18.1 s with 0.15 m/s2 braking (planned at most
0.39 m/s), 16.4-17.5 s with 0.30. The safety throttle limit (50 %) holds the real speed at 0.33-0.46 m/s in every case. With the limit at 60-80 % the car reached 0.5-0.9 m/s, laps
of 15.5-18.3 s, but it left the road with late braking or a slow steering response (up to 47 mm). The straight is ~1.1 m and the view ~45 cm, so a higher speed has no room to pay off.
Recommended: cap 1.0, braking 0.15, throttle limit unchanged (`white_sprint` with `--param bend_v_straight_mps=1.0`). Not driven yet.

**Same settings on the easy pink track (2026-12-27, owner's question; stand-still video and replay only, not driven):** with the car standing on the easy pink mat, `pink_v2_fast` took a 1.3 mm scratch for a dash
(a dash there is ~5.4 mm wide) and the path swung right in 131 of 160 frames, so no drive was started. `white_sprint` (0.003 m minimum width, contrast 70): 0 of 160. Replay of run 20261223_181004 with
`white_sprint`: line valid 98.8 % (`pink_v2_fast` 98.5 %), path at 12 cm within 1 cm in 1372 of 1473 frames; of 7 places looked at by eye, 6 the same and one better (35.9 s).
So white mat and easy pink can share `white_sprint`. The U track cannot yet: 0.30 on straights gave 0 of 2 laps, cap 1.0 gave 1 of 2 (one run without a result), today's `pink_u` 2 of 2 (simulator).
Owner asked for a throttle limit of 70 % for the next fast drive (`--max-throttle 0.7`, no profile changed).

**First drive with it (run 20261227_154820, easy pink, `white_sprint`, cap 1.0, throttle limit 70 %):** 60 s, no fault, four full laps by same-view matching: 15.0 / 14.3 / 13.3 / 14.0 s (+-0.3), against 15.4 / 15.6 / 15.2 s
in run 20261223_181004. Offset from the line at the camera: median 12, p95 51, max 68 mm (before: 11 / 60 / 80); line valid 99.6 %. Real speed: steering near straight 0.21 m/s (0.19), right bends 0.13 (0.13), left 0.22 (0.20).
Throttle never went above 0.54 and at least 0.25 m/s was planned only 2 % of the time (replayed controller), 0.18 or less 77 %: bends and braking for them set the pace, not the straight cap or the throttle limit.

## D-066 — Draw-and-Drive: overhead pose drives, FPV only stops — **Accepted with the plan (owner, 2026-12-27)**
**Wish (owner):** draw a path on a live overhead video, see whether the car can drive it, preview it, and let the car follow it.
**Proposal** (`docs/EXT_DRAW_AND_DRIVE.md`): a new `DrawSession` beside `LiveSession`, in the same web app. The server starts one of the two, so there is always one commander.
Supervisor and heartbeat stay unchanged. Position and heading come only from the overhead camera; the FPV camera can stop the car but never steers. The lane detector does not run in this mode.
A new small Pure Pursuit follower on the global pose instead of `PathController`, which mostly handles lost lines. The video overlay is drawn in the browser (KI-45).
**Alternatives rejected:** extending `LiveSession` (risk to the working lane following); steering from both cameras (two disagreeing positions, no need).
**Not measured yet:** everything about the overhead camera, the rolling distance after a stop, the FPV check.

## D-067 — Feasibility for drawn paths: speed-dependent radius, steering lag, swept body — **Accepted with the plan (owner, 2026-12-27)**
**Problem found:** `FeasibilityLimits.from_vehicle` uses the geometric lock and ignores understeer. For the measured model (18 / 38 deg, K = 30, PROVISIONAL) it gives 0.128 m left, 0.166 m with
its margin, while the car did 0.187 m at 0.119 m/s (PROVISIONAL). Its curvature-rate check uses the simulator's servo speed (8 rad/s, ASSUMPTION); the lag fitted from drives is ~0.20 s (PROVISIONAL), against 0.04 s in the simulator.
**Proposal:** radius per side at the planned speed (at 0.12 m/s: left 0.187 m, right 0.083 m; green needs 1.2x); the steering lag as a limit on the command; the whole body inside the board with 20 mm of margin (ASSUMPTION);
then a simulated drive with the measured lag and varied car, which can only make the verdict stricter. Track Studio's own check is left as it is; fixing it is a separate decision.
**Limits:** lock and K come from one speed per side. E4 measures them again at several speeds with the overhead camera.

## D-068 — Overhead camera over USB, printed roof card, check point in the calibration — **Accepted with the plan (owner, 2026-12-27)**
**Proposal:** USB webcam (1080p, 30 FPS, focus and exposure locked) about 1.4 m above the board. Phone Link's connected camera is ruled out: Microsoft's page asks for Wi-Fi, which the car uses.
A roof card with an ArUco marker and two coloured dots; E2 decides which becomes the default. ArUco is proposed first because it does not depend on colour (pink and white mats) and also marks the board corners.
Floor calibration from 4 corners plus at least one check point (4 points always fit exactly), with a correction for the marker height (up to ~18 mm at the board's edge, ASSUMPTION for the heights).
**Owner (2026-12-26):** camera = Galaxy S24 Ultra, mount for any height, prefers the floor. The phone has no built-in wired webcam mode (press reports), so a webcam app over USB is needed; the app is chosen in E2 by
measured latency and focus/exposure lock, with a USB webcam as fallback. Drive area: a marked rectangle on the floor, 1.5 x 0.8 m recommended; "board" above means this area. Turning and stopping are measured again on that floor (E4).
**Still open:** marker card, which floor, measured size of the area.

## D-069 — Draw-and-Drive E1 as built; one visual style for the web app — **PROPOSED** (2026-12-27)
**E1:** new package `drawdrive/` (path, limits, check, connections, fix, preview), `controllers/path_follower.py`, `web/draw.py`, page `/draw`, profile `draw_drive.json`. The lane-following code is unchanged.
"Fix it" traces the drawing with a virtual car that turns 1.2x wider, instead of joining main points with Dubins paths: simpler, and what it drives obeys the turning rules by construction.
The simulated drive can only make a verdict stricter. Differences from the design text: `docs/EXT_DRAW_AND_DRIVE.md` 5.8.
**Web style (owner: professional, not cluttered):** shared top bar with the page tabs on the left and status on the right, one accent colour, red / yellow / green only for status, system fonts (works offline).
Passed checks in Tracks are folded away. Static files are sent with `no-cache`, because the browser kept old scripts after an update. No function was removed from the Live, Tracks or Dashboard pages.
**Limits:** simulator only, with the turning model measured on the mats (PROVISIONAL). Green is a prediction until E4.

## D-070 — Draw-and-Drive E3 as built: `--sim --draw`, synthetic overhead camera, stop rules — **PROPOSED** (2026-12-27)
**Server mode:** `live_server.py --sim --draw` runs `DrawSession` instead of `LiveSession` (one commander, D-066). `--draw` with `--car` is refused until E4. Without `--draw` the page plans and previews only.
**A drive needs an open page:** closing the last page, or no sign of life for 2.5 s, is a latched stop. Every stop rule needs Acknowledge and a new Go.
**Speed prediction from the sent commands** in `PosePredictor` (also used by the E1 preview, so the E1 batch was repeated). Reason and effect: `docs/EXT_DRAW_AND_DRIVE.md` 6.1.
**Profile:** `draw_drive.json` now carries the raw car settings its vehicle model was measured with (centre 108, throttle 170 at 1.0, from `pink_u`). Without them the default map (138) would not have moved the car.
**Limits:** the synthetic camera has no lens distortion, no reflections and perfect print; tracking accuracy there (0.7 mm, 0.6 deg median) says nothing about the phone. E2 measures that.

## D-071 — Faster bends: measured right-hand steering, later braking (`race` profile) — **PROPOSED, opt-in** (2026-12-27)
**Wish (owner):** make the algorithm faster; the car can do much more than four laps a minute.
**What held run 20261227_154820 back (replayed controller):** the 0.17 cap for bends was the limit 60 % of the time, also on nearly straight parts; lock in reserve to the right was computed with K = 30 (loss of lock with speed).
**Measured (edge-aware floor motion, runs 154820, 181004, 192121, 184400):** to the right the car keeps most of its lock: at |steering| 0.75-0.9 curvature 10.2 1/m at 0.06-0.14 m/s, 9.9 at 0.14-0.17,
8.0 at 0.17-0.20 (only 10 samples). Best fit K = 5, lock 34 deg; used: K = 16, lock 36 deg, which stays at or below the measurement. Left: as before. Command to turning seen in the video: 0.25-0.30 s. Slowing of 0.18-0.26 m/s2 was reached (0.15 planned).
**Change (all off by default):** `bend_right_lock_deg`, `bend_right_understeer` (planning, steering and motion prediction to the right), `bend_end_mps` (speed to be reachable at the end of the view). `configs/profiles/race.json` =
`white_sprint` + these + `bend_v_max_mps` 0.20, `speed_brake_mps2` 0.25, straight cap 1.0, throttle limit 0.7 (owner). For the white mat and the easy pink track; the U track keeps `pink_u`.
**Simulator (white mat, 0.20 s latency, plant with the measured steering; 3 seeds each):** 0.20: 14.5-16.4 s, all 12 laps finished, at most 3 mm outside, 16 mm with 0.35 s total delay (white_sprint in the same kind of plant: 16.7-18.9 s).
0.25: 13.0-14.2 s, all 12 finished, at most 13 mm outside, but 60 mm at 0.35 s total delay. With 0.45 s total delay (far above the measurement) an earlier version left the road.
**Replay:** `pink_v2_fast` 0 of 1473 and `pink_u` 0 of 909 frames changed. NOT driven yet.
**Correction:** the "offset at the camera" given for earlier runs extends the line straight back from the first two dashes, so in bends it overstates how far inside the car is.

**First drive (run 20261227_160954, easy pink, 0.20 m/s in bends):** 60 s, no fault, laps 12.0 / 11.5 / 11.3 / 12.9 s (same-view matching), 11.9 m driven instead of 10.1. But the car ran wide in sharp right bends:
10 times the line left the picture for 0.2-0.5 s (line valid 94.3 % instead of 99.6 %) and the bend was finished at full lock from memory. **Cause:** at the entry (steering passing 0.5) the plan was 0.13 m/s, the real speed 0.25 (90 %: 0.32);
from throttle to speed the car needs 0.5-0.6 s in all (delay plus slow response, fitted from two runs), 0.30 s was assumed. **Fix:** `speed_react_s` 0.55, `speed_brake_margin_m` 0.06 in `race`.
Simulator with a slower slow-down: speed at the entry (90 %) 0.26 -> 0.22 m/s, 0.4 s more per lap; replay of the run: 0.21 -> 0.18. Aiming below the planned speed while braking was tried and dropped (slower, no better). Not driven yet.

**Second drive (run 20261227_161947, braking 0.55 s ahead): failed, change taken back (owner: "the change is not good").** The car ran wide in the first right bends and left the mat after 12.5 s; the surface check stopped it.
**Real cause, from the drives:** less throttle hardly slows the car while the wheels are straight. At 0.42-0.455, about what the plan gives for 0.10-0.13 m/s, it still does 0.18-0.20 m/s (runs 192121 and 184400, steady throttle); before the exit it was planned at 0.12 and did 0.25-0.27.
Only turned wheels slow it (0.11-0.15 m/s). Starting earlier therefore cannot help, and the simulator, which slows down as commanded, did not show it. **Needed:** cut the throttle well below the level that keeps the car moving while the measured speed is above the plan,
with the response measured on the car first. Until then `white_sprint` (four clean laps, 13.3-15.0 s) is the version to drive; `race` is back to 0.30 s and marked not ready.

## D-072 — Real braking: cut the throttle by measured speed; measure it first — **PROPOSED, opt-in** (2026-12-27)
**Why:** see D-071, second drive: easing the throttle does not slow the car with straight wheels.
**Built, all off by default:** `bend_cut_over_mps` cuts the throttle to `bend_cut_throttle` while the car is that much faster than planned. The speed is measured over 0.15 s (the older estimate averages up to 20 frames), and
`bend_cut_decel` x time already cut within `bend_cut_lag_s` is taken off, so that it stops in time; at most 0.40 s per 0.8 s; only with the line in view. `bend_cut_decel` (0.5 m/s2) is an ASSUMPTION.
**Measurement:** `cut_test_s` 0.3 cuts the throttle on straight pieces, at 0.0 / 0.30 / 0.38 in turn, 2 s or more apart, during a normal `white_sprint` drive; `python scripts/brake_test.py recordings/races/<id>` reads the slowing from the recording.
**Simulator:** 4 cuts per lap, laps finished, never outside the road, slowest speed after a cut 0.05-0.07 m/s. The simulator did not show the real car running wide, so it does not decide whether the braking helps. NOT driven yet.

**Measurement drive (run 20261227_164336, easy pink, `white_sprint` + `cut_test_s` 0.3):** left the mat after 15.4 s in a sharp right bend; the surface check stopped it. 4 cuts before that (speeds from the video, latency included):
throttle 0 (2 cuts): 0.22 -> 0.01 m/s within 0.4 s, strongest slowing 0.75-1.04 m/s2; 0.30 (1 cut): 0.69; 0.38 (1 cut): 0.25. The car starts again by itself after a full stop.
**Why the settings of the clean run 154820 left the mat:** the car was faster at the same throttle: 0.22 m/s at the bend entries at throttle 0.45, against 0.17 at 0.47 (cause not checked; battery charge is likely). A fixed throttle map cannot hold a speed.
**`race` profile now:** `white_sprint` (0.17 in bends, model steering) + the brake with the measured 0.9 m/s2; the measured right-hand steering and 0.20 m/s of D-071 are left out for now.
**Replay with the measured speed fed in:** the brake acts within 0.8 s before each of 24 bend entries in runs 164336, 154820, 160954; throttle cut 9-18 % of the time. Not driven yet.

**First drive with the brake (run 20261227_165205): rejected by the owner ("the stopping is really not good"), code removed.** 32 s, stopped by hand. Jerky: one 0.04 s cut took the car from 0.24 to 0.04 m/s; from 24.5 s it crawled
at 0.02-0.04 m/s in a bend at throttle 0.46-0.50 (cause not known). A smooth speed loop was tried in the simulator, no clear gain, removed too. The measured numbers above stay valid. The owner found the earlier slowing good enough.

## D-073 — Earlier, wider turn-in (`bend_early_m`) — **PROPOSED, opt-in (`race`)** (2026-12-27)
**Wish (owner):** keep the earlier slowing, but start the turn sooner so that the turn itself is smaller.
**Change:** the car steers for the line averaged over `bend_early_m`; the planned speed still follows the real line. The arc starts earlier, runs about curvature x length^2 / 24 inside the dashes (~1 cm at 0.16 m) and is less sharp
(peak 11.1 -> 9.2 1/m for a 9 cm bend). Off by default.
**Replay:** steering passes 0.4 earlier by 0.19 s (median, 4 entries, run 164336 that left the mat) and 0.23 s (7 entries, clean run 154820), about 4 cm.
**Simulator (white mat, charged battery, 2 seeds):** 0.16: laps 16.2-16.5 s, 26-32 mm from the line, none outside; without it 16.0-16.9 s, 31-38 mm, up to 6 mm outside. With a longer delay (0.37 s): up to 38 mm outside against 45. 0.20 m was worse again.
`race` = `white_sprint` + this. Not driven yet.

**First drive of D-073 (run 20261227_171003): left the mat after 11.9 s in a sharp right bend, stopped by the surface check.** See D-074 for the cause.

## D-074 — Too little steering in sharp corners: calculation fixed (`bend_arc_m`), dashes linked round the corner — **PROPOSED, opt-in (`race`)** (2026-12-27)
**Question (owner):** why does it not turn sharper, when it calculates the angle of the bend?
**Cause, from runs 20261227_161947, _164336, _171003 (all left the mat in a sharp right bend):**
1. The bend plan carries the circle of the first dashes in view back to the car. When the corner starts between the car and the first dash, this makes the car look turned too far already, and the correction takes steering away: 0.1-0.3 of the lock
   where 0.6-0.8 was needed, for 0.3-0.4 s.
2. For 0.1-0.25 s the chain of dashes broke at the corner: the next dash lay ~42 deg off, 40 were allowed. The line then went straight on.
The higher speed of that day made it worse. The earlier explanations (late braking, D-071; no real braking, D-072) were at most part of it.
**Change:** `bend_arc_m`: in a bend never steer less than the arc from the car to the line that far ahead (0.12 m in `race`), only ever towards the bend; `dash_max_bend_deg` 50 in `race`. Off by default elsewhere.
**Replay at the three missed corners:** 0.4-0.5 of the lock is reached 0.1-0.2 s and 0.7-0.9 about 0.3 s earlier; with 50 deg fewer broken chains in 4 of 5 runs and no more jumps, white mat unchanged.
**Simulator (white mat, seeds 4-7):** charged battery: wide by 10-15 mm in right bends instead of 39-47, laps 14.0-14.7 s instead of 16.1-16.4; longer delay: at most 11 mm outside instead of 44. Normal battery: passes further inside, 2-3 mm over the edge at most.
**Added: the measured right-hand steering of D-071 (lock 36 deg, K = 16) in `race`.** With the model's K = 30 the corrected steering asked for full lock 28 % of the time on the clean run 154820 (replay), with the measured values 14 %.
Simulator, seeds 4 and 7: at most 30-32 mm from the line instead of 36-46 (charged and normal battery), none outside the road; longer delay: at most 5 mm outside; laps 14.3-16.6 s.
Not driven yet.

## D-075 — Turbo drive mode, and the measured speed corrects the motion model — **PROPOSED, opt-in (`race`, `turbo`)** (2026-12-27)
**Wish (owner):** drive as fast as the track allows; calculate for every bend how to take it fastest while staying in the lane; as a separate choice called Turbo, for tracks that really allow speed such as the easy pink one.
**Turbo:** no fixed bend speed. For each bend: (1) the widest arc that keeps the car's side 12 mm from the road edge (`turbo_margin_m`, line averaged over up to 14 cm); (2) the fastest speed for that arc from the measured lock, understeer and
lateral acceleration (`bend_a_lat` 0.45; the real car reached 0.31 median / 0.46 p90 m/s2 at 0.18-0.21 m/s); (3) easing off in time for it; (4) while off the line, no faster than the way back allows. Slowing only by easing the throttle (owner's choice).
**Choice:** Normal / Turbo buttons on the Live page (profile key `drive_modes`; only while the car is stopped), or `live_server.py --turbo`. The modes share car, camera, detector and safety settings (checked on loading). `drive_mode` is in telemetry and in the record.
**Found on the way, the likely main cause of the three exits:** the controller compensates the video delay with a speed assumed from the throttle. On the real drives of 2026-12-27 the real speed was, against the assumed one (replay, median):
0.72 in the clean run 154820; 1.12, 1.24 and 1.50 in 161947, 164336 and 171003, which all left the mat. Four runs, so an indication, not a proof. `measured_speed` 1: the speed measured from the floor corrects the model (followed over 0.4 s, limited to 0.4-2.0).
With it `bend_steer_lag_s` 0.12 instead of 0.17 and a shorter early turn-in (0.14 m).
**Simulator (white mat, seeds 10-11, lap in s, distance outside the road in mm), `race` / `turbo`:** charged battery 14.5-14.9 (0) / 12.6 (0); normal 16.9-17.0 (0) / 13.1 (0); weak 18.5-18.9 (0) / 13.9 (0); charged with longer delay 14.3-14.5 (0) / 13.5-13.7 (4-6).
Without the measured speed both cut 2-3 cm inside the road edge with a weak battery. No simulator model of the easy pink track exists.
**Note:** the replays of D-073/D-074 ran without the measured travel (wrong function name in a scratch script); live and simulator were not affected. The replays here have it.
U-track and `pink_v2_fast` replays unchanged (0 of 909 / 0 of 1473 frames). Neither mode is driven on the real car yet.

**First drives (easy pink, 60 s each, no fault):** Normal (`race`) run 20261227_174822: line valid 100 %, laps ~12.2 s, 10.86 m, mean 0.18 m/s. Turbo run 20261227_175103: valid 100 %, laps ~11.0 s, 12.45 m, mean 0.21 m/s
(floor motion; lap = one full turn of the car). Best before: 154820, 99.6 %, 12.8-14.8 s. The measured speed is the main change against the three exits. Owner: Turbo feels like Normal, not faster.

## D-076 — Turbo version 2: the measured cornering, stronger acceleration — **PROPOSED, opt-in (`turbo`)** (2026-12-27)
**Why version 1 was only ~10 % faster:** 60 % of the time it was held back by the limit for the arc being steered and by the slow rise of the planned speed after bends; throttle never above 0.52. It entered bends at 0.24 where 0.15 was planned and stayed in the lane.
**Measured (runs 174822, 175103, 160954):** curvature per full right lock 11.8-12.7 1/m at 0.12-0.17 m/s (n 670), 11.3-11.7 at 0.17-0.21 (n 229), 11.3-14.2 at 0.21-0.25 (n 48), 9.9 at 0.25-0.32 (n 11): hardly any loss with speed. The earlier K = 16 (n = 10) was
wrong. Left ~4 1/m at 0.17-0.32. Lateral acceleration up to 0.5-0.6 m/s2.
**Change:** right lock 28 deg, K = 4; reserve 1.15; lateral acceleration 0.5; planned speed rises with 0.2 s instead of 0.5; `bend_kp_up` 0.15 (throttle while slower than planned). No throttle cuts.
**Simulator with these cornering values (white mat, seeds 8-10), version 1 / 2:** charged battery, slow braking: 11.8-12.2 / 10.6-10.8 s; normal: 12.5-12.6 / 11.6-11.8 s; farthest from the line 71-75 / 53-72 mm. Up to 34 mm outside in the first case for both;
version 1 did not do that on the real car. **Replay of the Turbo drive:** planned speed 0.23 instead of 0.20 m/s on average (brake 0.10; `turbo` has 0.12). Not driven yet.

**First drive of version 2 (run 20261227_180005, easy pink, 60 s, no fault):** laps 8.9-9.8 s after the first (11.5 s), 14.26 m, mean 0.24 m/s, line valid 99.6 %. Version 1: ~11.0 s, 12.45 m, 100 %; Normal ~12.2 s, 10.86 m, 100 %.
The price: it runs wide at the entry of sharp right bends taken at 0.25-0.38 m/s, full lock 13 % of the time (version 1: 8 %), 61 steering jumps > 0.25 (20), 13 short moments with little of the line in view. Closest call at 50.7 s: line out of view for ~0.3 s,
then recovered. Near its limit: the next gain must come from slowing earlier before the sharp bends, not from more speed.

## D-077 — Turbo version 3: push on fully straight line, throttle limit 90 % — **PROPOSED, opt-in (`turbo`)** (2026-12-27)
**Owner:** no earlier slowing before sharp bends for now; more speed where the line is completely straight; perhaps 90 % throttle.
**Measured (run 20261227_180005):** all of the line in view was straight (within 15 deg) 37 % of the time; driven there 0.22 m/s, planned 0.28, throttle 0.49 (0.55 at most in the whole drive, so the 70 % limit never acted).
**Change:** `push_top_mps` 0.45: while all of the line in view (at least 25 cm) is within 12 deg of the car's heading, the car is on the line and not turning, the speed goes up to what still allows slowing after the end of the view (`push_brake_mps2` 0.30, an
ASSUMPTION above what easing the throttle gave so far, 0.1-0.25) and the throttle is set to reach it in 0.25 s. At the first sign of a bend the normal plan holds again. Throttle limit in `turbo` 0.9; the push itself asks for about 0.55-0.65.
**Replay of that drive:** push on 12 % of the frames, planned 0.37 there (0.45 at most), throttle 0.55 median, 0.64 at most.
**Simulator (white mat, seeds 6-8, version 2 / 3):** normal battery, throttle and speeds as in the real drive: 11.5-11.6 / 10.1-10.9 s, none outside; longer delay 11.3-11.8 / 10.3-11.3 s, up to 12 mm outside (version 2: 0); fuller battery 10.4-11.4 / 9.5-10.5 s, up to 4 mm.
With a very full battery up to 27 mm (seeds 4-5; version 2: 9). Risk: higher speed into the sharp right bends where version 2 already ran wide. Not driven yet.

**First drive of version 3 (run 20261227_181816, easy pink, 60 s, no fault):** laps 8.6-9.6 s after the first (10.6 s), 14.68 m, mean 0.246 m/s, throttle 0.64 at most. Version 2: 8.9-9.8 s, 14.26 m, 0.239 m/s: about 3 % faster only, not the ~10 % of the
simulator. Line valid 98.5 % (99.6 %): out of view four times, 0.05-0.23 s, each time in a sharp right bend; 75 steering jumps (61). What is gained on the straights is lost again in the bends.

**Correction of the lap times in D-075 to D-077:** they were taken from full turns of the car, and the measured turn per lap is 352-396 deg, not 360. Measured from the same place to the same place (last 40 cm of bends matched one lap later, median):
154820 14.0 s; Normal 174822 13.0 s; Turbo 1 175103 11.3 s; Turbo 2 180005 9.7 s; Turbo 3 181816 8.8 s. So version 3 was ~9 % faster than version 2 per lap, not 3 %.

**Feasibility of learning the track (owner's question, no code yet):** from the floor motion alone, a map of the bends from laps 1-2 of a drive correlates 0.89-0.98 with each later lap of the same drive (4 drives), shifted by 1-4 cm (Turbo 3: 2-10 cm).
From the last 0.8 m driven the place on the map is found again in 95-100 % of the cases within 5 cm (against a tracked position, no external reference); from 0.4 m only 70-92 %. Lap length 2.21-2.36 m.

## D-078 — Smart Turbo: drives as Turbo and learns the track — **PROPOSED, opt-in (`smart`, own profile)** (2026-12-27)
Owner: "a mode of smart turbo that both drives fast and learns the way". Third drive mode beside Normal and Turbo: `configs/profiles/turbo_smart.json`, `--smart-turbo` or the button on the Live page
(which also shows Track: learning / known / finding place). Code: `controllers/track_map.py`.

- Laps 1-2: exactly Turbo version 3. The lap is accepted when the bends of two laps agree (correlation >= 0.75) and the car turned 360 deg +-60.
- Then: bolder bend planning (lateral 0.75 instead of 0.5 m/s2, no lock reserve, 0.28 m/s at the end of the view), half after the first clean lap, full after the next. More than 60 mm outside in a bend, or the line lost there for 6 cm: back to Turbo at once; after two such events for the rest of the drive.
- Per place: speed factor (0.6-1.3), small steering correction (2 1/m at most, fades by 0.7 per lap). Throttle is only eased (never below 0.38), no cuts.
- Line out of view: a guess of full lock is replaced by the map only where there is no sharp bend to that side within 30 cm behind / 10 cm ahead.
- Bends do not fit the map for 20 cm: plain Turbo until the place is found again.

**Simulator (white mat, plant like the real Turbo drives, camera noise OFF, same new seeds 21-26 for both, 56 s):** mean lap 3 / 4 / 5: Turbo 10.4 / 10.4 / 10.3 s, Smart 10.1 / 9.9 / 9.8 s: about 5 % at lap 5.
Largest offset of the car from the line after lap 2: Turbo 59 mm, Smart 77 mm (once; otherwise up to 63). Nobody left the road.
**Very full battery (seeds 21-24): no real gain (10.4 against 10.6 s) and wider: up to 119 mm against 53 mm.** So not with a freshly charged battery.
**Real recordings (replay, open loop):** 181816 learnt after 18.8 s (2.22 m), 180005 after 20.4 s (2.31 m), place known 100 % of the time after that, no near-departure seen; it would have used throttle 0.57 instead of 0.50 / 0.47.
Whether the real car gets faster was unknown before the drive below.

**Rejected on the way:** learning speed or steering alone (no faster lap); full boldness at once (faster, 9.5 s, but one departure with a very full battery); a strong local slow-down after a near-departure (slower and less stable).
**Measuring error found:** `sim_run.py` printed only the first 12 excursions of a run; long runs looked cleaner than they were. It prints all now. The figures above are from the step logs. Earlier one-lap comparisons were hardly affected (not rechecked).
**Web simulator:** with camera noise on, the white mat loses the dashes and faults in Turbo and Smart alike while still learning; checked there with noise off: known after 28 s, 1 ms control time.
Checks: 594 code tests + 18 browser tests pass; easy-pink and U-track replays unchanged (0 of 1473, 0 of 909 commands).

**First real drive (run 20261227_192905, easy pink, 60 s, no fault):** track known after 19.8 s (lap 2.31 m, correlation 0.93), place known all the time after that, fully bold from 28.5 s, no near-departure.
Laps after learning, from place to place: 8.6 / 8.0 / 8.1 / 8.0 s. Turbo 3 (181816), same method and phase: 8.2 / 8.8 / 9.7 / 9.6 s. Distance in 60 s 15.95 m against 14.68 m (+9 %).
Line valid 99.6 % (98.5 %), out of view three times for 0.05-0.14 s (four times, 0.07-0.28 s), twice of them again at the sharp right bend by the bottle, which was finished cleanly. Offset of the line beside the car (estimate, partly extrapolated), 95 %: 48-57 mm per lap, Turbo 3 62 mm. Throttle 0.68 at most.
One drive against one drive, battery state not measured: the gain is PROVISIONAL. The map slowed the last bend before the start of the map (factor 0.64 at 2.0-2.2 m) and sped up most other places (up to 1.14).

## D-079 — Smart Turbo version 2: harder acceleration out of bends — **PROPOSED, opt-in (`smart_push_reach_s`)** (2026-12-27)
Owner: "let's let it dare more". Where the time goes in run 20261227_192905 once fully bold: leaving bends 0.36-0.39 m/s was planned and 0.23-0.29 driven, at throttle ~0.6 of 0.9 allowed.
In the sharpest bend the car is already at its limit (full lock 41 % of the time, faster than planned), so the bends are NOT planned any faster.
Change: once fully bold (after clean laps; off again after a near-departure), a car slower than planned gets the throttle that would close the gap in 0.12 s: a short push that ends as the speed is reached.

**Real acceleration (PROVISIONAL, coarse fit, R2 0.24-0.30, three drives):** time constant 2.2-3.7 s against ~1.3 s fitted the same way in the simulator plant used so far. On that plant the change makes no difference (9.88 against 9.85-9.93 s).
Plant with slower acceleration (speed_tau_up 1.6, dead zone 0.36, v_max 1.9; planned 0.31 / driven 0.30 m/s, as the real drive), seeds 21-26: mean lap from the 3rd 9.88 s against 10.22 s for version 1; largest offset after the first two laps 97 against 122 mm.
A still slower plant (tau 2.6 s both ways) leaves the road in the learning laps in both versions, which the real car never did: rejected as unrealistic, but it shows the margin is not large.
Code tests pass, easy-pink and U-track replays unchanged. Not driven yet.

**First drive of version 2 (run 20261227_195944, easy pink, 60 s, no fault): not faster.** Laps after learning 9.6 / 8.9 / 8.1 / 8.2 s (version 1: 8.6 / 8.0 / 8.1 / 8.0), 15.00 m (15.95), line valid 99.8 %, no near-departure.
Offset 95 % per lap 52-69 mm (48-57): a little wider, so the map lowered most speed factors (0.60-1.0). It was slower already in the learning laps, before anything new acts (track known after 21.1 s against 19.8 s); battery not measured, a weaker one is possible.
Throttle again 0.68 at most: the push hardly acted.
**Before that drive:** processing ran at 5.7 Hz (detector ~150 instead of ~45 ms, also on old frames, processor at ~107 % instead of ~213 % performance) shortly after TF2 was closed; it recovered by itself within minutes, cause not known. Not driven at that rate. That drive had a stop below 12 Hz in the operator script; the live server itself has no such limit.
