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
