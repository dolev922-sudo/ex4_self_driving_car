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
