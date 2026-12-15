# Decision Log

Format: ID · date · status (Proposed / Accepted / Superseded) · decision · alternatives · rationale.

## D-001 · 2026-12-15 · Proposed — Primary simulator: custom planar-world simulator
- Alternatives: PyBullet (preferred in brief), Donkey Sim, Unity, Godot, Webots, F1TENTH Gym.
- Rationale: flat printed track ⇒ homography rendering is exact and fast; real textures;
  pip-only on Windows. PyBullet has **no Windows wheel on PyPI** for any 3.2.x release
  (verified on pypi.org) ⇒ Build Tools or conda needed. PyBullet stays an optional backend.
  See `docs/SIMULATOR_REVIEW.md`.

## D-002 · 2026-12-15 · Proposed — Python 3.12 64-bit on Windows
- Alternatives: 3.11 (numpy/scipy latest need ≥3.12), 3.13 (PyAV abi3 fine, check torch CUDA wheel).
- Rationale: intersection of wheel availability (see `docs/DEPENDENCIES.md`).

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

## D-009 · 2026-12-15 · Proposed — Large files not in Git
- Videos, datasets, checkpoints in ignored folders; reference videos optionally via Git LFS
  (owner decision Q6).

## D-010 · 2026-12-15 · Accepted (owner) — Lane = whole road width, fixed direction
- Lane departure = vehicle footprint (sim) / any wheel (physical) outside the outer road
  boundaries. Centerline markings are optional visual features, never boundaries.
- Target path = road centre by default (configurable racing-line offset later).
