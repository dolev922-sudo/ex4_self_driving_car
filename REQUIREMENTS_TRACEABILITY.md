# Requirements Traceability Matrix

Status: ⬜ not started · 🟨 in progress · ✅ done with evidence · ❌ failed/blocked.
Requirement IDs refer to `docs/SRS.md`.

| Req | Assignment item | Implementation | Tests | Evidence | Status |
|---|---|---|---|---|---|
| FR-01 | To-Do 1: repo + README (problem, scope) | `README.md` | — | README | 🟨 (draft scope; final after M10) |
| FR-02 | To-Do 2: SRS | `docs/SRS.md` | — | v0.1 draft | 🟨 |
| FR-03 | To-Do 3: simulator review | `docs/SIMULATOR_REVIEW.md` | — | v0.1 | 🟨 (awaiting D-001 approval) |
| FR-04 | To-Do 4 / Guideline 2b: simulation close to real | M3 `racelab.simulation` (shared `CameraModel`, artefacts) | `test_sim_env`, `test_sim_track_vehicle` | side-by-side frame (local, not committed), PROJECT_STATUS M3 | 🟨 (parameters ASSUMPTION until calibrated) |
| FR-05 | To-Do 5: control loop in simulation | M3 `simulation.runner`, M4 `controllers/` (PP/PID/MPC) + `benchmark/` | `test_controllers_m4`, `test_benchmark_live`, `scripts/benchmark.py` | `docs/BENCHMARK_V1.md` (94 % clean, held-out) | 🟨 |
| FR-06 | To-Do 6 / Guideline 2a: real video overlay | `racelab.offline`, `perception.classical`, `recording.overlay` | `test_offline_pipeline`, `test_classical_perception` | `recordings/offline/m2_*` (2 real videos) | 🟨 (awaiting owner review) |
| FR-07 | To-Do 7: training mechanism & benchmark | M4 (Optuna), M6, M7 | training smoke tests | benchmark tables | ⬜ |
| FR-08 | To-Do 8: testing strategy | `docs/TESTING_STRATEGY.md` | — | v0.1 | 🟨 |
| FR-09 | To-Do 9: races recorded (orig, overlay, CSV at original rate) | M2 `frames.csv` (PTS, one row per frame) + overlay; M8 `live/recorder.py` per-race directory (race.csv, telemetry, original/overlay MP4, meta) | `test_offline_pipeline`, `test_web_app` | CSV rows = frames (712/712, 736/736); sim race 400 frames / 0 dropped | 🟨 (real-car race pending, M9) |
| FR-10 | To-Do 10: recorded class demo | M10 | — | demo video | ⬜ |
| FR-11 | To-Do 11: results description | M10 report | — | report | ⬜ |
| FR-12 | Requirement 2: smartphone web app (KISS) | M8 web app: Live Simple/Advanced, Dashboard, Tracks, Label; phone layout; LAN token | `test_web_app`, `test_e2e_web` (Playwright desktop + phone) | 10/10 e2e pass (sim) | 🟨 |
| FR-13 | Guidelines 1,3,4: autonomous ≥1 lap < 60 s, physical | M9 | HIL ladder | race recording | ⬜ |
| FR-14 | Guideline 1: track may change | M2 colour-agnostic detector, M6, sim colour suite | `test_classical_perception` (5 colour schemes, synthetic) | pytest | 🟨 |
| FR-19 | Track Studio: procedural / editor / image import | M5 `track_studio/` (spec, feasibility, generator, image_import), `web/studio.py` + `/studio` page, `tracks/class_mat.json` | `test_track_studio` (round-trip, feasibility, generators, import, API) | browser check + class-mat sim race in PROJECT_STATUS M5 | ✅ (import limited, KI-26) |
| FR-17 | Hybrid AI controller (IL + PPO) | M7 `controllers/learned.py`, `training/driving_env.py`, `training/driving.py`, `benchmark --learned` | `test_driving_ai` | held-out benchmark in PROJECT_STATUS M7 (92 % clean, not deployed) | ✅ (not deployed, KI-32) |
| FR-18 | Neural segmentation + hybrid perception | M6 `datasets/synth.py`, `training/segmentation.py`, `perception/neural.py` | `test_perception_ai` | sim val IoU 0.974; real-video proxies in PROJECT_STATUS M6 | 🟨 (no real labels yet, sim-to-real gap, KI-29/30) |
| FR-20 | Data Studio | M6 `datasets/real.py`, `web/annotate.py` + `/annotate` page, `scripts/real_frames.py` | `test_perception_ai` (annotation, API) | browser check (polygon + save) | 🟨 (annotation + eval; no dataset browser yet) |
| FR-22 | Manual keyboard + phone joystick with dead-man | `web/static/app.js` (pad + W/A/S/D), `live/session.py` (0.3 s manual timeout, zero on WebSocket close) | `test_e2e_web::test_phone_joystick_deadman` | held 0.6 → 0 on release | ✅ (sim) |
| FR-23 | Benchmark framework and ranking | M4/M7 `benchmark/`, M8 Dashboard › Benchmarks | `test_benchmark_live`, `test_web_app` | `docs/BENCHMARK_V1.md` | ✅ (sim) |
| FR-24 | Per-race experiment directory | M8 `live/recorder.py`, Dashboard › Races | `test_web_app` | sim race recorded | ✅ (sim) |
| FR-15, FR-16, FR-21 (other) | Project brief extensions | see `PROJECT_PLAN.md` | — | — | ⬜ |
| SR-01–08 | Safety | `racelab.safety.supervisor`, `hardware.udp_link` (SR-05) | `tests/test_supervisor.py`, `tests/test_heartbeat_mock_hil.py` | pytest (mock) | 🟨 (mock only; HIL pending) |
| SR-09 | Physical authorization | `arm(authorized)`, stand_test confirmation gate | `test_supervisor`, `test_scripts_mock` | pytest | 🟨 |
| SR-10 | Firmware failsafe documented | `stand_test.py failsafe` | mock dry run | — | ⬜ (needs owner stand test) |
| NFR-03 | Glass-to-glass latency measured | `racelab.video.glass_to_glass`, `scripts/latency_g2g.py` | `tests/test_glass_to_glass.py` (synthetic) | — | 🟨 (no real measurement yet) |
| NFR-01–08 | Performance/quality | M1–M9 | benchmarks | measured tables | ⬜ |
| NFR-01/02 | ≥20 FPS, perception ≤40 ms p95 | M2 offline | metadata.json timings | perception p95 5.4 ms; pipeline 65 FPS (offline, 1080p) | 🟨 (offline; live path in M4/M9) |
| NFR-08 | No fixed road colour | D-006/D-016 | `test_classical_perception` | synthetic colour suite | 🟨 |
