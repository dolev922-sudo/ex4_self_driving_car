# Requirements Traceability Matrix

Status: ⬜ not started · 🟨 in progress · ✅ done with evidence · ❌ failed/blocked.
Requirement IDs refer to `docs/SRS.md`.

| Req | Assignment item | Implementation | Tests | Evidence | Status |
|---|---|---|---|---|---|
| FR-01 | To-Do 1: repo + README (problem, scope) | `README.md` | — | README | ✅ |
| FR-02 | To-Do 2: SRS | `docs/SRS.md` | — | v1.0 | ✅ |
| FR-03 | To-Do 3: simulator review | `docs/SIMULATOR_REVIEW.md` | — | review of 6 simulators + own | ✅ |
| FR-04 | To-Do 4 / Guideline 2b: simulation close to real | `racelab.simulation` (camera model shared with the real pipeline, latency, artefacts) | `test_sim_env`, `test_sim_track_vehicle`, `test_pink_sim` | vehicle model fitted to real drives; tracks from photos of the real mats | ✅ (some parameters PROVISIONAL) |
| FR-05 | To-Do 5: control loop in simulation | `simulation.runner`, `controllers/` | `test_controllers_m4`, `test_benchmark_live` | `docs/BENCHMARK_V1.md` | ✅ |
| FR-06 | To-Do 6 / Guideline 2a: real video overlay | `racelab.offline`, `perception.classical`, `recording.overlay`; live in `live/session.py` | `test_offline_pipeline`, `test_classical_perception` | 2 recorded videos + every real race (`overlay.mp4`) | ✅ |
| FR-07 | To-Do 7: training mechanism & benchmark | `benchmark/` (tuning + 50 unseen tracks), `training/`, `scripts/vehicle_from_video.py`, `scripts/replay_controller.py` | `test_benchmark_live`, `test_perception_ai`, `test_driving_ai` | REPORT §3, §4 (simulation, training), §5 (real videos) | ✅ (95 % target missed: 94 %) |
| FR-08 | To-Do 8: testing strategy | `docs/TESTING_STRATEGY.md` | — | document + test suite | ✅ |
| FR-09 | To-Do 9: races recorded (orig, overlay, CSV at original rate) | `live/recorder.py`, `scripts/export_race.py` | `test_web_app`, `test_offline_pipeline` | `docs/media/races/*.csv`; CSV rows = recorded video frames, real frame times; 5-13 % of the camera frames were skipped live (REPORT §7) | ✅ (21.7-23.8 of 25 frames/s) |
| FR-10 | To-Do 10: recorded class demo | web app + `race.json` | — | recording handed in as the demo: real-car race `20261227_192905_car` (6 laps in 60 s), video linked in the README | ✅ (a recorded race; where it was filmed is not stated) |
| FR-11 | To-Do 11: results description | `docs/REPORT.md` | — | report | ✅ |
| FR-12 | Requirement 2: smartphone web app (KISS) | web app: Live, Tracks, Dashboard; phone layout; token on the LAN | `test_web_app`, `test_e2e_web` (desktop + phone size) | browser tests (sim) | ✅ (not tried on a physical phone with the real car) |
| FR-13 | Guidelines 1,3,4: autonomous ≥1 lap < 60 s, physical | `race.json`, `white_bend.json`, `pink_u.json` | — | REPORT §1: laps of ~8.0, ~18 and ~37 s | ✅ (judged from the car's video) |
| FR-14 | Guideline 1: track may change | no fixed road colour, automatic road width, dash tracking | `test_classical_perception` (5 colour schemes), 50 unseen sim tracks | 3 real tracks, pink and white mats | ✅ (settings per mat; U-turn track not reliable, printed class mat not solved) |
| FR-19 | Track Studio: procedural / editor / image import | M5 `track_studio/` (spec, feasibility, generator, image_import), `web/studio.py` + `/studio` page, `tracks/class_mat.json` | `test_track_studio` (round-trip, feasibility, generators, import, API) | browser check + class-mat sim race in PROJECT_STATUS M5 | ✅ (import limited, KI-26) |
| FR-17 | Hybrid AI controller (IL + PPO) | M7 `controllers/learned.py`, `training/driving_env.py`, `training/driving.py`, `benchmark --learned` | `test_driving_ai` | held-out benchmark in PROJECT_STATUS M7 (92 % clean, not deployed) | ✅ (not deployed, KI-32) |
| FR-18 | Neural segmentation + hybrid perception | M6 `datasets/synth.py`, `training/segmentation.py`, `perception/neural.py` | `test_perception_ai` | sim val IoU 0.974; real-video proxies in PROJECT_STATUS M6 | 🟨 (no real labels yet, sim-to-real gap, KI-29/30) |
| FR-20 | Data Studio | M6 `datasets/real.py`, `web/annotate.py` + `/annotate` page, `scripts/real_frames.py` | `test_perception_ai` (annotation, API) | browser check (polygon + save) | 🟨 (annotation + eval; no dataset browser yet) |
| FR-22 | Manual keyboard + phone joystick with dead-man | `web/static/app.js` (pad + W/A/S/D), `live/session.py` (0.3 s manual timeout, zero on WebSocket close) | `test_e2e_web::test_phone_joystick_deadman` | held 0.6 → 0 on release | ✅ (sim) |
| FR-23 | Benchmark framework and ranking | M4/M7 `benchmark/`, M8 Dashboard › Benchmarks | `test_benchmark_live`, `test_web_app` | `docs/BENCHMARK_V1.md` | ✅ (sim) |
| FR-24 | Per-race experiment directory | M8 `live/recorder.py`, Dashboard › Races | `test_web_app` | sim race recorded | ✅ (sim) |
| FR-15, FR-16, FR-21 (other) | Project brief extensions | see `PROJECT_PLAN.md` | — | — | ⬜ |
| SR-01–08 | Safety | `safety.supervisor`, `hardware.udp_link`, latched stops in `live/session.py` | `test_supervisor`, `test_heartbeat_mock_hil`, `test_path_lost_latch` | tests + latched stops seen in real drives | ✅ |
| SR-09 | Physical authorization | `--i-confirm-safe-environment` + typed confirmation | `test_supervisor`, `test_scripts_mock` | pytest | ✅ |
| SR-10 | Firmware failsafe documented | `docs/HARDWARE_FACTS.md`, `stand_test.py failsafe` | mock dry run | wheels stop ~1.1 s after transmission stops (owner, one trial by eye) | ✅ |
| NFR-03 | Glass-to-glass latency measured | `racelab.video.glass_to_glass`, `scripts/latency_g2g.py` | `test_glass_to_glass` | median 0.146 s (PyAV, 2026-12-17) | ✅ measured (target < 100 ms not met: camera) |
| NFR-01/02 | ≥20 FPS, perception ≤40 ms p95 | detector + live loop | — | REPORT §5: 24–28 Hz median, detection p95 47–54 ms | 🟨 (rate met, 40 ms missed) |
| NFR-08 | No fixed road colour | D-006/D-016 | `test_classical_perception` | pink and white real mats | ✅ |
