# CLAUDE.md — guidance for Claude Code sessions

## Project
Ex4 "The Amazing Race": autonomous FPV micro RC car (WLToys XK 6401 class). Assignment PDF is
authoritative. Owner speaks **Hebrew** — chat explanations in Hebrew; code, comments,
docs, commits, UI in English.

## Resume checklist
1. Read `PROJECT_STATUS.md` (current milestone, open questions), then `PROJECT_PLAN.md`,
   `DECISIONS.md`, `KNOWN_ISSUES.md`, `docs/HARDWARE_FACTS.md`.
2. Work on one milestone only; end each with tests, docs, status update, commit, then
   **stop for approval**.

## Sync between cloud and local sessions
- GitHub is the single source of truth. Work in only one session (cloud or local) at a time.
- At the start of every session: `git pull` on the dev branch before any change.
- At the end of every milestone (after owner approval): commit and push to the dev branch.
- Large media (videos, datasets, models) is never synced via Git; it stays on the owner's laptop.

## Hard rules
- Never activate the physical car without explicit owner approval and safe-environment
  confirmation. Stand (wheels off ground) first. No auto-resume after faults.
- Never fabricate measurements, test results, training results or demos. Mark values as
  VERIFIED / PROVISIONAL / ASSUMPTION / UNKNOWN (see `docs/HARDWARE_FACTS.md`).
- Do not hard-code steering limits (−8°/+25° are provisional observations) or road colours.
- Controllers must not access simulator ground truth (`simulation.privileged`).
- No unbounded queues on the live path; heartbeat runs in its own thread.
- Do not commit videos, datasets, checkpoints, or local secrets.
- Don't push/merge/install system packages without approval. Dev branch:
  `claude/blissful-noether-krkd5b`.

## Environment notes
- Cloud dev sessions are Linux containers without the car or GPU. Target: Windows 11,
  i9-13900HX, RTX 4070 8 GB, 16 GB RAM. Owner's Python: 3.13.14 (fallback 3.12).
- Local sessions (on the owner's laptop) are where hardware tests, the videos
  (OneDrive `...\ex4` folder) and the GPU are available.
- Instructor reference: https://github.com/naomital/my-car-control (commit e1d820c).

## Commands (will grow)
- `python scripts/env_report.py [--json]` — environment report.
- `python -m pytest -q` — unit + mock-HIL tests (no hardware; `pythonpath=src` via pyproject).
- `python scripts/stand_test.py --mock --auto <diff|steer-sweep|throttle-steps|failsafe|circle|speed>` — dry runs. Floor tests (`circle`, `speed`) need `--i-confirm-safe-environment` + typing FLOOR.
  Physical runs only per `docs/HIL_STAND_PROCEDURE.md` with owner approval.
- `python scripts/latency_g2g.py <fps|g2g> --backend <opencv|pyav>` — video latency (read-only).
- `python -m racelab.hardware.mock_car` — standalone mock car (run from `src/` or after `pip install -e .`).
- `.venv\Scripts\python.exe` — project venv (racelab installed editable, PyAV).
- `python scripts/process_video.py <video> [--debug-mask]` — M2 offline overlay + CSV.
- `python scripts/sim_run.py --track proc --seeds 0-9 [--random-style] [--latency 0.2] [--video]` — M3 headless closed-loop batches; `--bench` for FPS.
- `python scripts/sim_drive.py` — M3 interactive simulator (P = autopilot).
- `python scripts/benchmark.py [--no-tune] [--heldout-n 50]` — M4 tune + held-out benchmark (configs/controllers/*.json).
- `python scripts/track_studio.py` → http://127.0.0.1:8001/studio — M5 Track Studio (generate/edit/import/check).
- `python scripts/sim_run.py --track-file tracks/class_mat.json --controller pid` — race a studio track (class mat).
- `python scripts/make_class_mat_track.py [--road-width M]` — rebuild the class-mat track from the traced photo.
- `python scripts/train_segmentation.py --iters 6000 [--backdrop-videos DIR]` — M6 road U-Net (GPU, synthetic data) → models/road_unet/.
- `python scripts/real_frames.py extract <video> | annotate | eval | proxy <video>` — M6 real frames (annotate → http://127.0.0.1:8002/annotate).
- FROZEN (D-047): `sim_run.py --perception neural|hybrid`, `train_segmentation.py`, `train_driving.py`, MPC — kept in the repo, not in the live path.
- Scripts that use multiprocessing must run from a file (Windows spawn), not from stdin.
- `python scripts/live_server.py --sim [--track-file F] [--controller pure_pursuit|pid]` → http://127.0.0.1:8000 — M8 web app (Live Simple/Advanced, Dashboard, Tracks); races → `recordings/races/`. Phone: `--host 0.0.0.0` (prints a token URL). Per-mat tuning: `--auto-width` (measure at Start) or `--road-width`, `--param` (controller), `--det-param` (detector). Real car: `--car --i-confirm-safe-environment` only with owner approval.
- `--turbo` (live_server) or the Turbo button on the Live page — drive mode of `configs/profiles/race.json`: fastest calculated speed per bend (D-075), for easy, fast tracks.
- `--smart-turbo` or the Smart turbo button — Turbo that learns the closed track in two laps (D-078, `controllers/track_map.py`); drove 60 s cleanly on easy pink, not with a freshly charged battery.
- `python scripts/make_pink_mat_track.py <photo> --colour-ref <race>/original.mp4 ...` — pink mat track from a photo.
- `--profile configs/profiles/pink_v2.json` (live_server and sim_run) — one experiment profile: camera, car raw settings, vehicle model (sim AND controller), latency, cap, perception, controller. Flags override single values; the effective profile is saved per run.
- `python scripts/sim_run.py --track-file tracks/pink_mat.json --profile configs/profiles/pink_v2.json [--keep-going] [--video]` — the live pink-mat setup in the simulator (`--live-config` = shorthand).
- `python scripts/vehicle_from_video.py recordings/races/<id>` — turning radius / effective angle / speed per command from a recorded drive (floor visual odometry).
- `python scripts/oracle_check.py [--left-lock 12,18] [--speeds ...] [--lines centre,best]` — ORACLE feasibility (privileged ground truth, evaluation only, never scored).
- Draw & Drive (extension, `docs/EXT_DRAW_AND_DRIVE.md`): `python scripts/live_server.py --sim` → http://127.0.0.1:8000/draw — E1, plan and preview only.
- `python scripts/live_server.py --sim --draw` → http://127.0.0.1:8000 — E3, Go drives the simulated car from a synthetic overhead camera (`--car` refused until E4).
- `python scripts/drive_eval.py [--n 50] [--seed 7000]` — E3 acceptance batch (~1 min, 12 workers).
- `python scripts/draw_eval.py [--n 200] [--seed 9000]` — E1 acceptance batch (~1 min, 8 workers).
- `python -m pytest -q -m e2e` — M8 Playwright smoke tests (installed Chrome/Edge, desktop + phone).
