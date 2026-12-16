# Project Status

| Milestone | State | Date |
|---|---|---|
| M0 Research & planning | ✅ approved (owner started M1) | 2026-12-15 |
| M1 Hardware comms & latency | 🟨 software + mock HIL delivered; physical stand tests approved but **not yet run** (laptop not on the car Wi-Fi) | 2026-12-16 |
| M2 Recorded video processing | ✅ delivered — **awaiting owner review of the overlay videos** | 2026-12-16 |
| M3–M10 | ⬜ not started | |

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

- Owner: review M2 overlays; measure road width; run the M1 stand tests at the car.
- Next milestone on approval: **M3 Simulation** (vehicle model, planar renderer reusing
  the camera model, procedural tracks, lap counter).
