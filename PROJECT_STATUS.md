# Project Status

| Milestone | State | Date |
|---|---|---|
| M0 Research & planning | ✅ approved (owner started M1) | 2026-12-15 |
| M1 Hardware comms & latency | 🟨 software + mock HIL delivered — **awaiting approval for physical stand tests** | 2026-12-16 |
| M2–M10 | ⬜ not started | |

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

## Questions for the owner (M1)

1. ★ Approve physical stand tests per `docs/HIL_STAND_PROCEDURE.md`? (one at a time,
   starting with `diff`; I give you the exact command, you run it and confirm STAND.)
2. ★ OK to create a project `.venv` and `pip install av` (PyAV) for the second latency
   backend? (downloads from PyPI)
3. Your laptop IP on the car Wi-Fi (`ipconfig`, while connected) for `--bind-ip`.

## Next step

On approval → owner-run stand tests (diff → steer-sweep → throttle-steps → failsafe →
latency), fill the latency table and calibration profile v2, then close M1 and start M2
(recorded video processing).
