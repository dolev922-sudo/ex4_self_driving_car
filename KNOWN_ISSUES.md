# Known Issues & Open Questions

## Missing materials (as of 2026-12-15)

Not present in the repository or uploads (only the assignment PDF was provided):

- `my-car-control-master.zip` — **substitute obtained**: cloned
  `github.com/naomital/my-car-control` (commit `e1d820c`) into a scratch folder for
  analysis; not committed.
- `2026110811270800.mp4`, `2026110811251900.mp4`, `Screen Recording 2026-12-15 150529.mp4`,
  `WhatsApp Video 2026-12-15 at 15.22.31.mp4` — missing.
- Car photos, manual/packaging photos — missing.
- Owner reports the 4 videos are on the Windows laptop (OneDrive `...\ex4` folder);
  they must be transferred (upload, Git LFS, or a session running on the laptop).
- Track dimensions unknown; only the overhead photo in the assignment PDF exists.
- Assignment Google-Drive folders (extra FPV videos) — not reachable from this
  environment (host not in network allowlist).
- The only FPV video available (instructor repo, `video/20260629103348.mp4`) shows a lab
  floor, **no track** → cannot develop/validate lane perception on it.

## Technical issues found

- KI-1 Instructor heartbeat is coupled to video reading (stalls when video stalls).
- KI-2 `CAP_PROP_BUFFERSIZE=1` is not honoured by OpenCV's FFmpeg backend; ~1.06 s latency observed.
- KI-3 Steering neutral ≈100 vs. code CENTER=128; instructor clamp 64–192 may not reach left lock.
- KI-4 Recordings are variable-frame-rate (σ 24 ms frame interval) → CSV must use PTS.
- KI-5 PyBullet has no Windows PyPI wheel.
- KI-6 (resolved 2026-12-16 for local sessions) The M0 session ran in a Linux cloud container: it cannot reach the car,
  the Windows laptop, or its GPU. All hardware tests must run on the owner's laptop.
- KI-7 Firmware failsafe on comms loss unknown.

- KI-8 Laptop Python is the Microsoft Store build (3.13.14, `WindowsApps` path). Works for
  tests; Store Python sandboxes `%LOCALAPPDATA%` writes — prefer a project `.venv` (pending
  owner approval to create one and `pip install`).
- KI-9 PyAV (`av`) and `ffmpeg` are not installed on the laptop → only the OpenCV backend
  can be benchmarked until approved (`pip install av`).
- KI-10 `getsockname()` on an unbound UDP socket fails on Windows before the first send;
  handled (`local_address` returns None, `route_source_ip()` used for H3 evidence).
- KI-11 g2g latency method is ambiguous if the true latency exceeds 2 × `--min-period`
  (polarity aliasing); default min period 2 s.

- KI-12 Perception fails at junctions / crossings with extra markings and when the car
  points across the road; confidence usually (not always) drops there.
- KI-13 Camera geometry is PROVISIONAL (horizon 0.555·H, equidistant 120°, principal point
  = centre); per-frame pitch changes from bumps are not estimated → distance errors far ahead.
- KI-14 Road-width prior 0.27 m is estimated from video, not measured.
- KI-15 The overlay MP4 carries a constant frame-rate tag (container avg FPS); exact per-frame
  times are in `frames.csv` (PTS). Frame count is identical to the source.
- KI-16 Only 2 of the 4 listed videos were found; no annotated real frames → no accuracy metric yet.

## Open questions for the owner

See `PROJECT_STATUS.md §Questions`.
