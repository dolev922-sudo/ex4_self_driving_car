# Project Status

| Milestone | State | Date |
|---|---|---|
| M0 Research & planning | ✅ delivered — **awaiting owner approval** | 2026-12-15 |
| M1 Hardware comms & latency | ⬜ not started | |
| M2–M10 | ⬜ not started | |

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

## Next step

On approval → Milestone 1 (mock-first): packet codec + tests, heartbeat sink, mock car,
safety supervisor v1, RTSP backend benchmark + glass-to-glass latency tool, differential
UDP test tool. Physical tests only after explicit approval.
