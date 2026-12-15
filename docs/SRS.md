# Software Requirements Specification (SRS) — v0.1 (draft, Milestone 0)

Project: **Ex4 — The Amazing Race: Real-time Autonomous Control of RC Cars**
Authoritative source: `I2SE_Exe4.docx.pdf` (assignment). Items marked *[A]* come
directly from the assignment; *[P]* from the project brief; *[D]* derived.

## 1. Purpose and scope

Build an end-to-end system that drives a miniature FPV RC car (WLToys XK 6401 class,
Wi-Fi camera, UDP control) autonomously around a printed track for 60 s, maximising
valid laps without leaving the lane, with simulation, recorded-video processing,
training/benchmarking, recording and a smartphone-friendly web UI.

Out of scope: reverse driving; navigation without visible boundaries; obstacle
avoidance; multi-car racing; cloud services.

## 2. Definitions

- **Lane**: the **whole road width** between the outer road boundaries (owner answer,
  2026-12-15). The dashed centerline is a marking inside the lane, not a boundary.
  Race direction on a given track is **fixed**.
- **Lane departure**: any part of the vehicle footprint (sim) / any wheel (physical
  judging) outside the lane boundary.
- **Valid lap**: crossing the start/finish line in the race direction after passing all
  checkpoints in order, with no lane departure and no human intervention.
- **Wheel %**: steering command shown as 0–100 %, 50 % = straight, >50 % right (as in the
  assignment example "55 % is a bit right"). **Speed %**: throttle command 0–100 %.

## 3. Functional requirements

| ID | Requirement | Src | Priority |
|---|---|---|---|
| FR-01 | Repository README with problem definition and scope | A | Must |
| FR-02 | SRS document | A | Must |
| FR-03 | Technical review of simulators | A | Must |
| FR-04 | Simulation resembling the FPV car and its video | A | Must |
| FR-05 | Autonomous control loop running in simulation | A | Must |
| FR-06 | Real-time processing of FPV video: lane centerline overlay (yellow) + Wheel and Speed text | A | Must |
| FR-07 | Training mechanism and benchmark, in simulation and on real videos | A | Must |
| FR-08 | Documented testing strategy | A | Must |
| FR-09 | Race recording: original video, overlay video, CSV `time,frame,wheel,speed` at original frame rate (one row per frame) | A | Must |
| FR-10 | Recorded live class demo | A | Must |
| FR-11 | Final report of framework results | A | Must |
| FR-12 | Simple smartphone web application (KISS) | A | Must |
| FR-13 | Autonomous physical control, no human in the loop, ≥1 valid lap < 60 s | A | Must |
| FR-14 | Generalise to changed / unseen tracks (shape, colours, markings) | A,P | Must (track may change) |
| FR-15 | Three input modes sharing one driving core | P | Must |
| FR-16 | Controllers: PID, Pure Pursuit, MPC | P | Should (≥1 Must) |
| FR-17 | Hybrid AI controller (IL + PPO) | P | Could |
| FR-18 | Neural segmentation + hybrid perception | P | Should |
| FR-19 | Track Studio: procedural / editor / image import | P | Procedural Must; editor Should; import Could |
| FR-20 | Data Studio | P | Should |
| FR-21 | Calibration wizard & versioned profiles | P | Must (basic) |
| FR-22 | Manual keyboard + phone joystick driving with dead-man | P | Should |
| FR-23 | Benchmark framework and deterministic controller ranking | P | Must (basic) |
| FR-24 | Per-race experiment directory with metadata, config snapshot, logs | P | Must |

## 4. Safety requirements

| ID | Requirement |
|---|---|
| SR-01 | System starts **disarmed**; movement requires explicit arming |
| SR-02 | Emergency stop from UI and keyboard; overrides all controllers; latches until re-arm |
| SR-03 | Stop if frame age > threshold, perception confidence < threshold, controller deadline missed, NaN/inf command |
| SR-04 | Steering/throttle clamped to calibrated safe limits |
| SR-05 | Heartbeat thread transmits stop if no fresh approved command |
| SR-06 | Manual mode dead-man: stop when no client input for > T ms or WebSocket closes |
| SR-07 | Manual and autonomous modes mutually exclusive |
| SR-08 | No automatic resume after fault, reconnect or restart |
| SR-09 | Physical movement blocked unless calibration profile and physical-test authorisation exist |
| SR-10 | Firmware behaviour on communication loss is tested and documented; limitation stated |

## 5. Non-functional requirements (targets, measured honestly)

| ID | Target |
|---|---|
| NFR-01 | Sustained processing ≥ 20 FPS on the target laptop |
| NFR-02 | Perception ≤ 40 ms per frame (p95) |
| NFR-03 | Glass-to-glass video latency < 100 ms if hardware permits; always measured and reported |
| NFR-04 | No unbounded queues on the live path |
| NFR-05 | ≥ 95 % lane-retaining races on held-out simulation benchmark |
| NFR-06 | Install on Windows 11 with Python + pip only (one script); offline at runtime |
| NFR-07 | Reproducible experiments (seeds, config snapshots) |
| NFR-08 | No fixed road-colour dependency |

## 6. Interfaces

- Car: UDP 172.16.11.1:23458 (16-byte frame), RTSP `rtsp://172.16.11.1/live/ch00_1`
  (see `HARDWARE_FACTS.md`).
- User: browser (desktop / phone) to laptop over a local network; desktop-only fallback.
- Files: YAML configs, CSV, MP4, JSON metadata.

## 7. Acceptance criteria

See `PROJECT_PLAN.md §Acceptance` — primary criterion is a recorded, valid, autonomous
physical lap under 60 s with complete recording artefacts.
