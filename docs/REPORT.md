# Results report — Ex4 "The Amazing Race"

2026-12-28. Everything here was measured; what is simulated says so. Details and failed attempts: `DECISIONS.md`, `KNOWN_ISSUES.md`.

## 1. Result in short

The car drives itself around printed tracks using only its own Wi-Fi camera. The requirement (one full lap in under
60 s, no human in the loop) is met on three tracks:

| Track | Drive mode / profile | Recorded race | Full laps in 60 s | Lap time |
|---|---|---|---|---|
| Pink mat, easy layout (~2.3 m) | **Smart Turbo** | `20261227_192905_car` | 6 | 9.2 s while learning, then **~8.0 s** |
| Pink mat, easy layout | Turbo | `20261227_181816_car` | 6 | 8.5–9.7 s |
| Pink mat, easy layout | Normal | `20261227_174822_car` | 4 | ~13.0 s |
| White mat | `white_bend` | `20261224_192121_car` | 3 | 18.0–18.8 s |
| White mat | `white_fast` | `20261224_184400_car` | 3 | 18.0–19.0 s |
| Pink mat with two tight U-turns | `pink_u` | `20261224_174448_car` | 1 | ~37 s from standing start |

How laps are timed: there is no timing gate. A lap is the time until the camera shows the same view again (image
correlation), about ±0.3 s. The times of the listed races were re-checked for this report with a second script.

Limits of the evidence:
- "Inside the lane" was judged from the car's own video. The wheels are not visible in it. The body probably touched an
  edge line in the sharpest bends; no frame that was looked at in these races shows the car off the road.
- Reliability: after the last fix to the drive modes (D-075), all 6 drives on the easy pink mat ran the full 60 s without a fault
  (1 Normal, 3 Turbo, 2 Smart Turbo). Before it, three drives left the mat in a sharp right bend. The U-turn track is **not** reliable: 1 of the last 2 drives,
  after twelve failed ones during development.
- **The printed class mat (dark road, photo in the assignment) is not solved.** The car was never driven on it. In the simulator, 16 runs with
  four different settings (2026-12-28) completed no lap; its bends are tighter than on our tracks. An earlier success there used a wrong scale.
- The three drive modes were driven on the easy pink mat only; the white mat was driven with its own profiles.

## 2. How it works

```
car camera (RTSP) → lane detection → controller → safety supervisor → UDP commands to the car
                          └─ yellow centre line, wheel %, speed % → web page + recording
```

- **Lane detection** (classical, OpenCV): the picture is projected to the ground; the dashed centre line, the edge lines and
  the road area give the centre path. The road width is measured at the start and no road colour is fixed in the code.
  The path is remembered while the dashes are out of view in a sharp bend.
- **Controller**: Pure Pursuit along the path. A bend plan computes steering and speed from the bend's radius and the
  measured limits of this car. Video latency (~0.15 s) is compensated from the commands already sent.
- **Drive modes**: *Normal*; *Turbo* calculates the fastest speed for each bend; *Smart Turbo* also learns the closed track in
  two laps and then gets bolder where the previous laps were clean.
- **Safety**: starts disarmed; E-STOP; latched stop when the video is old, the lane is lost or the floor no longer looks like the
  track; never resumes by itself. Commands are sent from a separate heartbeat thread.

## 3. Simulation

A simulator of our own (see `SIMULATOR_REVIEW.md` for the comparison) renders the mat through the same camera model, with latency,
noise, frame loss and a vehicle model fitted to the real car. Tracks are generated, drawn in the Track Studio, or traced from photos of the real mats.

Controller benchmark, 50 unseen random tracks, 60 s each, **simulation only**
([`BENCHMARK_V1.md`](BENCHMARK_V1.md), "v2 + corner mode"):

| Controller | Clean races | Laps / 60 s |
|---|---|---|
| **Pure Pursuit (used)** | 94 % | 3.54 |
| PID | 86 % | 4.26 |
| MPC | 68 % | 3.76 |

"Clean" = at least one lap, no departure, no safety fault. Our target of 95 % was missed by one point. This benchmark used the
general settings, not the later mat profiles.

## 4. Training and tuning

| What | Method | Outcome |
|---|---|---|
| Controller parameters | random search on a tuning set of tracks, then one test on 50 unseen ones | used |
| Vehicle model | fitted to the car's recorded drives (turning radius, speed, lag) | used |
| Track learning (Smart Turbo) | learns the bends and the speed at each place during the race | used; ~8.0 s instead of 8.5–9.7 s per lap (few drives, battery not measured) |
| Learned driver | imitation of the MPC (DAgger), then PPO | works in simulation (92 % clean against 94 % for the classical one), **not used** |
| Road segmentation U-Net | synthetic images | IoU 0.974 on simulated images, does not transfer to the real mat, **not used** |

The learned driver and the network stay in the repository as experiments; the web app does not offer them.

## 5. Benchmark on real videos

**Real races**, measured live while driving:

| Race | Frames | Lane detected | Detection time, median / 95 % | Control rate, median |
|---|---|---|---|---|
| `20261227_192905` Smart Turbo | 1431 | 99.6 % | 30 / 48 ms | 28 Hz |
| `20261227_181816` Turbo | 1305 | 98.5 % | 39 / 54 ms | 24 Hz |
| `20261227_174822` Normal | 1399 | 100 % | 35 / 50 ms | 25 Hz |
| `20261224_192121` white mat | 1413 | 99.9 % | 31 / 48 ms | 27 Hz |
| `20261224_184400` white mat | 1387 | 99.9 % | 35 / 51 ms | 26 Hz |
| `20261224_174448` U-turns | 1377 | 93.0 % | 35 / 47 ms | 25 Hz |

"Detected" means the detector was sure of a lane, not that a person checked every frame. The target of 40 ms (95 %) was missed, the target of
20 control steps per second was met in the median. New versions were first replayed on recorded races (`scripts/replay_controller.py`) before being driven.

**Videos supplied with the assignment** (class mat):
`scripts/process_video.py` draws the overlay on any recorded FPV video and writes one CSV row per frame. On two real videos: 712 of 712
and 736 of 736 frames, detection 5.4 and 5.5 ms per frame (95 %, an earlier and simpler detector). The line is good on straights; in several sharp bends the detector is unsure or wrong.

## 6. Web application

One page for phone and computer: video with overlay, Start / Stop, E-STOP, autonomous or manual (joystick), drive mode, wheel and speed.
Further pages: Tracks (editor and generator), Dashboard (races and benchmarks), and Draw & Drive, an **extension that drives the simulated car only**.
Browser tests run it at desktop and phone size; it was not tried on a physical phone together with the real car.

## 7. Race recordings

Each race folder holds `original.mp4`, `overlay.mp4`, `race.csv` (`time,frame,wheel,speed`, one row per video frame), `telemetry.csv` and
`meta.json` (all settings). The camera delivers 25 frames/s. The live loop
always takes the newest frame and skips one that arrives while it is busy, and only processed frames are recorded: 4.8 % of the camera frames are
missing in the best race and 5.8–13.2 % in the others (at most 3 in a row), so the recordings hold 21.7–23.8 frames/s. The `frame` column is the
camera's own frame number, so every gap is visible, and the times are real. A recorded video processed offline (§5) gets a row for every frame.
The CSV files are in [`media/races`](media/races). Videos are too large for Git:
[videos on Google Drive](https://drive.google.com/drive/folders/14e8BnKvNtXPw7anIDdMof6Q64QTWgRER?usp=drive_link) (made with `scripts/export_race.py`).

## 8. What did not work, and what we learned

- **Road colour alone is not enough.** Where the margin has the colour of the road, the detected road spilled over the edge line.
  Following the dashes fixed it.
- **The camera sees too little in a sharp bend.** The dashes leave the picture for up to ~2 s; planning the bend while it is
  in view and remembering the path made the U-turn track possible.
- **The model must match the car.** The camera scale was wrong by a factor of 1.45 at first, and full left turns far wider than full right.
- **Braking by cutting the throttle** was jerky and was removed.
- **More speed in Smart Turbo** (version 2) was not faster in its one drive.

Open: the printed class mat, reliability on the U-turn track, driving it the other way round (tight left turns, the car's weak side), and an independent lap timer.
