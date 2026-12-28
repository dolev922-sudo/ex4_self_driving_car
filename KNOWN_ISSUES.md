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

- KI-17 Sim: with 0.2 s video latency the current Pure Pursuit fails at max throttle 0.5
  (0/10) but succeeds at 0.3 (10/10). No latency compensation yet (M4). Real latency unknown.
- KI-18 Sim: with random mat colours 4/10 runs were too slow (no departures): perception
  confidence drops → planner commands speed 0 → stop-and-go. Seed 8 drives ~3–5 cm off
  centre on one section (still on the road). To investigate in M4/M6.
- KI-19 Sim realism gaps: flat world, plain backdrop (no people/furniture/glare), no
  junctions or overlapping roads, kinematic (no slip) vehicle; vehicle/latency parameters
  are ASSUMPTION. Sim results do not predict physical performance until calibrated (M9).
- KI-26 Image import fails on the class mat photo: the road and the mat border share one
  dark colour, so no constant-width ring exists ("no closed road found"). Works on scans or
  drawings where the road differs from its surroundings (tests: rendered mats, 5 colour
  schemes, centreline < 5 mm mean error). Perspective photos are not rectified.
- KI-27 The class mat is tight: at the assumed road width 0.27 m its sharpest turns have
  R ≈ 0.10–0.13 m (left and right). The sim car (±25°, R_min 0.089 m) drives it, but below
  the 1.3× margin; a car with the PROVISIONAL ~8° left lock (R_min ≈ 0.30 m) could not.
  The real steering angles (M9 calibration) and the real road width decide this.
  Parallel stretches are only ~0.29 m apart centre-to-centre (neighbouring road visible
  in the camera) → perception risk.
- KI-28 Catmull-Rom curvature depends on point spacing: sparse points undershoot arc radii
  (12 points on a circle: R −15 %). The feasibility check always measures the spline that
  is actually driven, so it stays correct; keep control points ≤ ~5 cm apart on tight arcs.
- KI-24 Firmware failsafe ≈ 1.1 s (owner estimate): on a Wi-Fi drop the car keeps its last
  command for ~1 s; our heartbeat cannot help if the link itself is lost. Keep speeds low.
- KI-25 (FIXED 2026-12-18) g2g runs reported 1.1–3.8 s samples (up to every other sample in
  run 3): camera auto-exposure drifted a steady patch across the threshold and the matcher
  paired that spurious transition with the previous toggle. `LatencyMatcher` now matches each
  toggle at most once; spurious transitions count as `unmatched`. Old JSON summaries
  (median/p95) of 2026-12-17 include the artefacts; the documented values exclude them.
- KI-21 M4 held-out benchmark: best 94.0 % clean races (target 95 %). Remaining failures
  are perception dropouts on random-colour mats (see KI-18); fix belongs to M6.
- KI-22 Controller nominal model (steer full-scale 25°, dead-zone 0.08, motor lag) is
  PROVISIONAL; tuned gains in `configs/controllers/` are sim-tuned and must be re-checked
  at low speed on the real car.
- KI-23 `fastapi.testclient` warns that `httpx` use is deprecated (Starlette); harmless.
- KI-20 Sim speed: 640×360 frames with artefacts render at ~80 FPS and the closed loop
  runs at ~2× real time (perception-bound); 1000+ FPS only for physics / camera-less env /
  320×180 clean rendering.

- KI-29 The road U-Net is trained on synthetic data only and does **not** transfer to the
  real class mat: on real frames it marks much of the printed verge as road and parts of
  the real dark asphalt as not-road (visual check, 12 frames). Network-only lane estimates
  are valid on 70-72 % of real frames vs 89 % for the classical detector. Fix needs real
  labels (owner annotation in `/annotate`, then fine-tuning) - M6 follow-up.
- KI-30 No real-frame ground truth yet: the M6 exit metric (IoU / centreline error on
  real held-out frames) cannot be computed until frames are annotated with status
  "done". Only label-free proxies (valid rate, frame-to-frame jitter) were measured.
- KI-31 `hybrid` mode is close to the classical detector while the colour seed agrees
  (the colour mask dominates the average); the network only takes over where the colour
  model fails. Gains on real video are small (+1.3 / +2.9 pp valid rate).
- KI-32 The learned driving controller is faster than PID/MPC in the held-out benchmark
  but has more departures (92 % vs 94 % clean); per the ranking policy it is not
  deployed. Trained in a camera-less env whose perception-error model is an assumption.
- KI-33 Training throughput: synthetic segmentation data ~25-70 ms/sample (CPU);
  14 DataLoader workers + a 128-sample shuffle buffer fit in 16 GB RAM, 12 workers with a
  float buffer did not (Windows error 1455).
- KI-34 The web app is tested only with the simulator and headless Chrome (desktop +
  phone viewport). Not yet tried on a real phone over Wi-Fi, nor with the real car; the
  phone must reach the laptop while the laptop is on the car's Wi-Fi (phone on the same
  network, or USB tethering) - to check in M9.
- KI-35 The LAN token protects against accidental use on a shared network, not against
  an attacker on it (plain HTTP, no TLS).

## Open questions for the owner

See `PROJECT_STATUS.md §Questions`.

## KI-36 · 2026-12-21 · Open — Measured road width (0.12-0.16 m) is ~half the video estimate
- The owner measured the whole road (edge to edge) at 0.12-0.16 m. The camera model
  (lens height 32 mm, equidistant 120 deg, horizon 0.555 H) reads ~0.24-0.27 m from the
  videos. Ground distances in that model scale linearly with the lens height, so the model's
  metres are ~1.7-1.9x too large somewhere: lens height, FOV axis/model, pitch, or the
  videos were recorded on a different (larger) mat. Unresolved; the checkerboard
  calibration (PROJECT_PLAN calibration step 6) or a known-size object in the video settles it.
- `tracks/class_mat.json` was rebuilt at 0.14 m (length 4.60 m). At that scale the tightest
  turns are R = 0.049 m (left) and 0.061 m (right) on the centreline, while the sim car
  needs >= 0.116 m (kinematic 0.089 m at the PROVISIONAL 25 deg lock, x1.3 margin) →
  feasibility check fails. The real steering angles in degrees (still unmeasured) decide
  whether the car can take the hairpins at all, possibly only by using the full road width.
- Sim results on the class mat recorded before 2026-12-21 (M5/M7) are at the old 0.27 m scale.
- Update 2026-12-21: same mat confirmed by the owner. On both videos the model reads a
  median road width of 0.21-0.22 m, so the camera model's ground scale must shrink by ~0.65
  (lens height 32 mm → ~21 mm effective, or an equivalent FOV/pitch correction). Every
  metric parameter of the detector, the controllers, the generator and the benchmark was
  tuned at the old scale; fixing it means re-tuning and re-running the benchmark (M9).
- Update 2026-12-23 (lens calibrated, D-056): the calibrated fisheye lens gives ground distances within
  0.5–5.5 % of the current model on the centre column (same horizon and 0.032 m height). **The lens is
  ruled out as the main cause** of a ~0.65 scale factor. Remaining candidates: the mount pitch/true
  horizon on this car, the road-width reference, or the class-mat videos coming from a different
  camera/pose/recording path. Next: part B (extrinsics on the pink board), then re-check road widths.
- Update 2026-12-23 (part B done): measured pose h 29.6 mm, pitch 5.5°, horizon 0.573 H (checked by the
  owner's distance dots to ~1 mm). On the pink-mat races the road reads 119–134 mm with lens + pose vs
  tape 113–124 mm (current model: 105–114 mm). **The pink mat has no 0.65 scale problem with either
  model**; the factor exists only for the class-mat videos (KI-46), so those videos most likely came
  from a different camera, mount or recording path. The ±8 % residual on the pink mat is open (pitch
  while driving, what the detector's width spans vs the tape's edge-to-edge).
- The car in the owner's videos may have had stronger steering than the owner's car, so
  the hairpins are not proof that the owner's car can make them.
- Fixed 2026-12-21 (D-031): effective camera height 0.0209 m, all metric parameters rescaled,
  controllers re-tuned, benchmark v2 (PP 92 %, PID 80 %, MPC 74 % clean, sim). Still open:
  the physical cause of the scale error, and the class mat at 0.14 m, where all three
  controllers leave the road in lap 1 in sim (turns tighter than the car's assumed lock).

## KI-37 · 2026-12-21 · Open — Class mat: the camera loses the road in the tight turns
- Owner test 2026-12-21: driven by hand with the phone app at full lock and very low
  speed, the real car makes the tightest hairpin on the real mat without leaving the road.
- Sim at the real scale (Pure Pursuit, latency 0.15 s): the run leaves the road at
  s ~ 0.7 m, the first tight turn (R = 0.052 m on the centreline), at 25 deg lock. With 30-40 deg
  lock the result is the same; with a 0.25 m/s speed cap the car stops at that turn
  (perception 'lost' in 1126 of 1197 cycles) and never finishes a lap. Frames show why:
  near the turn the 32 mm-high camera sees the outer kerb, and the continuation of the road
  is outside the view or only at the image edge, so the detector loses it; the turn starts
  too late.
- Update 2026-12-21: corner mode added to the shared controller pipeline (D-032). Nominal
  class mat in sim: 2 clean laps of ~25 s. Randomised class mat: success depends mostly on
  the steering lock (13/21 races reach a lap at >= 26 deg, 3/75 at 20-23 deg) and on the
  colours, so the real lock in degrees is now the key measurement.
- Not a steering-lock problem alone. Needs a tight-corner behaviour (slow down when the
  visible road ends, turn at full lock towards the side where the road continues, re-acquire)
  or a map-based prior of the known mat. Steering angles in degrees are still unmeasured.

## KI-38 · 2026-12-21 · Open — Floor throttle dead zone is much larger than modelled
- Circle test on the floor: normalized throttle 0.4 (raw 132) barely moved the car. The
  controller's nominal model and the simulator assume a dead zone of 0.08, so their low
  speeds (corner crawl 0.12 m/s → throttle ~0.2) would not move the real car at all.
- Next: re-run the circle test from throttle 0.6 upward (+ key) to find the first throttle
  that drives on the floor, then set `throttle_dead_zone` in the controller model and the
  sim from it. The profile maps normalized 1.0 to raw 138 (instructor forward 0x8A).

## KI-39 · 2026-12-21 · Resolved 2026-12-23 — No internet while the laptop is on the car Wi-Fi
- **Update 2026-12-23:** the laptop now has internet (cable) while it is on the car Wi-Fi, so
  hardware sessions can be run with Claude live; tests no longer have to be offline one-command
  scripts. Unchanged: no car movement without the owner's explicit approval. Pause OneDrive during
  recordings and races. To do once: re-measure glass-to-glass latency with internet connected.
- The car's Wi-Fi gives no internet, and the owner has no USB tethering, Ethernet or second
  Wi-Fi adapter. Claude cannot help live during any hardware session.
- Rule: every hardware test is a script that runs on its own (no Claude), is started with a
  single command, and writes its results to a file (JSON/CSV) under `recordings/<test>/`
  (git-ignored; the existing scripts already do this: `stand_tests/`, `latency/`, `races/`).
  The owner runs it, switches back to the home Wi-Fi, and Claude reads the files.
- The race itself runs fully offline (live server, perception and control on the laptop).
- KI-38 follow-up (2026-12-21): `live_server.py --throttle-dead-zone X` overrides the controller model's dead
  zone for the live run (the simulator plant keeps 0.08, so a sim session with a large
  override drives too fast). First mat runs use 0.55 (floor: 0.4 barely moved, 0.6 slow).
- KI-38 follow-up (2026-12-21): first autonomous mat runs (`recordings/races/20261221_191137_car`,
  `..._191213_car`; dead zone 0.55, max throttle 0.8) commanded at most normalized 0.72 =
  raw 135; owner: too slow to complete the track. The 0-1 range spans only raw 128-138 (the
  instructor's forward value), so the controller has ~5 usable steps on the floor.
  `live_server.py --throttle-raw-max N` (car only, N <= 200) widens it; raw > 138 is
  untested on this car - test in Manual first.

## KI-40 · 2026-12-21 · Fixed — Autonomous mode never moved: road colour model stuck from the floor
- Real-car races `recordings/races/20261221_1923*_car` / `..._192416_car`: in Autonomous the
  detector reported confidence 0 on every frame, so the controller held throttle 0. The colour
  model had been seeded while the car sat on the office floor; a new seed only updates the
  model if it agrees with the old one, so it never re-learned the white road.
- Fix: the live session resets the detector at every Start (the car must stand on the road
  when Start is pressed). Replaying the same videos with a fresh detector: 100 % valid
  (`192357`), 85 % (`192416`).
- Observed: this mat is a white road with black edges and a black dashed centre line; the
  detector follows one lane (tracked width at the 0.10 m lower clamp). Whether the owner wants
  lane or full-road driving is open.
- KI-38/KI-40 follow-up (2026-12-21, race `20261221_194302_car`, second mat, `baf28ec`): Autonomous
  now drives (valid 86 %), but the speed planner held normalized 0.53 = raw ~140 (latency cap
  ~0.28 m/s in the nominal model) and the owner reports "very slow". The car stopped before a
  ~90 deg left turn: the row-scan path runs straight to the outer edge, steering stays ~0,
  confidence drops to ~0.2 and the controller stops (corner mode needs a bent path end, which
  the detector never produced). Next: wider raw range (`--throttle-raw-max 170
  --throttle-dead-zone 0.15`), and a turn cue for sharp turns, tested offline on this video.
- KI-38 follow-up (2026-12-21): `stand_test.py --i-confirm-safe-environment speed` drives
  straight runs at fixed raw throttle values (default 134,136,138,140,145,150,160; 2 s each)
  and asks for the distance in cm after each run -> speed table for `NominalModel` (not run yet).

## KI-41 · 2026-12-21 · Open — Office mat: detector drifts into the white margin outside the edge line
- Race `recordings/races/20261221_204111_car` (D-036 settings): valid 47 %, repeated stops at
  the outer edge of turns. The whole sheet is white, so the colour mask also accepts the white
  margin between the solid edge line and the paper edge (and the floor-coloured gaps); in turns
  the row tracker moves into that margin or towards the paper edge. Many frames also have
  hands/feet in view.
- Next: owner records a slow **manual** lap of the whole track (Live page, Manual mode; the
  race recorder saves video + telemetry) so perception can be developed offline on every
  turn; a line-based boundary model (dark lines as road edges) is the likely fix.
- 2026-12-21 (D-038, partly addressed, not yet tested on the car): race `20261221_210832_car`
  showed a second cause - a black edge line entering the seed patch widened the colour model
  (L variance x9) and the floor became "road" (mask 75 % of the BEV). Mitigation, opt-in per
  mat (`--det-param seed_inlier_update=1`): when < 90 % of the seed patch matches, the model
  updates only from the matching pixels. Defaults unchanged because it lowered the sim
  class-mat robustness (see D-038). The owner declined the manual lap; validation is on the
  recorded races + class videos + sim. Still open: a boundary model that treats solid lines as
  walls without cutting roads that have a solid centre line.

## KI-42 · 2026-12-22 · Open — No racing line: the car drives the centre line
- Owner wants out-in-out lines (wide entry, inside apex). A corridor min-curvature line is
  implemented (`--param racing_frac=0.3`) but lost 5/12 class-mat sim runs with no lap-time
  gain (D-041): the camera sees too little of the turn exit to plan a line through it.
- Possible next steps: speed planning on the visible curvature is the main lap-time lever;
  a racing line would need a longer view (higher/tilted camera) or a track memory from lap 1.

## KI-43 · 2026-12-22 · Open — Weak left steering limits left hairpins
- Floor arcs (HARDWARE_FACTS section 5): R_rear ~0.19-0.22 m left vs ~0.07-0.09 m right;
  raw left lock 64 (wheels stop moving below ~56-60). Sharp left turns on the mats may be
  physically too tight. Software: chain cue + corner mode (D-042); optional
  `--param wide_entry_frac=0.5 --param wide_entry_sides=left` (untested on the car).
- Owner check: mechanical steering trim / servo horn position (hypothesis H-STEER-1).


## KI-44 · 2026-12-22 · Resolved (D-048) — Camera model reads ~0.73 of real distances
- Pink mat road: 11.2 cm line-to-line in the photo (scale from the car length), 8.1 cm in the
  camera model. The class-mat calibration (D-0xx, road 0.14 m) set the effective camera height.
- All live parameters are tuned in these model units, so the pink simulator runs in model units
  too (`make_pink_mat_track.py --model-scale 0.73`). The controller's nominal wheelbase (real
  0.0416 m) is therefore ~1.37x too long relative to the perceived geometry.
- Fix later (one change, then re-tune): camera effective height x1.37.

## KI-45 · 2026-12-22 · Open — Live page video slows perception
- With the browser Live page open, perception took 33–41 ms p50 (p95 136–209 ms, loop 18 Hz);
  closed: 15–20 ms p50 (32 Hz). The MJPEG overlay encoding competes with the detector
  (same process). For autonomous runs keep the page closed or lower its frame rate.

## KI-46 · 2026-12-22 · Open — Class mat width vs camera height
- With the measured lens height (0.032 m) the class-mat videos read a road ~0.21 m wide; the owner
  reported 0.12–0.16 m ("the whole road"). The 2026-12-21 calibration forced 0.14 m by lowering the
  camera to 0.0209 m, which made the pink mat read 0.072 m against 0.113–0.124 m taped.
- Open: what the class measurement covered, or a lens-model error. Needs a checkerboard / floor-marker
  calibration (KI-36) or a re-measure of the class mat.

## KI-47 · 2026-12-22 · Open — Auto-width estimate drifts during a lap
- Manual lap `20261222_213446_car`, SI: 0.109 m on the start straight, 0.13–0.14 in the first
  turns, 0.077 m on later straights. The running width estimate is not held to the start measurement.

## KI-48 · 2026-12-22 · Resolved 2026-12-23 (D-052) — Pink track is at the physical limit of the modelled car
- ORACLE (perfect pose, no perception), profile pink_v1, constant speed, lookahead 0.04-0.06 m:
  the only valid lap is left lock 18 deg, 0.04 m/s, centre line (46 s). 0.06-0.30 m/s and all left
  lock 12 deg runs leave the road. Departures: both right U-turns (173/175 deg, min R ~8.2 cm) and
  the left 81 deg turn right after U1 (min R 14.9 cm, S-bend with ~8 cm between the turns).
- Cause in the model: understeer K = 30 shrinks the lock with speed (x1.11 at 0.06 m/s); right lock
  27 deg gives a rear-axle radius ~0.09 m, left 18 deg ~0.14 m, left 12 deg ~0.21 m.
- K = 30, the left lock (12-18 deg, KI-43) and v_max are PROVISIONAL. The owner's manual lap shows
  the real car can drive the track, so the model may be pessimistic. The camera pipeline cannot do
  better than the oracle: these values must be measured before tuning the controller (R1-P7).

## KI-49 · 2026-12-23 · Open — Speed map conflicts between drives
- Manual-lap VO: ~0.10 m/s at throttle 0.5 straight (n=12 steady samples) and 0.08-0.12 at lock,
  no slow-down at lock. Earlier: ~0.18 m/s at 0.47 straight and a stall at 0.46 at lock (run 10).
  Possible causes: battery level, floor, camera scale (KI-36). pink_v2 uses the manual-lap values.

## KI-50 · 2026-12-23 · Open — Edge lines vanish from the road mask in the U-turns (pink mat)
- Baseline (sim, pink_v2 detector, a placement every 1 cm through both U-turns, ground truth for
  evaluation only): the road region reaches the OTHER leg of the hairpin in 14 % of placements
  (s 1.29-1.40 and 2.47-2.53; 29 % with camera artefacts), area beyond an edge line > 20 cm2 in
  52 % (88 % with artefacts), detector valid in 64 %, centre error median 9 / p90 48 mm.
- Mechanism (mask stages inspected): (1) the 8 mm line is ~1.6 BEV cells; after blur and bilinear
  sampling parts of it pass the road-colour test, leaving holes; (2) `_fill_enclosed` fills every
  non-road piece with road colour on both sides - meant for the dashes, but on a mat where the
  margin is road-coloured it also erases whole edge-line segments. Not image resolution: 1280 px
  does not reduce it.
- Real frames (run 7, manual lap) in the U-turns: the camera sees mostly the floor beyond the mat
  and a road strip of ~0.1 m; the edge line and dashes near the car are clear. There the problem is
  little visible road, not a leak.
- Metric caveat: the pink sim world is a photo; its lines differ from the traced centre line by
  ~5-7 mm, so line-exact metrics need a tolerance (15 mm used).
- 2026-12-23 opt-in fix tried (`line_walls` + `region_max_z_m`, DetectorParams, off by default):
  U-turn placements, other-leg leak 14 -> 4 % (camera artefacts 29 -> 11 %), centre error with
  artefacts median 39 -> 11 mm; most of the clean-image gain comes from the 0.30 m range limit
  alone. Manual-lap replay (Pure Pursuit, re-arm after latched stops): steering side agrees with
  the human 46 -> 53 %, wrong-side frames 182 -> 120; run 7 replay: lost frames 40 -> 102.
  Pink closed loop: no change (first failure is KI-51, before the U-turns). Held-out 50
  (`benchmark.py --det-param`): clean 92 -> 84 % -> NOT in any profile.

## KI-51 · 2026-12-23 · Open — Corner commit cuts the first right turn (pink sim)
- Every pink-sim run (10/10, both detectors) first leaves the road at the 90 deg right turn
  (s 0.55-0.90, median radius 0.15 m, min 0.067 m), on the INSIDE: the corner/commit mode steers
  at full lock (rear radius ~0.07-0.09 m) from s ~0.60, the car cuts the corner and a body corner
  goes 65-211 mm past the inner edge for 3-8 s (`sim_run` now prints these excursions).
- Not "slightly over the line" (owner: a brief touch that returns to the lane is acceptable in the
  race): these are real departures. Cause is control (full-lock commit for a moderate-radius turn),
  not perception.
- 2026-12-23 tried and reverted: corner / commit steering from the measured path curvature
  instead of full lock. The per-frame curvature of the visible path swings 0.2-24 1/m within the
  turn (true ~6.7); a 0.6 s median is steadier but, when the corner starts, the visible path is
  mostly the straight before the turn, so the turn is under-estimated: the car now leaves on the
  OUTSIDE at s ~0.76 (6 seeds x gain 1.0 / 1.3: 0 laps). The needed radius is not observable
  from the current path at commit time. Next candidates: during commit follow the visible road
  when it is credible (lock only when the road is out of view), or take the radius from the
  traced edge lines, which reach further.
