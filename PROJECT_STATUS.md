# Project Status

## ▶ Submission (2026-12-28)
Submission state: start with `README.md` and `docs/REPORT.md`; requirement by requirement in `REQUIREMENTS_TRACEABILITY.md`.
- The real car now uses `configs/profiles/race.json` when no `--profile` is given.
- Race videos now keep the real frame times (before: written at 20 frames/s, so 60 s played for ~71 s); `scripts/export_race.py` corrects older races.
- The Live page hides the perception choice while there is only one.
- Hand-in folder `submission/` (local, not in Git): five real races and the two processed videos.
- Tests 2026-12-28: 596 pass (578 code + 18 browser). Three browser tests hit their time limits while everything ran in parallel and passed alone.
- Demo recording (FR-10): owner decided on 2026-12-29 to hand in the best real-car race, `20261227_192905_car`. Videos are on Google Drive, linked in the README (all 49 files checked, public link).

## ▶ Current work (2026-12-27): extension "Draw-and-Drive", E1 accepted, E3 (simulator) delivered, awaiting owner review
**Original assignment: achieved (owner-reported, 2026-12-26).** The owner reports several recorded physical laps. This settles the "owner has not confirmed the
lap" notes below as far as the owner's own judgement goes. Recordings with full laps found by the earlier analysis, all under 60 s per lap: `20261223_181004_car` (easy pink track, 3 laps, ~15 s),
`20261224_174448_car` (U track, 1 lap, ~37 s from Start), `20261224_184400_car` (white mat, 3 laps, ~18 s), `20261224_192121_car` (white mat, 3 laps, ~18 s),
`20261227_154820_car` (easy pink track, 4 laps, 13.3-15.0 s, `white_sprint`). Known limits stay as
written below: the wheels are not visible, edge lines were probably touched in places, and the U-track lap was 1 of 2 tries.

**Extension:** draw a path on a live overhead video; the car follows it using the overhead camera, with its own camera as a stop-only safety layer.
- Design: `docs/EXT_DRAW_AND_DRIVE.md` · plan: `PROJECT_PLAN.md`, stages E0-E6 · decisions D-066 to D-068 (accepted), D-069 and D-070 (Proposed).
- **E3 delivered (simulator only):** Go / Stop / E-STOP on the Draw & Drive page; the simulated car follows the drawn path from a synthetic overhead video, with the car's own camera as stop-only layer.
  Start: `.venv\Scripts\python.exe scripts/live_server.py --sim --draw`, then http://127.0.0.1:8000. Settings has "Test a problem" to see the safety stops. `--draw --car` is refused.
- **E3 results** (`scripts/drive_eval.py --n 50 --seed 7000`; seeds not used while developing; whole chain from picture to steering; latency 0.15-0.35 s known within +-0.03 s, varied car; SIM ONLY):

  | Target | Result |
  |---|---|
  | >= 95 % finish | 50 of 50 |
  | Largest path error <= 30 mm | 20.5 mm (median over the drives 4.8 mm) |
  | No body corner off the area | 0 of 50; smallest distance to the edge 13 mm |
  | Every injected problem ends in a latched stop | covered marker, frozen or missing video, moved camera, jump, held car, FPV lost, object ahead, off the path, edge, E-STOP, closed page, hung control thread (over UDP to the mock car) |
  | Control loop >= 25 Hz, both videos, page open, recording | 25 Hz is checked in the browser tests; 29.6 Hz seen |

- **Found for E4:** one raw throttle step is about 0.06 m/s in the model, so real speed control will be coarse; the profile lacked the car's raw settings (added, D-070).
- **E1 delivered and accepted (simulator only; no camera, no car):** page `/draw` in the web app: draw or click a target, colours with reasons, "Fix it", preview of the drive, move the car, area size, speed.
  Start: `.venv\Scripts\python.exe scripts/live_server.py --sim`, then http://127.0.0.1:8000/draw. The page cannot move the real car.
- **E1 results** (first run, before the E3 change to the shared follower; `scripts/draw_eval.py --n 200 --seed 9000 --workers 8`; random drawings with seeds not used while developing; SIM ONLY):

  | Target | Result |
  |---|---|
  | No path shown green fails the simulated drive | 0 of 22 green drawings and 0 of 174 green fixed paths fail an independent drive (finer step, other noise) |
  | "Fix it" >= 90 % of moderately infeasible drawings | 99 % (174 green, 24 yellow, 2 not possible, of 200); shift median 3.1 cm, 95 % 7.8 cm |
  | Quick check <= 100 ms (95 %) | 42 ms (max 151, n 78) |
  | Simulated check <= 500 ms (95 %) | 439 ms (max 541, n 51) |

  Repeated after that change (`--workers 12`, so partly other drawings): 0 of 27 and 0 of 183 fail; Fix it 98 %, shift median 3.1 cm, 95 % 8.6 cm; quick check 15 ms, simulated check 170 ms (95 %).
  Most random drawings are red (171 of 200), so the green sample from raw drawings is small. "Moderately infeasible" = worst turn 0.4-1.0 x the minimum radius, body at most 5 cm outside.
  The follower and the checker share one vehicle model, so these numbers say nothing about errors in that model; E4 measures it.
- **Web app restyled** (all pages, desktop and phone): shared top bar and style, D-069.
- **Live drawing improved after owner feedback (2026-12-27):** one smooth line instead of a jagged line over a delayed coloured one, no red specks from hand jitter, the line no longer vanishes for ~0.1 s after release.
  Planning code and "Fix it" unchanged, so the E1 results above still apply to them (the batch does not include the browser smoothing).
- **Tests:** 564 passed (546 without a browser + 18 browser tests), run in parallel parts on 2026-12-27. New in E3: `test_overhead.py`, `test_draw_session.py`, 3 browser tests.
- **Owner answers (2026-12-26):** camera Galaxy S24 Ultra (USB with a webcam app), mount for any height, driving on the floor. Design section 9.
- **Next, after the owner's review:** E2 (overhead camera, calibration, tracking; car moved by hand). E4 needs E2 and approval for each test. Open before E2: photo of the floor, photo of the car's roof next to a ruler,
  measured drive area, marker card, webcam app (design, section 12).
- **Working tree:** code and notes from the sessions up to 2026-12-24 (D-058 to D-065, new profiles, white mat) are still uncommitted, and the branch is 17 commits ahead of GitHub.

## Lane-following handoff (2026-12-23 to 2026-12-24)
**Goal now:** one valid autonomous physical lap on the owner's **new, easier track** (pink mat, black
edge lines, black dashed centre line, pink margin outside the lines, road ~10-11 cm in model units: auto width 9.5-10.4 cm,
black-line pixels projected to the ground 10.7-11.1 cm; an earlier "~21 cm" here was most likely the run-1 leak).
**Result: run 5 (2026-12-23) drove three full autonomous laps, ~15 s each, without a stop or a touch.**
The camera stayed between the lines in every frame checked; the wheels are not visible, so a slight touch of
the outer line in the sharpest right bend is not ruled out. Owner has not confirmed the lap as valid yet.
**Command (run 5; everything is in the profile):**
```
echo CAR | .venv\Scripts\python.exe -u scripts/live_server.py --car --i-confirm-safe-environment --profile configs/profiles/pink_v2_fast.json
```
Place the car so that the mat edge / bare floor is on its LEFT (clockwise, mostly right bends).
**Next (owner, 2026-12-23): the harder U track** (`tracks/pink_mat.json`). **first full lap: run `20261224_174448_car`, ~37 s from Start** (details in the run list; owner has not confirmed it as valid). Command:
```
echo CAR | .venv\Scripts\python.exe -u scripts/live_server.py --car --i-confirm-safe-environment --profile configs/profiles/pink_u.json --steering-left-raw 48
```
Same direction (mat edge on the car's LEFT, U-turns to the right). Throttle is ~0.44: if the car stalls, add
`--param v_cap_mps=0.13 --param corner_entry_mps=0.13 --param corner_speed_mps=0.13` (worse in the simulator).
Keep `pink_v2_fast` for the easy track: the U options made its simulator runs worse.
**U-track runs (all 2026-12-23, no lap):**
- `183656` 9.5 s: off in U-turn 1 (look-ahead bug, mat border taken for dashes; fixed).
- `184709` 5.2 s: off in the first right bend; the dashes ran across the view, the turn side was lost and the steering
  let go (fixed: `path_bend_deg`). Latched stop worked.
- `184954` 17.6 s: first bend, U-turn 1 and the left bend driven; the left bend ran wide (3.5 s at full left, weak side,
  owner confirms: hardware limit), so the car met U-turn 2 on its inside line and ran off. Latched stop worked.
- `190054` 20.2 s (with the earlier left turn-in): off the road in U-turn 1. No dashes for 1.2 s at full right; then
  `dash_hold_frames` 30 ran out (13.9 s), the detector fell back to the road region (same pink outside the line), called it valid,
  and the steering straightened. The left turn-in was therefore not tested live. Lifted by hand at ~17.5-18 s.
- `20261224_141414` 11.2 s (no road-region fall-back, lift stop on): first bend and most of U-turn 1 driven between the lines;
  the 1.5 s latched stop fired just as the dashes came back into view on the right. At full right the car did only ~0.05 m/s.
- **Run 20261224_141743 (23.0 s, no lap, best so far):** first bend, U-turn 1 and both left bends driven; U-turn 2 failed:
  turned in ~1 s too late from the inside of the road, then a floor joint was taken for dashes and the steering went left.
  Fix (owner's idea, D-061, `pink_u` only, **not driven yet**): the turn is planned while it is still in view, and the road
  shape is remembered. Replay: turn-in at 20.2 s instead of 21.3 s. Simulator with the measured car: 7 laps of 8.
  Speed: faster straights exist (`memory_straight_mps`) but failed 2 of 6 simulator runs; stay off until a real lap.
- **Run 20261224_145708 (11.7 s, no lap):** first drive with turn planning; off the road in U-turn 1 because of a bug in it: full left for
  0.4 s in the middle of the right turn (it used a part of the path already passed). Fixed and checked on six recordings (D-061 update).
  The charged car was also faster (~0.2 m/s at throttle 0.44): `speed_hold_mps` 0.12 now holds a measured speed.
- **Run 20261224_153155 (22.8 s, no lap):** U-turn 1 passed; lost in the left bends after it (steering eased mid-bend, late start on the weak
  side, then the line was read from its far end while the car stood between two roads). Stopped by the surface latch at 22.8 s.
  Fixes in D-061 (last update), pink_u only. The video link dropped once right after connecting; restarting the server fixed it.
- **Run 20261224_154933 (20.2 s, no lap, furthest so far):** U-turn 1 and both left bends driven, ~6 cm wide; off the mat in U-turn 2.
  Fixes (D-061, last update; pink_u only): the car checks whether it can make the next turn and keeps to its outside if not (owner's idea);
  U-turn 1 is no longer eased half-way. Open: no rescue once the car leaves U-turn 1 on the inside of the left bend.
- **Run 20261224_164426 (17.3 s, no lap):** same places passed, left U-turn 1 on the wrong side of the line again, off the mat in U-turn 2.
  Fixes (D-061, last update; pink_u only): steers back to the line it saw last instead of into the next bend; enough throttle in planned turns.
  **Not driven yet.** Next: try `--steering-left-raw 56` (owner approval) and measure the left radius from the video (now 0.187 m).
- **A/B test of the left lock (owner's idea). Run A = 20261224_170744, `--steering-left-raw 48` (22.3 s, no lap):** left bends driven ~3 cm wide
  with the line in view all the time (run 164426, raw 64: ~9 cm). Full-left radius 0.164 m (67 deg of turning) vs 0.175 m with raw 64 in 164426
  (150 deg, same method; segments spread 0.144-0.187, so 1 cm is within the noise): PROVISIONAL, not conclusive. The code also changed between
  the two runs (rejoin rule), so run B (raw 64, same code) is needed. Stopped in U-turn 2: the car came in ~5 cm on its inside (right),
  the planner still steered right at 19.0-19.3 s, and the car then crossed the line. Not fixed yet (no code change between A and B).
  **Run B = 20261224_170959, raw 64 (28.8 s, no lap):** ~8 cm wide in the left bends, radius 0.196 m, very slow at times (weak battery?). Raw 48
  looks better, not proven (table in D-061). Both runs failed in U-turn 2 in the same way; fix: `turn_check_inside_m`, plus `stall_boost`
  (pink_u only). **Not driven yet.** Next run: charged battery, `--steering-left-raw 48`.
- **Run 20261224_174448 (60 s, stopped by the script's time limit, no fault): FIRST FULL LAP on the U track.** `--steering-left-raw 48`, all fixes above.
  Back at the start position after 37.1 s from Start; 33.2 s between two passes of the same place at speed (matching the camera view, +-0.3 s).
  The first ~3.5 s it hardly moved. Then most of a second lap: past U-turn 1 and into the left bend when time ran out. Mean speed ~0.09 m/s.
  Distance from the centre line (dashes fitted to the track map, 3-20 mm fit error, PROVISIONAL): mostly 2-5 cm, up to ~6-9 cm at the first right
  bend and ~7 cm at the start of the second lap. The line is ~6 cm from the centre and the car is 3.2 cm wide, so it very likely touched the edge lines.
  No frame looked at shows the car outside the road, but the wheels are not visible. Second-lap distances could not be fitted.
- **Run 20261224_175653 (30.1 s, no lap; same code and settings as the lap):** stopped by the 3.0 s blind limit inside U-turn 2. In the frames the car is
  still on the road and turning: ~65 deg turned since the dashes left the view, ~22 deg/s (the lap: ~26 deg/s, dashes back after 1.9 s). Lap reliability so far: 1 of 2.
  Fix (D-060 update, pink_u only, **not driven yet**): `safety.blind_turning_stop_s` 5.0 while the floor shows the car really turning.
- **White mat (owner's photo, 2026-12-24): THREE FULL LAPS in one 60 s drive** (D-062, run `20261224_184400_car`; owner has not confirmed them as valid). Profile `white_fast`, track `tracks/white_mat.json` (`scripts/make_white_mat_track.py`):
  3.3 m, tightest right bend R 0.15 m, left 0.54 m, no tight U; lengths rest on an ASSUMED road width of 0.1185 m (tiles come out as 0.62 m). Clockwise, mat edge on the LEFT.
  ```
  echo CAR | .venv\Scripts\python.exe -u scripts/live_server.py --car --i-confirm-safe-environment --profile configs/profiles/white_fast.json
  ```
  **Run 20261224_182730 (20.8 s, no lap):** straight, first bend and left bend followed well; off the road in the last right bend, stopped by the 1.5 s blind
  limit. Two dashes were in view at 19.0 s, but this profile needed three and fell back to the road colour (all white) -> steering went straight/left.
  Fixed (rules from pink_u; replay: +0.6 to full right instead of -0.3 at 19.2 s, turn-in ~0.5 s earlier). 
  **Run 20261224_184400 (60 s, no fault, stopped by the script's time limit):** fix above, normal speed. Same camera view as at 1.5 s again at 20.4, 38.6 and 56.5 s:
  laps of 18.9, 18.2 and 17.9 s (+-0.5 s). Distance from the dash line at the camera: median 8, 95 % 34, max 69 mm, the maximum at the same place each lap
  (inside of the last right bend; straight-line estimate, reads ~1-2 cm too much in bends). The edge line is ~59 mm away and the car 32 mm wide: it
  probably touches the inner edge line there. No frame looked at shows the car off the road; the wheels are not visible.
  Speed (floor flow / dash motion, rough): straights ~0.17-0.27 m/s although 0.13 is asked for (throttle trim at its -0.03 limit), right bends only ~0.05-0.12 m/s.
  Floor odometry looks unreliable on the plain white mat (measured heading stood still for 1 s while the pictures turned).
  Simulator with the final profile: 6 of 6 laps, no excursion.
  **Bend plan (owner's idea, D-064), profile `white_bend`: driven, three laps of 18.0-18.8 s** (run `20261224_192121`, 60 s, no fault). Smoother steering, same lap time.
  **Next: `--profile configs/profiles/white_sprint.json`** (D-065): the same plus 0.30 m/s on long straights. Driven 2026-12-27 on the EASY PINK track (run 20261227_154820, `--param bend_v_straight_mps=1.0 --max-throttle 0.7`):
  four laps, 13.3-15.0 s, no fault; not yet on the white mat. Use it for both; the U track keeps `pink_u`. Bend speed (0.17 cap) now sets the pace.
  **Next drive, needs the owner's go: `--profile configs/profiles/race.json`** (D-073, D-074) = `white_sprint` + an earlier, wider turn-in + enough steering in sharp corners
  (the calculation asked for 0.1-0.3 of the lock where 0.6-0.8 was needed) + the measured speed in the motion model (D-075).
  **Turbo** (D-075): the same profile, `--turbo` or the Turbo button on the Live page: calculates the fastest speed per bend. Both drove 60 s without a fault on the easy pink mat on 2026-12-27 (Normal ~12.2 s, Turbo ~11.0 s per lap, line valid 100 %).
  Turbo version 2 (D-076) then drove 60 s without a fault: laps 8.9-9.8 s, line valid 99.6 %, but wide at the entry of sharp right bends (line out of view ~0.3 s at 50.7 s). The owner does not want earlier slowing for now.
  Turbo version 3 (D-077, straight push up to 0.45 m/s, throttle limit 90 %) drove 60 s without a fault: ~8.8 s per lap measured from place to place (version 2: 9.7 s, Normal: 13.0 s), line valid 98.5 %. The limit is now the sharp right bends. `white_sprint` alone left the mat in run 20261227_164336 (car faster that day at the same
  throttle). Braking by cutting the throttle (D-072) was jerky and is removed. The faster bends of D-071 (laps 11.3-12.9 s, but wide) come back after a clean run. Simulator (white): ~2 s less per lap, no wider.
  Replaces the order given for D-063 below. The low bend speeds below (0.05-0.12 m/s) were a measuring fault; the real value is ~0.15.
  **Faster (owner's wish, D-063, off by default, not driven yet):** first one clean lap with the profile as it is (~23 s in the simulator), then
  `--param speed_straight_mps=0.20` (17-19 s), then 0.25 (~16-18 s). On the old white-mat videos the path no longer runs to the mat edge; single wrong frames remain
  there (short square dashes, unlike the new mat's long ones).
  **Smart Turbo** (D-078, `--smart-turbo` or the button): Turbo that learns the track in two laps and then gets bolder lap by lap. Drove the easy pink mat
  for 60 s without a fault (run 20261227_192905): 8.0-8.1 s per lap once learnt (Turbo 3: 8.2-9.7 s), 15.95 m, line valid 99.6 %. Version 2 (D-079, harder acceleration out of bends once fully bold) drove 60 s without a fault (run 20261227_195944) but was not faster (8.1-9.6 s per lap): the push hardly acted. In the simulator wider with a very full battery.
- **Open, seen before this run (174448):** standing still and DISARMED, the tracked path once started at the second dash and bent off to the right for as long as
  it was watched (8 s, 166 frames); a fresh detector on the same pictures was right. Start resets the detector, the server was also restarted. Not fixed.
- **Close games first:** with TF2 running `loop_hz` fell to 14-17 and the run was not started; idle it was 20-25.
- Before a run check `loop_hz` >= 20 in `/api/status`: right after the server started it was ~6 Hz for a while (cause not found), then 25 Hz.
- **Battery (owner's suspicion, LIKELY, not measured):** at the same throttle 0.44 the median straight-line speed (dash motion
  between frames, rough) was 0.157 / 0.156 / 0.151 m/s in the first three runs and 0.123 m/s in `190054`, ~20 % slower. A slower car also
  turns less during the 30 blind frames. Charge fully first and repeat the same run before judging or changing the tuning.
  The real speed at 0.44 is also above the 0.10 m/s the profile asks for.
**Next for the U track:** repeat with `pink_u`, now with `safety.blind_corner_stop_s` 3.0 (D-060 update; not driven yet).
Watch: U-turn 1 to the end, the left bend, U-turn 2. If the car nearly stalls at full lock, a little more corner throttle is the next thing to try.
- **Safety finding, run `190054` (fixed offline, not tried on the car):** when lifted, the car stayed ARMED at throttle 0.44 for ~2.5 s, because ceiling
  lights and furniture gave a "valid" lane now and then. It stopped on "stale frame" when the video link dropped
  (ConnectionReset; cause not checked). Now `safety.surface_stop_s` 0.4 in both
  pink profiles: latched FAULT when the colour in front of the car differs from the start surface (D-060). **Still press
  E-STOP before touching the car.**
**Runs on the new track (recordings/races/):**
- `20261223_172348_car` (defaults): 2.5 s. Road region leaked past the right edge line (pink margin
  = road colour, KI-50) → centre biased right → off the mat.
- `20261223_173131_car` (line walls + dash track, chain weight 0.85 / similar 1.8 / bend 30): 11.5 s,
  straight + first right turn OK; in a left bend (~6–7 s) the path jumped to a far part of the track,
  the car crossed out and drove on the outer pink margin, then off the mat.
- `20261223_174356_car` (run 3, command above): 60 s armed, **no valid lap**; the car was put back by hand
  during the run. Straight OK on the dashes. First right turn fails the same way twice (3.0-4.0 s,
  13.1-14.0 s): the path bends ~90 deg at the far dashes, steering goes to full right, and the car cuts
  over the INNER (right) line. It then follows the pink infield (same colour as the road), crosses the
  road sideways and leaves over the outer line (6.5-8 s).
- **Safety finding, run 3:** a lost path does not latch. The session stayed ARMED, and when the car was
  put back by hand it drove off by itself (throttle 0 -> 0.5 at ~10 s). Also ~2 s at full lock and
  throttle 0.5 with `valid`=0 (22.2-24.1 s). Conflicts with "no auto-resume". **Fixed (D-058):** latched FAULT after 0.5 s lost
  or 1.5 s without a valid lane; needs Acknowledge + Start.
- `20261223_180515_car` (run 4, pink_v2 + D-058 options, the other direction): 14.8 s, **no lap**. First bend is
  to the LEFT (weak side): full left from 2.56 s, still ran wide over the outer line onto the floor. Put back by
  hand while still ARMED; in a right bend (13.3 s) the steering flipped to full left and it left the mat; latched FAULT.
- **Safety finding, run 4:** the new latch did not fire on the floor (2.8-6.1 s): single valid frames restarted its
  timer. Fixed: the timer restarts only after 0.3 s of continuous valid lane (`seen_again_s`). Not triggered live since.
- `20261223_181004_car` (run 5, command above, clockwise): 60 s, **three full laps** + most of a fourth, stopped by
  the time limit. Same-view times 9.0 / 24.3 / 39.7 / 54.5 s = laps of ~15.3 / 15.4 / 14.8 s (image matching,
  not a lap timer). 22 of 1473 frames invalid, all in one sharp right bend; the dashes leave the view there.
**Found after run 2 (D-057, tested live in run 3):** the dash tracker missed most dashes because far
dashes merge into one long blob in the image (rejected as "too long"). `dash_split=1` re-thresholds
such blobs into dashes; with `dash_similar_len=0`, `dash_max_bend_deg=40` the chain is found in
230/340 recorded frames (was 113/340). **Next:** owner confirms whether
a run 5 lap counts; then repeatability (several starts). The other direction is still unsolved (left bend).
**Open decisions:** D-056 calibrated lens + pose (Proposed; needs a replay comparison before adoption).
**Helper scripts** (scratch, not in the repo): an arm/watch/disarm script and an MJPEG frame grabber;
re-create if needed (arm = POST /api/arm {"confirm": true}; status = GET /api/status; disarm = POST
/api/disarm; frames = GET /video.mjpg). Safety rules in CLAUDE.md still apply (no car movement
without the owner's go-ahead; "עצור" = POST /api/estop).

| Milestone | State | Date |
|---|---|---|
| M0 Research & planning | ✅ approved (owner started M1) | 2026-12-15 |
| M1 Hardware comms & latency | ✅ stand tests done by the owner 2026-12-17 (link, failsafe, latency, steering range, throttle threshold) | 2026-12-17 |
| M2 Recorded video processing | ✅ delivered — **awaiting owner review of the overlay videos** | 2026-12-16 |
| M3 Simulation | ✅ approved (owner started M4) | 2026-12-16 |
| M4 Classical driving | ✅ delivered — **awaiting owner approval** (sim target 95 % not met: 94 %) | 2026-12-16 |
| M5 Track Studio | ✅ delivered — **awaiting owner approval** (class mat traced; image import fails on the class photo, KI-26) | 2026-12-18 |
| M6 Perception AI | 🧊 frozen by owner (D-030); delivered, synthetic-only U-Net does not transfer to the real mat (KI-29); real-frame metric needs owner labels (KI-30) | 2026-12-18 |
| M7 Driving AI | 🧊 frozen by owner (D-030); delivered, learned controller faster but 92 % vs 94 % clean → not deployed (KI-32) | 2026-12-18 |
| M8 Web application | ✅ delivered — **awaiting owner approval**; Playwright smoke tests pass on desktop + phone (sim); not yet tried on a real phone or with the real car | 2026-12-18 |
| R1 Recovery | 🟥 opened 2026-12-22: one valid physical lap < 60 s (docs/RECOVERY_PLAN.md). P0-P7 delivered (P5/P6 opt-in, D-053) · AI + MPC frozen (D-047) · arc controller evaluated 2026-12-23: **not adopted** (D-054, Proposed) · lane memory (owner idea) evaluated: **not adopted**, opt-in (D-055) · lens + mount pose calibrated (D-056 Proposed: h 29.6 mm, pitch 5.5°, horizon 0.573 H; defaults unchanged; 0.65 factor is not present on the pink mat) | 2026-12-23 |
| M9–M10 | 🟨 M9 started 2026-12-21: real-scale fix (road 0.12-0.16 m measured, D-031), re-tune + benchmark v2 (Pure Pursuit 92 % clean, sim); owner drove the hairpin by hand (slow, full lock) → corner mode (D-032): class mat 2 clean laps ~25 s in sim (nominal car); success depends on the real steering lock → **measure the lock in degrees, then first slow autonomous run on the mat** | 2026-12-21 |

## R1 arc evaluation (2026-12-23, local session, evaluation only — D-054 Proposed)
No default changed, no physical run. Pure Pursuit = current pink_v2 settings.

| Check | Pure Pursuit | arc |
|---|---|---|
| Pink sim, `--live-config`, 10 seeds: valid laps | 0/10 | 0/10 |
| ... clean distance to 1st departure (median, lap 2.96 m) | 0.64 m (v 0.42) / 0.65 m (v 0.10) | 0.62 m / 0.70 m (+clearance x3) |
| Manual-lap replay: side agrees with the human (full-lock frames) | 45 % | 19 % |
| Manual-lap replay: latched LOST (re-armed for the diagnostic) | 0 | 37 |
| Run 7 U-turn (frames 166-208), needed full right | +1.00 (commit) | +0.20..+0.40 |
| Class mat sim, 4 seeds: valid laps | 3/4 (22.2-22.4 s) | 0/4 (1 lap with 2 departures) |
| Held-out 50 (no tuning, includes random style): clean races | 92 % | 62 % |
| Narrow (width 0.10) | not run | not run |
| Control time per frame on real frames, median / p95 / max | 0.4-0.8 / 1.1 / 8 ms | 3-5.5 / 6.8 / 13.7 ms |

- The benchmark ranking put arc first only through lane retention (96 vs 94 %); clean races and
  laps are much worse.
- Also measured: FSM opt-in (D-053) at 0.10 m/s, 10 seeds: no departure before ~0.70-0.78 m, then 1.
- Not tested: physical car; narrow scenario; arc gains are untuned defaults (one variant with
  clearance x3); run 9 wrong-side point (frame not identified) and run 10 stall (open-loop replay
  cannot show motion; arc's 0.5 crawl floor is a design choice, not a result).
- Open: the real blocker remains the road region inside the U-turns (D-053), for every controller.

## M8 summary (2026-12-18, local session)

M1–M7 were merged into `main` (PR #3, merge commit `6b143ce`) at the owner's request
before M8 was committed; M8 followed in merge commit `7b2301f` (2026-12-18).

Owner decision 2026-12-18 (D-030): AI work (M6/M7) is frozen; the next focus is M9,
physical laps on the mat with classical perception + PID/MPC.

### Delivered
- **One app, four pages with shared navigation:** Live (`/`), Dashboard (`/dashboard`),
  Tracks (`/studio`, M5) and Label (`/annotate`, M6), all from `scripts/live_server.py`.
- **Live page, Simple / Advanced view** (remembered per browser):
  - Simple (default, phone-first): video, large E-STOP, Start/Stop, Autonomous/Manual,
    big wheel / speed / laps / last lap tiles, the joystick in manual mode.
  - Advanced: controller (incl. `learned (experimental)` when started with `--learned`),
    perception (classical / hybrid / neural), sim restart / new track, full telemetry,
    30 s live chart of steering / throttle / confidence, link to the last race.
  - Errors show in the page instead of `alert()`; a lost WebSocket shows "disconnected".
- **Phone joystick with dead-man:** throttle only while a finger is on the pad;
  release, pointer cancel, page hidden or window blur → throttle 0 at once; the server
  also drops manual throttle after 0.3 s without messages and on WebSocket close. In
  manual mode on a phone the video, E-STOP, Start/Stop and the joystick fit one screen.
- **Per-race experiment directory** (`recordings/races/<stamp>_<plant>/`, FR-09/FR-24):
  written automatically for every ARMED period: `race.csv` (assignment format
  `time,frame,wheel,speed`, one row per frame), `telemetry.csv`, `meta.json` (plant,
  controller spec, perception, session config, camera, git revision, start/end, laps, end
  state, dropped frames), `original.mp4` + `overlay.mp4` (H.264 via PyAV so they play in the
  browser). Writer thread behind a bounded queue (120 frames); drops are counted, never
  silent. `--no-record` turns it off.
- **Dashboard:** Races (list, chart, files, video), Benchmarks (all `recordings/benchmark`
  runs with the ranking table, best in green), Models (model cards with their validation
  status), System (Python / torch / GPU, profile value statuses, controllers, tracks).
  Read-only; ids and file names are whitelisted.
- **Phone access on the LAN:** `--host 0.0.0.0` prints a session token; every
  state-changing request and the joystick need it (cookie set by opening `/?token=...`
  once). E-STOP never needs it (D-028). Localhost use is unchanged (no token).

### Checks
| Check | Result |
|---|---|
| Playwright smoke tests (`pytest -m e2e`, installed Chrome, headless) | **10/10 pass**: Start → E-STOP → Acknowledge on desktop (1280×800) and phone (390×844, touch); Space = E-STOP; Simple/Advanced toggle; phone joystick dead-man (held throttle 0.6 → 0 after release); E-STOP and joystick inside the phone screen; dashboard tabs + recorded race; navigation across all four pages; no console errors |
| Browser check (in-app browser, sim) | phone layout; 20 s manual race recorded: 400 frames, 0 dropped, overlay video plays in the browser |
| Unit / API tests | 265 passed (13 new web-app tests + 10 e2e) |

Not checked: a real phone on the LAN, and the Live page with the real car (needs the
owner; M9).

## M7 summary (2026-12-18, local session)

### Delivered
- `controllers/learned.py` — learned steering law (2x64 tanh MLP, numpy inference) inside
  the shared M4 pipeline: same inputs as PID/MPC (perceived path, confidence, own command
  history), same gates, latency compensation, speed planner and rate limits; outputs
  steering + speed factor 0.6-1.4 (D-027).
- `training/driving_env.py` — camera-less `PathEnv` (~600-900 decisions/s/core): path made
  from the track and corrupted like the detector output (quadratic fit, delivered late,
  bias/noise/range/dropouts), car/latency randomisation as in the benchmark, curriculum
  stages easy/full/hard. Training tracks: seeds ≥ 500 000, never the class mat.
- `training/driving.py` + `scripts/train_driving.py` — expert data (tuned MPC) → BC →
  DAgger (4 iterations) → PPO (60 iterations, easy→full→hard), parallel rollouts;
  model registry `models/driving/*.npz` + JSON model card (local).
- `benchmark.py --learned <npz>` — fair comparison on the rendered held-out suite with real
  perception in the loop (never tuned on it).

Bug found on the way: the first `PathEnv` handed the controllers the raw centreline
through hairpins (not a function of z); MPC then failed 14/20 episodes while it was fine in
the full simulator. The env now mimics the detector (monotone z, max centre step,
quadratic fit); afterwards all classical controllers behave as in the full simulator.

### Results (SIM ONLY, 2026-12-18)
| Check | Result |
|---|---|
| PathEnv "full" stage, 70 episodes (deterministic) | MPC expert 0 % off-road, 0.264 m/s; BC/DAgger 0 %, 0.263 m/s; **after PPO 0 %, 0.292 m/s** |
| Held-out benchmark, 50 rendered scenarios (seeds 10000-10049) | PID 94 % clean, 3.64 laps/60 s; MPC 94 %, 3.56; **learned 92 %, 3.92 laps/60 s, best lap 13.24 s, first lap 100 %**; 0 safety violations for all |
| Class mat, 20 randomised scenarios (unseen track) | MPC 75 % clean; **learned 60 %** (1.05 laps/60 s, best 29.7 s); PID 40 % |

Ranking policy (safety → lane retention → clean races → laps): **PID stays the default**
(class mat: MPC). The learned controller is faster but leaves the road more often, so it
is **not deployed**. Training wall time ~15 min (14 CPU workers).

## M6 summary (2026-12-18, local session)

### Delivered
- `datasets/synth.py` — endless synthetic road-segmentation data from the M3 renderer with
  pixel-exact labels (same lookup maps, `FpvRenderer.maps`), domain randomisation (tracks
  incl. Studio families and the scaled class mat, random / printed-mat colours, camera
  height/FOV/horizon/roll, exposure, noise, blur, JPEG, shadows, glare, verge clutter and
  road markings, room backdrops; optionally the upper 40 % of the class videos).
- `training/segmentation.py` + `scripts/train_segmentation.py` — U-Net (1.94 M params,
  plain PyTorch 2.14.1+cu130), Dice+BCE, AMP on the RTX 4070, model card JSON.
- `perception/neural.py` — `RoadSegmenter` (CUDA/CPU) and `NeuralLaneDetector`
  (`neural` / `hybrid`) reusing the M2 geometry and tracking (D-026); torch imported lazily.
- Annotation workflow: `datasets/real.py` (frame extraction, polygon annotations, masks,
  clip splits), `/annotate` page (`scripts/real_frames.py annotate`, port 8002; polygon
  add/subtract, undo, model proposal, draft/done), `real_frames.py eval` (IoU image + BEV,
  centreline error) and `proxy` (label-free). 59 real frames extracted (1/s, both videos).
- `sim_run.py --perception classical|neural|hybrid`.

Bugs found on the way: (1) every DataLoader batch was one scene → skewed BatchNorm, val
IoU erratic 0.60-0.82 (model discarded); fixed with a shuffle buffer. (2) Out of memory
with a float buffer and 12 workers (fixed: uint8 buffer).

### Results (2026-12-18)
| Check | Result |
|---|---|
| Synthetic validation (512 frames, disjoint seed) | IoU **0.974** (final model, with mat clutter) |
| Inference | ~12 ms per frame incl. resize on the RTX 4070 (classical 4.4 ms) |
| Real videos, label-free proxy (712 + 736 frames) | valid estimates: classical 89 % / 89 %, **neural 70 % / 72 %**, hybrid 90 % / 92 %; jumps > 3 cm at 20 cm: 77/71, 130/149, 74/78 |
| Real frames, visual check (12 frames) | network marks much of the printed verge as road and parts of the dark asphalt as not road → **sim-to-real gap** (KI-29) |
| Closed loop, sim, 10 random-colour tracks, PID, latency 0.15 | classical 10/10, neural 10/10, hybrid 10/10 clean (test does not separate them) |
| Real held-out IoU / centreline error (exit criterion) | **not measured** — no owner labels yet (KI-30) |

Conclusion: the pipeline (data, training, detector, annotation, evaluation) works, but a
network trained on synthetic data only is worse than the classical detector on the real
mat; the classical detector stays the default. Next: owner annotates ~40 frames of one
clip (`/annotate`), fine-tune on that clip, evaluate on the other clip.

### Tests
`tests/test_perception_ai.py` (25) and `tests/test_driving_ai.py` (13). Full suite: **242 passed**.

## M5 summary (2026-12-18, local session)

### Delivered
- `track_studio/spec.py` — `TrackSpec`: closed centripetal Catmull-Rom through control
  points, width, style, provenance; JSON schema v2 (superset of the sim's v1 file, so
  `Track.load` reads it); reverse / set start / recentre (D-022).
- `track_studio/feasibility.py` — checks from `VehicleParams` (no hard-coded limits):
  per-side turn radius, road overlap, neighbour clearance, width, mat size, length,
  curvature rate vs servo slew, start straight; each with value, limit and location.
- `track_studio/generator.py` — families `fourier`, `blob`, `fillet` (straights + arcs),
  difficulty 0–1, direction, random colours; rejection until feasible for a given car.
- `track_studio/image_import.py` — top-down image → spec (colour-agnostic constant-width
  ring, line merging, scale from m/px or road width) (D-023).
- Web: `/studio` editor (drag / add / delete points, undo, zoom/pan, generate, import,
  what-if car limits, feasibility list with locations, FPV preview from the sim renderer,
  save / open / delete / download). Standalone `scripts/track_studio.py` (port 8001) and
  inside the Live server. `--track-file` for `sim_run.py`, `live_server.py`, `benchmark.py`.
- **Class mat** (owner request): traced from the top-down photo in the assignment PDF →
  `tracks/class_mat.json` (`scripts/make_class_mat_track.py`, D-024). Automatic import
  fails on that photo (road = mat-border colour, KI-26), so it was traced by hand as
  straights + arcs and checked by overlay. Scale PROVISIONAL (road 0.27 m = 48 px).

### Results (SIM ONLY, measured 2026-12-18)
| Check | Result |
|---|---|
| Image import on rendered mats (5 colour schemes, 4 mm/px) | centreline mean error ≤ 3.4 mm, max ≤ 9.6 mm; width within ±13 % |
| Generator (3 families × 3 difficulties) | all feasible, deterministic; fillet/fourier ≤ 20 attempts, blob mean ~7 |
| Class mat geometry | length 8.90 m; tightest turns R ≈ 0.10 m (left) / 0.126 m (right); parallel roads 0.29 m apart |
| Class mat, nominal sim car, latency 0.15 s | PID 2 clean laps 26.9 / 26.8 s; MPC 28.3 / 27.9 s; Pure Pursuit departs in lap 1 |
| Class mat, 20 randomised scenarios (car ±, latency 0.08–0.30 s, colours, start) | MPC 75 % clean (best lap ~31.8 s), PID 40 %, PP 0 %; 0 safety violations |

The class mat is much harder than the procedural suite (tight U-turns, neighbouring
roads). Part of the randomised failures are geometric: a car with 20° steering has
R_min 0.114 m > the mat's 0.10 m turns. Controllers were tuned on procedural tracks only;
tuning for the class mat is M9 work. Real steering angles and the real road width decide
feasibility (KI-27).

### Tests
`tests/test_track_studio.py` (41): spline, save/load round-trip, v1 compatibility,
invalid specs, reverse/start, per-side radius with an 8° left lock, overlap, width, mat
size, generators (all families/difficulties, deterministic, direction, car limits,
failure), image import (rendered mats, drawing, seed pixel, scale sources, rejection),
class-mat file, web API (generate/build/save/overwrite/list/load/delete, bad input, path
names, size limits, import, FPV), Studio inside the Live app. Full suite: **204 passed**.
Browser check (Track Studio): class mat opens, generate, drag a point (length 4.27 → 4.54 m),
Ctrl+Z restores, feasibility list and FPV preview render; no console errors after the fix
below.

Bug found and fixed in the browser check: feasibility values were numpy scalars →
FastAPI returned 500. `Check` now stores plain Python types (covered by
`test_report_is_json_safe` and the API tests).

## M1 physical stand tests (run by the owner, offline, 2026-12-17)

Logs: `recordings/stand_tests/20261217_*.json`, `recordings/latency/*_20261217_*.json` (local).

| Test | Result | Status |
|---|---|---|
| `diff` | A instructor baseline ✔, B without RTSP ✔, D 50 Hz ✔ → a continuous stream works, RTSP not needed for control, route source 172.16.11.2. C (5 drive packets = 0.25 s, then stop): answered ✘ but the owner says a brief twitch may have been missed → **inconclusive** | A/B/D VERIFIED-USER; C UNKNOWN |
| `failsafe` | wheels stopped ≈ 1.1 s after transmission stopped (single trial, by eye) | VERIFIED-USER |
| video FPS (PyAV) | 25.0 FPS, interval σ 15.6 ms, max 82 ms, open 3.3 s | VERIFIED |
| glass-to-glass (PyAV), 3 runs | median ≈ 146 ms, p95 ≈ 177 ms (69 plausible samples; per-run medians 147.5 / 144.5 / 148.4) — far below the ~1 s seen with the instructor code (KI-2). Second-session artefacts of ~3.3 s traced to auto-exposure + matcher bug, fixed (KI-25) | VERIFIED |
| `steer-sweep` (re-run, structured prompts) | wheels react between raw ≈ 60 and ≈ 204, saturated at ≤ 56 and ≥ 208; 64–96 "straight-ish", 112+ "right"; the step 128 → 136 did not move (owner confirmed — coarse/flat servo step, so the raw→angle curve is not strictly monotone per 8 counts) → left travel ≈ 40 counts vs right ≈ 104 (H-STEER-1 consistent). First run (accidental "v") discarded | VERIFIED-USER (±8 counts; centre and angles still PROVISIONAL) |
| `throttle-steps` (re-run) | 129 still, **130 spins** (wheels unloaded) | VERIFIED-USER |

`stand_test.py` prompts are now structured (steer: moved y/n + l/s/r; throttle: spinning
y/n); answers are validated and stored as fields in the JSON log (compact `yl` accepted).

Calibration profile updated: steering end points 64 / 200 (was the instructor clamp
64 / 192), centre 100 unchanged (PROVISIONAL); stand throttle threshold 130 recorded. With
the current throttle map (0 → 128, 1 → 138) normalized throttle < 0.2 does not move the
wheels; the controllers' nominal dead-zone (0.08) stays an ASSUMPTION until a floor test
measures the loaded threshold (KI-22).

Consequences: controller/live default latency estimate changed 0.10 → 0.15 s (measured);
0.15 s lies inside the benchmark range (0.08–0.30 s). With a 1.1 s firmware failsafe a
Wi-Fi drop lets the car coast ~0.3 m at 0.3 m/s → first physical laps stay slow.

## M4 summary (2026-12-16, local session)

### Delivered
- `controllers/base.py` — shared pipeline (D-019): confidence gate + 0.35 s blind hold,
  latency compensation by dead-reckoning the controller's own commands, speed planner
  (curvature, braking, confidence, latency cap), command mapping, rate limits.
- `controllers/classical.py` — Pure Pursuit (speed-scheduled lookahead), PID (preview
  error + heading + curvature feed-forward), linear MPC on path-error dynamics (QP in
  closed form, steering-rate penalty). Tuned configs in `configs/controllers/`.
- `benchmark/` + `scripts/benchmark.py` — randomized tuning / held-out suites (disjoint
  seeds), lexicographic ranking, random-search tuner, parallel evaluation (D-020).
- `live/` + `web/` + `scripts/live_server.py` — minimal **Live page** (FastAPI, MJPEG,
  WebSocket): video + overlay, E-STOP (button / Space), Start/Stop, Acknowledge,
  autonomous/manual, controller select, joystick (pad or W/A/S/D, 0.3 s release),
  telemetry. Sim plant or real car plant (video thread + M1 heartbeat). Real car needs
  `--car --i-confirm-safe-environment`, typing `CAR`, and a page confirmation; starts
  DISARMED (D-021). Checked in the browser (sim): start → drive → Space E-STOP latched →
  Acknowledge → DISARMED; no console errors.
- Web deps installed in `.venv` (fastapi 0.168.1, uvicorn 0.58.0, websockets 17.4,
  httpx 0.29.0); `pyproject` extra `web`.

### Results (sim only, measured; details `docs/BENCHMARK_V1.md`)
| rank | controller | safety viol. | lane retention | clean races | first-lap success | valid laps / 60 s | mean best lap (s) | deadline miss |
|---|---|---|---|---|---|---|---|---|
| 1 | pid | 0 | 94.0 % | 94.0 % | 98.0 % | 3.64 | 13.84 | 0.03 % |
| 2 | mpc | 0 | 94.0 % | 94.0 % | 98.0 % | 3.56 | 14.45 | 0.03 % |
| 3 | pure_pursuit | 0 | 86.0 % | 86.0 % | 96.0 % | 3.74 | 14.12 | 0.03 % |

**Exit criterion (≥ 95 % clean races, best controller): not met — 94.0 % (PID).**
All PID/MPC failures are random-colour mats where perception confidence drops (KI-18).
Early physical low-speed baseline: not run (laptop not on the car Wi-Fi; M1 stand tests
come first).

### Tests
`python -m pytest -q` → **162 passed** (35 new: controller signs/curves/speed/latency
cap/dead reckoning/compensation/hold-lost/NaN/rate limits; suite determinism and
disjointness; ranking policy; short race; live session on the sim (drive, E-stop latch,
manual timeout, controller switch); car plant end-to-end on the mock car over UDP
(DISARMED = stop, manual throttle clamped to 0.3, E-stop → stop); web API + WebSocket;
real-car arm needs confirmation).

## M3 summary (2026-12-16, local session)

### Delivered (`src/racelab/simulation/`)
- `track.py` — centreline track model (arc length, curvature, projection, save/load),
  Fourier procedural generator with min-radius / self-clearance rejection, oval, random
  mat styles (`TrackStyle.random`, NFR-08).
- `vehicle.py` — kinematic bicycle at the rear axle; servo lag + rate limit, throttle
  dead-zone, speed lag, understeer, actuator latency, left/right steering full-scale as
  separate parameters (no hard-coded limits). Each parameter carries a status.
- `render.py` — track rasterised once to a 2 mm/px texture (road grain, edge lines,
  dashed centre, kerbs on tight bends, grass); FPV frames by per-pixel ground rays from the
  **same `CameraModel` as perception** + `cv2.remap`; camera artefacts (pitch jitter,
  motion blur, defocus, exposure/white balance, vignetting, noise, JPEG blocking).
- `lap_counter.py` — progress-unwrapping lap counter; flags shortcut, wrong way, departure
  (any footprint corner outside the road).
- `env.py` — `SimEnv`: 2 ms physics, 20 FPS camera, video latency (frames delivered only
  after capture + latency), actuator latency, optional frame drops.
- `privileged.py` — ground truth; only evaluators import it (enforced by an AST test).
- `runner.py` — closed loop: rendered frame → M2 classical detector → Pure Pursuit →
  safety supervisor → sim; episode metrics; optional MP4 (FPV overlay + top-down map).
- Scripts: `scripts/sim_run.py` (headless batches, `--bench`), `scripts/sim_drive.py`
  (interactive window: manual W/A/S/D, P = autopilot, N new track, C random colours).

### Results (measured 2026-12-16 on the laptop; SIM ONLY — says nothing about the real car)
Closed loop = M2 perception + Pure Pursuit, 2 laps per track, seeds 0–9, 640×360:

| Scenario | Clean 2-lap runs | Lap time | mean abs lateral |
|---|---|---|---|
| default style, video latency 0.1 s, max throttle 0.5 | **10/10** | 11.1–12.3 s | 3.5–10 mm (seed 8: 27 mm) |
| random colours, latency 0.1 s, throttle 0.5 | 6/10 (0 departures; 4 too slow — low-confidence stops) | 13.6–32 s | 4–12 mm (seed 8: 52 mm) |
| default style, latency **0.2 s**, throttle 0.5 | **0/10** (8 departures) | — | — |
| default style, latency 0.2 s, throttle **0.3** | **10/10** | 21.1–23.4 s | 3.7–56 mm |

→ Video latency sets the safe speed; the M1 g2g measurement is now the key number (KI-17).
All sim lap times are well under 60 s, but they are simulated with ASSUMPTION parameters.

Benchmark (`python scripts/sim_run.py --bench`, OpenCV 4 threads):

| What | Measured |
|---|---|
| physics only (2 ms steps) | ~408 000 steps/s |
| env without camera (50 ms steps incl. lap counter) | ~1 480 steps/s (≈74× real time) |
| render 320×180 clean / with artefacts | ~1 190 / ~350 FPS |
| render 640×360 clean / with artefacts | ~190 / ~80 FPS |
| closed loop 640×360 incl. perception | ~40–50 FPS (≈2× real time) |

"1000+ FPS headless": met for physics, for the camera-less env and for 320×180 clean
rendering; not met at 640×360 with artefacts (cost: noise/JPEG, ~10 ms) or for the closed
loop, which is bound by perception (~8 ms/frame at 640 px). Using all OpenCV threads (32)
was *slower* than 4 on small images (measured), so `SimConfig.cv_threads = 4`.

Realism: a sim frame next to video-1 frame 60 (same camera model, horizon row 0.555·H)
shows matching horizon, dash size, road width and perspective; the real frame has more
blur, glare and a busy background (people, furniture) that the sim backdrop lacks
(KI-19). Image not committed (people in frame).

### Tests
`python -m pytest -q` → **127 passed** (29 new: track geometry/generator/save-load,
vehicle radius/latency/dead-zone/NaN, lap counter incl. shortcut/wrong way/departure,
renderer horizon, sim frame perceived at the right offset, latency semantics, closed-loop
oval lap without departure, no-privileged-import rule, deterministic artefacts).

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

## Working constraints (2026-12-21, from the cloud session)
- ~~No internet while the laptop is on the car Wi-Fi~~ — resolved 2026-12-23 (KI-39): the laptop has
  internet (cable) while on the car Wi-Fi, so hardware sessions can run with Claude live. Still: no
  car movement without the owner's approval; pause OneDrive during recordings/races; re-check g2g
  latency once with internet connected.
- Latency follow-up items and the Windows pre-run checklist: ARCHITECTURE §5, PROJECT_PLAN M1.
- Lane detection on a horizon ROI downscaled to ~320 px: D-033 (accepted, not implemented).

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

- Owner: review M2 overlays; measure road width; run the M1 stand tests at the car
  (the g2g latency result decides the safe speed, see M3 results).
- Recommended next (PROJECT_PLAN "thin vertical slice", needs approval): after the M1
  stand tests, a supervised low-speed physical lap with the Live page (PID, max throttle
  0.3) before M5–M7.
- Otherwise next milestone on approval: **M5 Track Studio**. Perception robustness on
  unusual mat colours (KI-18) is the main gap and belongs to M6.
