# Extension: Draw-and-Drive (overhead camera + car camera)

Status: **plan approved by the owner (2026-12-27); stages E1 (accepted) and E3 implemented, simulator only; E3 awaits owner review.**
The real overhead camera (E2) and real driving (E4 onwards) are still design, not implemented or measured. The staged plan is in `PROJECT_PLAN.md` ("Extension: Draw-and-Drive");
the decisions are D-066 to D-068 in `DECISIONS.md`.

Number status, as in `HARDWARE_FACTS.md`: **[V]** VERIFIED, **[P]** PROVISIONAL, **[A]** ASSUMPTION,
**[U]** UNKNOWN. Limits and targets that we choose ourselves are [A] until a test confirms them.
Values computed from other values carry the weakest status of their inputs.

## 1. Goals

The web app shows a live overhead video of the floor. On top of it the owner can:

1. Draw a path, or click a target point, also while the car drives.
2. See at once whether the car can follow it: green (feasible), yellow (no margin), red (infeasible), with
   the reason and the place. A "Fix it" button turns it into a nearby path the car can drive.
3. Preview the predicted drive and its estimated time on the video.
4. Press Go. The car follows the path using its position and heading from the overhead camera. The car's
   own camera (FPV) is only a short-range safety layer.
5. Later (bonus): plan around obstacles seen from above.

Out of scope: reverse driving, several cars, moving obstacles, driving without the overhead camera.

## 2. What Stage 0 found

Six points where the existing code or the original proposal needs a change:

| # | Finding | Consequence |
|---|---|---|
| 1 | `track_studio/feasibility.py` computes the minimum radius from the geometric lock only and ignores understeer. With the measured model (`xk6401_measured()`, lock 18 deg left / 38 deg right, K = 30 [P]) it gets 0.128 m left; the car did 0.187 m at 0.119 m/s [P]. Even with its 1.3 margin (0.166 m) it accepts left turns the car cannot make. | Reuse its report format, not its radius. The radius must depend on speed (section 5.1). |
| 2 | The simulated car steers faster than the real one: `steer_tau` 0.04 s [A] in the simulator, about 0.20 s fitted from drives [P] (D-061, D-065). The profiles do not set it. | The preview uses its own profile with the measured lag. Otherwise S-bends look easier than they are. |
| 3 | "Clearance = half the car width + margin" is too small in turns: at R = 0.10 m the front outer corner swings about 29 mm [P] outside the path, and half the width is only 15.8 mm [V]. | Check the swept body, not a fixed half width (section 5.3). |
| 4 | Four clicked corners always fit a homography exactly, so they cannot show an error. | The calibration wizard needs at least one extra check point. |
| 5 | A marker on the roof is above the floor. At a camera height of 1.2 m and a roof height of 35 mm [A] it appears up to 18 mm too far out at 0.6 m from the point below the camera. | Correct for the marker height (section 4.2). |
| 6 | Windows "connected camera" (Phone Link) needs the phone and the PC on Wi-Fi, according to Microsoft's support page. The laptop's Wi-Fi belongs to the car. | Not suitable. Use a USB webcam, or an Android phone in a true USB mode (section 9). |

## 3. Architecture

```
 USB overhead camera                 RTSP car camera (FPV)              Browser: Draw & Drive page
        |                                    |                     video + canvas, drawing, Go, STOP
 +------v--------+                   +-------v-------+                  |  strokes / target   ^
 | UsbSource     |                   | PyAvSource    |                  v                     | status, pose,
 | thread        |                   | thread (as is)|          +---------------+             | plan, preview
 +------+--------+                   +-------+-------+          | Plan worker   |             | (WebSocket)
        | latest frame                       | latest frame     | 1 thread,     |-------------+
 +------v--------+                   +-------v-------+          | latest request|
 | Marker tracker|                   | FPV safety    |          | check, fix,   |
 | + floor map   |                   | check (stop   |          | simulate      |
 +------+--------+                   | only)         |          +-------+-------+
        | PoseMeasurement            +-------+-------+                  | accepted PathPlan
        |                                    | clear / blocked          | (versioned, atomic swap)
 +------v------------------------------------v--------------------------v-------+
 | DrawSession control thread                                                    |
 |   pose predictor (command history) -> path follower -> stop rules             |
 +--------------------------------------+----------------------------------------+
                                        | requested command
                              +---------v---------+
                              | SafetySupervisor  |  unchanged: DISARMED / ARMED / ESTOP / FAULT
                              +---------+---------+
                                        | approved command (latest-value slot)
                              +---------v---------+
                              | HeartbeatSender   |  unchanged: own thread, stale command -> stop
                              +---------+---------+
                                        | UDP 16 bytes -> car
```

Rules that shape it:

- **One commander.** The server starts with either the lane-following `LiveSession` or the new
  `DrawSession`, never both. Both use the same supervisor and heartbeat classes and the same
  Start / Stop / E-STOP / Acknowledge endpoints. The new page lives in the same web app.
- **Freshest data only.** Every hand-over on the live path is a `LatestValue` slot. The recorder keeps its
  bounded queue. The plan worker holds one pending request; a newer drawing replaces an older one.
- **Planning never blocks driving.** The control thread only reads the last accepted plan.
- **The FPV layer can only stop the car.** It never steers. The lane detector does not run in this mode, which
  frees the 15-40 ms per frame it took on real drives (KI-45).
- **Overlay in the browser.** The server sends the plain camera image (about 960 px, at most 15 FPS [A]) and the
  geometry as numbers. This avoids the cost of drawing and re-encoding seen in KI-45.
- **No ground truth.** The new packages are added to `tests/test_no_privileged_access.py`. The preview may use
  the vehicle model, never the state of the simulated plant.

### Frames and units

- Floor frame: metres, origin at board corner 1, x along the long edge, y to the left of x, yaw
  counter-clockwise. Curvature is positive to the left, as in `simulation/track.py`.
- The planned path is the path of the **rear axle centre**, as in the vehicle model. The marker pose is moved
  there by a fixed offset measured once with a ruler [U].
- Steering commands stay normalized, positive to the right (D-003).

## 4. Seeing the car from above

### 4.1 Floor calibration

1. The owner clicks the 4 corners of a rectangle with a **measured** size (the drive area, section 9). The tool refines each click on the edges.
2. The owner clicks at least one more known point (for example a mark at the middle). The wizard shows the error there
   and refuses above 10 mm [A].
3. The homography H (pixel to floor) is saved with the date, camera, resolution and the residuals.
4. If the check point error comes from lens distortion, a checkerboard calibration is added first
   (`scripts/calibrate_intrinsics.py` is the starting point; it fits a fisheye lens, a webcam needs the normal model).

**Did the camera move?** Four small printed markers near the board corners are recognised by the same detector as
the car. If a marker moves by more than 5 mm [A] while the car is stopped, the page asks for a new calibration.
During a drive this is a latched stop.

**Size of the pink board (only if it is used):** the owner states 100 x 70 cm. The photo estimate in HARDWARE_FACTS 5.2 is about
95 x 67 cm [P] (scale from the car length), 5 % less. Every radius scales with this number, so it needs a tape measure.

### 4.2 Car pose

**Proposed: one printed roof card that carries both options**, about 32 x 62 mm: an ArUco marker (24 mm) in
the middle and two coloured dots at the front and back. E2 records both at once and the better one becomes the default.

- ArUco first, because it does not depend on colour (the mats are pink and white), cannot be confused with a hand or
  a shoe, gives the direction directly, and also serves the board corners. The installed OpenCV 5.1.0 includes the detector [V].
- The two dots are the fallback: they survive more motion blur.
- Expected heading noise is similar: about 0.34 deg for the marker and 0.36 deg for dots 45 mm apart, with
  0.2 mm noise per point [A]. Systematic errors (lens, height, card placement) will probably dominate.
- "Blob + direction of motion" is **not** used for driving. It has no heading while the car stands, which is when Go is pressed.

Correction for the marker height h_m with the camera at height H_c above floor point n:

    p_floor = n + (p_seen - n) * (1 - h_m / H_c)

Both dots, or all marker corners, are at the same height, so heading is not affected.

### 4.3 Accuracy and rate targets

| Quantity | Target | Status |
|---|---|---|
| Position error on the board, car still | median <= 5 mm, max <= 10 mm | [A], measured in E2 |
| Heading error | median <= 2 deg, 95 % <= 4 deg | [A], measured in E2 |
| Pose rate | >= 25 Hz | [A], measured in E2 |
| Car found, moved by hand at up to 0.3 m/s | >= 99 % of frames | [A], measured in E2 |

## 5. Feasibility rules

Symbols: L = 0.0416 m wheelbase [V]; w = 0.0316 m width [V]; a = 0.0536 m from rear axle to front bumper (uses the
rear overhang 0.012 m [A]); delta_side = geometric lock, 18 deg left / 38 deg right [P]; K = 30 s2/m2 understeer [P];
tau_s = 0.20 s steering lag [P]; kappa = path curvature.

Note on car length: the request says about 66.5 mm; the register has 65.6 mm (owner's measurement). The design
uses 65.6 mm until re-measured. The difference does not change any verdict here.

### 5.1 Minimum radius, per side and speed

    delta_eff(v) = delta_side / (1 + K v^2)          R_min(side, v) = L / tan(delta_eff(v))

| Speed | R_min left | R_min right | Left x 1.2 | Right x 1.2 |
|---|---|---|---|---|
| 0.10 m/s | 0.169 m | 0.074 m | 0.203 m | 0.089 m |
| 0.12 m/s | 0.187 m | 0.083 m | **0.224 m** | **0.100 m** |
| 0.15 m/s | 0.219 m | 0.100 m | 0.263 m | 0.119 m |
| 0.20 m/s | 0.289 m | 0.134 m | 0.347 m | 0.161 m |

All values [P]: the lock and K were fitted from one speed per side and cannot be separated yet. Measured left radii
range from 0.164 to 0.196 m (raw 48 and raw 64, D-061). The values agree with the owner's rounded 20 cm left and
8 cm right.

The slowest planned speed is **v_min = 0.12 m/s** [P]. At 0.10 m/s the simulated car stalled at full lock (D-061).

| Verdict | Rule at v_min |
|---|---|
| Green | R >= 1.2 x R_min |
| Yellow | R_min <= R < 1.2 x R_min |
| Red | R < R_min |

Message example: "Left turn radius 12 cm, the car needs at least 19 cm (22 cm for green)."

### 5.2 Steering cannot jump

The wheels follow with a first-order lag, so the command needed to stay on the path is

    kappa_cmd(s) = kappa(s) + tau_s * v * d(kappa)/ds
    feasible when  -1/R_min(right, v) <= kappa_cmd(s) <= 1/R_min(left, v)

This covers the curvature rate and lock-to-lock changes in one rule. A pure delay does not limit the path because the path is
known in advance and the follower can act early. Examples at 0.12 m/s [P]:

- From straight into a right turn of 0.10 m: 0.35 s, about 4 cm of road.
- From a right turn of 0.10 m into a left turn of 0.224 m: 0.57 s, about 7 cm of road.

### 5.3 Room for the body

Outer front corner beyond the path in a turn of radius R:

    d_out = sqrt((R + w/2)^2 + a^2) - R

This gives 29 mm at R = 0.10 m and 22 mm at R = 0.224 m, against 15.8 mm on a straight. The checker moves the full body
rectangle along the path. All of it must stay inside the board polygon (and later outside obstacles) with a margin of 20 mm [A]:
5 mm pose + 5 mm calibration + 10 mm following. Between 0 and 20 mm of room is yellow; outside is red.

### 5.4 Start, end and length

- **Start:** the path must begin at the car. Up to 15 mm and 10 deg [A] of difference is accepted. Otherwise the tool adds a
  drivable connection from the car's real pose and shows it as part of the plan. If none fits: red, "turn the car by hand".
- **End:** enough length to stop, and the car stops inside the board.
- **Length:** at least 0.10 m [A]. Crossing its own path is allowed; the follower searches only near its current progress.

### 5.5 Speed plan and time

    v_curve(kappa) = sqrt( max(0, delta_side / (1.2 * atan(L |kappa|)) - 1) / K )
    v(s) = min(v_cap, v_curve(kappa(s))),  then limited by braking and acceleration along the path

`v_cap` starts at 0.12 m/s and later 0.15 m/s [A]. Braking uses 0.09 m/s2 [P], the strongest slowing seen so far.
The time is the sum of ds / v plus the start delay, shown as a range from the runs in 5.6. In yellow parts the factor 1.2 becomes 1.0
and the speed is v_min.

### 5.6 Final judge: simulated drive

The path is driven by the real follower code on the vehicle model with the measured lag, overhead latency and pose noise: one nominal run and
8 varied runs [A] (left lock, understeer, speed +-20 %, latency, start pose).

- Nominal run leaves the board or misses the path by more than 30 mm [A]: red.
- Any varied run does so: yellow. All pass: the geometric verdict stands.

The simulation can only make a verdict stricter. It is necessary, not sufficient: on the U track the simulator did not reproduce the
real failures (D-059). E4 therefore measures the turning model again and compares real drives with their previews.

### 5.7 Fix it

1. Resample and smooth the drawing, keeping its start and end.
2. Limit curvature per side (5.1) and its change (5.2), and move points as little as possible.
3. Check again. If it is still red, keep the main points of the drawing and join them with shortest forward-only paths
   (Dubins paths, extended here to a different radius per side).
4. Show the result next to the drawing with the largest distance between them. The owner accepts or rejects it.

The result is a nearby feasible path, not proven to be the closest one. If nothing passes, the tool says so and why.

**Click a target:** the same connection method, trying many final directions and choosing the shortest time. Tight manoeuvres become right
turns on their own, because the right radius is less than half the left one.

### 5.8 As built in E1 (2026-12-27)

Where the code differs from the text above, the code is right:

- **Drawings are lightly smoothed first** (15 mm [A]) to remove hand jitter. Without it every hand-drawn line would be red.
- **The line under the pen** (`static/ink.js`) is smoothed in the browser first (20 mm [A], up to 30 mm on a phone) and that smoothed line is what gets checked. It always reaches the pen.
  The last 5 cm stay uncoloured because their shape still changes; the connection from the car appears after the pen is lifted.
- **Joining the car to a drawing** may skip up to 45 cm of its beginning, because people start at the car's nose and the car cannot move sideways.
- **"Fix it" traces the drawing with a virtual car** that has 1.2 x wider turns and the real steering lag, with several look-ahead distances, and keeps the closest result.
  Before offering it, the simulated car must manage it. Joining main points of the drawing (step 3 in 5.7) was not needed.
  A result further than 15 cm [A] from the drawing is not offered.
- **The follower** uses the linear form of Pure Pursuit on the path error plus feed-forward. It and the pose predictor were planned for E3; the simulated drive needs them now.
- **Connections** may drive straight for up to 50 cm first, which makes targets beside the car reachable.
- The drive area is a rectangle, 0.4 to 5 m per side. Planning is refused while a real car is armed on the same server.

## 6. Following the path

- **New small follower** (`controllers/path_follower.py`): Pure Pursuit on the predicted global pose, plus curvature feed-forward, using
  `NominalModel.steering_for()` (already asymmetric, with understeer). The existing `PathController` is not reused as a whole. Most of its 1,411 lines
  handle lost lines and blind turns, which do not exist with a global pose.
- The idea is already shown in the simulator by the oracle driver (perfect pose, D-051). That module stays evaluation-only; the live
  code gets its own implementation.
- **Speed from the pose:** the overhead camera gives the real speed, so throttle is corrected in closed loop. This addresses battery-dependent speed (KI-49).
- **Prediction:** the measured pose is moved forward by the overhead latency plus the actuator delay, using the approved commands sent since then.
- **Finish:** slow down along the plan, throttle 0 at the end, then DISARMED.

### 6.1 As built in E3 (2026-12-27, simulator only)

- **Code:** `overhead/` (markers, floor calibration, tracker, pose filter), `simulation/overhead.py` (synthetic floor and cameras), `perception/fpv_guard.py`, `live/draw_plants.py`, `live/draw_session.py`, `web/drive.py`.
- **Speed estimate:** the measured speed is a mean over 0.24 s of late pictures, so at the start the follower thought the car was still standing and turned too late (31.6 mm error in development runs).
  The predictor now adds the speed change that the sent commands should have caused (14.3 mm on the same runs).
- **Page video:** the server flattens the picture to a straight top view (instead of the plain picture in section 3), so 1 cm is the same everywhere. Overlays are still drawn in the browser.
  The car's roof marker is 35 mm above the floor and therefore appears up to about 2 cm further out than the car really is; the page accounts for it.
- **Calibration** in the simulator uses the four corner markers (16 points). The click wizard and the check point of 4.1 are part of E2.
- **Go** checks the path again from the measured position, including the nine simulated drives. Green and yellow may drive, red is refused.
- **Stop rules added to section 8:** none of the corner markers visible for 12 checks; the page is closed or silent for 2.5 s; the drive takes 2.5 x longer than planned + 4 s;
  a repeated picture counts as no picture. "Will leave the area" fires 10 mm before the edge (plans keep 20 mm).
- **Limits found:** a hard sideways push (6 cm/s) near the edge can still end about 3 mm outside; at 4.5 cm/s the car stays inside. One raw throttle step is about 0.06 m/s in the model, half of the driving speed, so real speed control will be coarse (E4).
  At 1.43 m height the corner markers have only a few cm of spare picture; 1.5 m is safer for the 1.5 x 0.8 m area.

### Live edits (E5)

Only the part ahead of the splice point may change:

    s_splice = s_now + v * (t_plan + t_latency) + d_stop

With t_plan 0.5 s [A], t_latency 0.3 s [A] and d_stop 0.05 m [A] this is about 15 cm ahead at 0.12 m/s. The new part must join with matching position,
heading and curvature. An edit names the plan version it was drawn on; edits on an old version are refused. A red edit is refused and the
car keeps the old path. "Cancel path" stops the car.

## 7. Data flow and timing budget

All timestamps use the existing monotonic clock (`core.clock.now()`). Frames are stamped on arrival; capture time = arrival - measured camera latency.

| Step | Budget | Status |
|---|---|---|
| Overhead camera: exposure to frame in memory | 60-170 ms | [U]; range [A]. Published figures for other webcams are around 100 ms and above |
| Marker detection near the last position, pose | <= 10 ms | [A] |
| Prediction, follower, stop rules, supervisor | <= 3 ms | [A] |
| Heartbeat send (sends on a new command) | <= 15 ms | [P], minimum gap in the code |
| Wi-Fi, car firmware, start of steering motion | 100-150 ms | [P] (D-061, D-065) |
| **Total delay before the car reacts** | **about 190-350 ms** | [A] |
| Steering lag after that | time constant 200 ms | [P] |

At 0.12 m/s the car moves 2-4 cm during the total delay. Prediction removes most of it: a 20 % speed error [A] leaves under 1 cm.

Drawing feedback, not on the live path: quick geometric check <= 100 ms, simulated check <= 500 ms after the stroke ends [A].

FPV: 25 FPS and about 146 ms glass-to-glass, both [V].

## 8. Safety

Kept as is: latched supervisor states, Start with confirmation, E-STOP button and Space, heartbeat in its own thread, stop on stale commands (0.25 s in
the heartbeat), no auto-resume. New conditions, all latched FAULT with Acknowledge + Start needed:

| Condition | Limit | Status |
|---|---|---|
| Overhead pose missing | > 300 ms (prediction bridges shorter gaps) | [A] |
| Pose jumps further than the car can move | 3 frames | [A] |
| Body will leave the board, including stopping distance | at once | margin [A] |
| Too far from the path | > 40 mm for 0.3 s | [A] |
| Car does not move although throttle is on (stuck, held) | 1.0 s | [A] |
| Overhead camera moved | marker shift > 5 mm | [A] |
| FPV: something in front | 3 frames | [A] |
| FPV video missing | > 0.5 s (existing limit) | [A] |

### Stopping distance

Reaction time x speed plus rolling. Rolling is **not measured**: the short value uses the simulator's 0.12 s [A], the long one the
strongest slowing seen in drives, 0.09 m/s2 [P], when the car was never asked to stop hard.

| Speed | Pose lost (0.30 + 0.15 s) | FPV stop (0.15 + 0.12 + 0.15 s) | Car loses Wi-Fi (1.1 s firmware stop) |
|---|---|---|---|
| 0.12 m/s | 7-13 cm | 7-13 cm | 15-21 cm |
| 0.15 m/s | 9-19 cm | 8-19 cm | 18-29 cm |
| 0.20 m/s | 11-31 cm | 11-31 cm | 24-44 cm |

Consequences:

- First drives at 0.12 m/s. No faster until the rolling distance is measured (E4).
- On a Wi-Fi loss the laptop cannot stop the car, so it may leave the board. Drive **on the floor, never on a table**, with at least 50 cm [A] free around
  the board and a soft barrier.

### FPV check

- The camera sees the floor from about 4 cm in front of the bumper [P] (height 29.6 mm, pitch 5.5 deg, vertical view 68 deg). The check zone is 4-15 cm ahead.
- It learns the floor colour at Start (as the surface check of D-060) and looks for a patch that differs and is at least 15 mm [A] wide and deep.
  Printed lines are about 8 mm wide, so they should not trigger it.
- Using the overhead pose, only floor points **inside** the board count. Otherwise the office floor beyond the edge would stop the car.
- Limits: it cannot see the first 4 cm, looks straight ahead in turns, and an object in the floor's colour may be missed. It is a second
  layer, not the main protection. False stops are accepted.

## 9. Overhead camera, mounting and surface

**Owner's answers (2026-12-26):** the camera is a Galaxy S24 Ultra; a mount for any height is available; the owner would like to drive on the floor.

### Camera: Galaxy S24 Ultra over USB

- Press reports say the S24 Ultra has **no built-in USB webcam mode**, even with One UI 9. Samsung's own statement was not found. Quick check on the phone: connect USB and look for "Webcam" in the USB options.
- So it needs a webcam app on the phone and the PC that works over the cable. Candidates: Iriun or DroidCam. Which one is chosen depends on E2 measurements:
  latency, steady frame rate, and whether focus and exposure can be locked (not confirmed for either app on this phone).
- Installing an app on the phone and the PC, and any USB debugging setting it asks for, happens only with the owner's approval.
- Phone settings: main 1x rear lens only, no automatic lens change, video stabilisation off, focus and exposure locked. Stabilisation and auto-focus change the picture
  and so break the floor calibration.
- If the latency is above 250 ms for 95 % of samples, or focus cannot be locked: a USB webcam (1080p, 30 FPS, manual focus and exposure) is the fallback.
- Phone Link "connected camera" is not used: it needs Wi-Fi, which the car uses.

Target exposure <= 8 ms [A]: at 0.15 m/s that is about 1 mm of blur.

### Height

Coverage straight down, for a horizontal view of 70 deg [A] (the app's real view is measured in E2):

| Height | Floor covered | mm per pixel at 1080p |
|---|---|---|
| 1.0 m | 1.40 x 0.79 m | 0.73 |
| 1.2 m | 1.68 x 0.95 m | 0.88 |
| **1.4 m** | **1.96 x 1.10 m** | **1.02** |
| 1.6 m | 2.24 x 1.26 m | 1.17 |

**Start at about 1.4 m**, looking straight down. A 24 mm marker is then about 23 pixels wide, roughly 4 per cell. That is workable but not generous. Higher covers more floor but
makes the marker smaller, and the marker cannot grow much because the car is only 32 mm wide.

### Surface: the floor works, and is preferred over the board

Any flat surface can be used. The **drive area** is a rectangle the owner marks on it; wherever this document says "board", it means this drive area.

**Recommended: a drive area of 1.5 x 0.8 m on the floor**, marked by 4 small printed markers or tape crosses at the corners and one check point in the middle, measured with
a tape (both diagonals must be equal). At 1.4 m height the camera then still sees about 23 cm beyond the short sides and 15 cm beyond the long sides. Compared with the 1.0 x 0.7 m board there is more room for the wide left
turns, and no edge to drop off.

| Good | Problem |
|---|---|
| Matt, plain, one colour, flat | Shiny floor: reflections hide the marker and confuse the FPV check |
| Smooth with some grip | Thick carpet: the car may stall (wheels are about 1 cm) |
| Large tiles with thin, shallow joints | Deep joints: the car jumps and changes direction; dark joints can cause false FPV stops |

The turning radii and speeds so far were measured mostly on the mats. **They may differ on another floor**, so E4 measures circles and stopping distance on the surface that is really used, and each surface gets its own profile.
The blank back of the pink board stays the fallback if the floor turns out badly.

## 10. Reused and new code

| Reused unchanged | Reused with a small addition | New |
|---|---|---|
| `safety/supervisor.py` | `video/sources.py`: USB source class | `overhead/`: floor calibration, marker tracker, pose predictor |
| `hardware/` (packet, heartbeat, mock car) | `video/glass_to_glass.py`: measure the overhead camera | `drawdrive/`: open path, feasibility, fix, connections, preview |
| `core/` (clock, latest value, types) | `web/app.py`: accept either session, new page | `controllers/path_follower.py` |
| `simulation/vehicle.py` | `live/recorder.py`: second video, pose and plan log | `live/draw_session.py` |
| `NominalModel` in `controllers/base.py` | `simulation/render.py`: world without a closed track | `simulation/overhead.py`: synthetic overhead camera |
| `perception/camera.py` (FPV floor geometry) | `scripts/live_server.py`: `--draw` | `perception/fpv_guard.py`, `web/draw.py`, `static/draw.html`, `draw.js` |
| `CarPlant` | `Check` / `FeasibilityReport` format | `configs/profiles/draw_drive.json` |

`Track` and `TrackSpec` stay closed-loop only; drawn paths get their own open `PathPlan` class. The lane-following code and its profiles are not touched.

**Simulation mode** (`--sim --draw`): the simulator's floor image is warped into a tilted overhead camera view with the roof card drawn at its real
height, plus noise, blur, dropped frames and latency. The normal tracker reads this image, so the whole chain runs without hardware.

## 11. Risks

L = likelihood, I = impact (1-5), both estimates.

| ID | Risk | L | I | Mitigation |
|---|---|---|---|---|
| X1 | Turning model wrong at the driven speed (one speed per side, battery, floor) | 4 | 4 | 1.2 margin; measure circles at several speeds with the overhead camera in E4 before the first path |
| X2 | Overhead latency high or unstable | 3 | 4 | Measure in E2 before driving; low speed; if 95 % > 250 ms, change the camera |
| X3 | Marker lost: blur, glare, hand in view | 3 | 3 | Locked exposure, matt print, two marker types, latched stop |
| X4 | Camera moved after calibration | 3 | 4 | Corner markers, check point, stop |
| X5 | Rolling distance longer than assumed | 3 | 4 | Measure first; 0.12 m/s; floor only, free space |
| X6 | FPV check stops too often or misses objects | 4 | 2 | Plain surface first; one profile per floor; count false stops; overhead checks stay the main protection |
| X7 | Preview looks better than the real drive | 4 | 3 | Measured lag, varied runs, compare every real drive with its preview |
| X8 | Laptop load: two videos, recorder, browser | 3 | 3 | No lane detector, browser overlay, loop rate shown; no driving below 20 Hz |
| X9 | Drive area too small for left turns (a left circle needs about 0.53 m including body and margin) | 2 | 2 | 1.5 x 0.8 m on the floor; show the reason; prefer right turns |
| X11 | Phone app adds delay, or cannot lock focus and exposure | 3 | 4 | Compare apps in E2 before any driving; USB webcam as fallback |
| X12 | Turning and speed differ on the floor from the mats | 3 | 4 | Measure circles and stopping on that floor in E4 |
| X10 | Roof card changes weight or covers the camera | 2 | 3 | Light card, check the FPV picture, circles measured with the card on |

## 12. Questions for the owner

| # | Question | Answer / recommendation |
|---|---|---|
| 1 | Which overhead camera? | **Answered:** Galaxy S24 Ultra, over USB with a webcam app (app chosen in E2) |
| 2 | How can it be mounted? | **Answered:** mount for any height; start at about 1.4 m, fixed, looking straight down |
| 3 | Marker: printed card with ArUco and two dots? | Open. Recommended: yes; dots in green and blue, or whatever contrasts with the floor |
| 4 | Driving surface | **Answered:** the floor if possible. Which floor (photo) is open; see section 9 |
| 5 | Size of the drive area | Owner marks and measures it before E2 (recommended 1.5 x 0.8 m) |
| 6 | Is the car length 65.6 or 66.5 mm? | Re-measure when the card is made |

None of these blocks E1, which is simulation only.

### To prepare (before E2)

- The phone, the mount, and a USB data cable long enough to reach the laptop.
- Matt paper and thin card, double-sided tape. The marker file will be generated in E2.
- Tape measure and ruler; a photo of the floor, and one of the car's roof from above with a ruler next to it.
- Before E4: about 50 cm free around the drive area (about 2.5 x 1.8 m in total), a soft barrier, a charged battery.

## Sources

- Microsoft, connected camera requirements: https://support.microsoft.com/windows/apps/phonelink/use-your-mobile-device-s-camera
- Android, device as USB webcam: https://source.android.com/docs/core/camera/webcam
- DroidCam help and plugin thread: https://droidcam.app/help/ and https://obsproject.com/forum/resources/droidcam-obs-camera.1308/
- S24 Ultra without wired webcam mode (press): https://techbriefly.com/2026/11/04/samsung-brings-one-ui-9-to-galaxy-s24-ultra-but-leaves-out/
- Iriun, USB or Wi-Fi: https://iriun.github.io/usb-vs-wifi.html
- Webcam latency, general figures: https://discourse.openrobotics.org/t/where-does-latency-in-webrtc-video-streaming-come-from-an-analysis/54566

These were read as search summaries, not checked page by page.
