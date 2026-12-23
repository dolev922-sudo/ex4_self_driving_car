# Hardware Fact & Assumption Register

Status legend:

| Tag | Meaning |
|---|---|
| **VERIFIED-CODE** | Read directly from source code / file metadata in this session |
| **VERIFIED-USER** | Observed physically by the project owner (reported, not re-measured by us) |
| **MANUFACTURER** | Manufacturer manual / packaging claim (not measured) |
| **PROVISIONAL** | Approximate observation; must not be used as a hard limit |
| **ASSUMPTION** | Unverified working hypothesis |
| **UNKNOWN** | Must be measured (see Calibration plan) |

Last updated: 2026-12-15 (Milestone 0).

## 1. Vehicle identity

| Item | Value | Status | Notes |
|---|---|---|---|
| Model (owner's car) | WLToys XK 6401 Micro FPV Car | VERIFIED-USER | Not yet confirmed by photo in repo |
| Instructor reference car | "Tech FPV Car" (generic packaging) | VERIFIED-CODE | `assets/fpv_car_box.jpg` in instructor repo. Same protocol family is *assumed*; supported by owner's report that the instructor app drives the owner's car |

## 2. Geometry (preliminary, mm → stored internally in m)

Unit (mm) confirmed by the owner on 2026-12-15 (car length ≈ 6.5 cm) → **VERIFIED-USER**
(owner measurements, not re-measured by us; precision unknown).

| Quantity | Value | SI |
|---|---|---|
| Length | 65.6 mm | 0.0656 m |
| Width | 31.6 mm | 0.0316 m |
| Wheelbase | 41.6 mm | 0.0416 m |
| Front wheel diameter | 9.0 mm | 0.0090 m |
| Rear wheel diameter | 10.8 mm | 0.0108 m |
| Camera lens height | 32.0 mm | 0.0320 m |
| Lens behind front-most point | 16.5 mm | 0.0165 m |
| Front/rear track width, mass, CoM | — | UNKNOWN |

Sanity note: a 41.6 mm wheelbase with ~20° steering gives a minimum turning radius
R = L / tan(δ) ≈ 0.0416 / tan(20°) ≈ 0.11 m (kinematic, no slip). This is a
plausibility check only, not a measurement.

## 3. Camera / video

| Item | Value | Status |
|---|---|---|
| Live stream | 1280×720, H.265, 20 FPS nominal | MANUFACTURER |
| App recording | 1920×1080, H.264 MP4, 25 FPS | MANUFACTURER |
| FOV | 120° (axis unspecified) | MANUFACTURER |
| RTSP URL | `rtsp://172.16.11.1/live/ch00_1` | VERIFIED-CODE + VERIFIED-USER (opened via OpenCV) |
| Instructor sample video `20260629103348.mp4` | H.264 High, 1920×1080, yuv420p, 60.14 s, 1505 frames, avg 25.02 FPS, **variable frame timing** (frame Δt mean 40.0 ms, σ 24.4 ms, min 5 ms, max 156 ms); `com.android.version=14` tag → recorded through the phone app | VERIFIED-CODE (ffprobe, this session) |
| Sample video content | Lab floor, furniture; **no race track visible** → useful for camera geometry/distortion, not lane perception | VERIFIED (visual inspection of 12 frames) |
| Visible barrel distortion; horizon ≈ 55% of image height from the top | | PROVISIONAL (visual) |
| Horizon at 0.555·H on a straight road (vanishing point, video 2026110811251900 frame 707) | | PROVISIONAL (measured on video 2026-12-16) |
| Equidistant (fisheye) 120° model fits better than pinhole (bird's-eye render comparison) | | PROVISIONAL |
| Road width of the class mat ≈ 0.25–0.28 m (two edge lines in one image row / BEV) | | SUPERSEDED — contradicts the owner's measurement below (KI-36) |
| Road width of the mat, edge to edge (whole road, both lanes): **0.12–0.16 m** (width varies along the mat); 0.14 m used as nominal. The owner's track videos were recorded on this same mat | | VERIFIED-USER (ruler + owner statement, 2026-12-21) |
| Road width read by the current camera model on those videos: median 0.219 m (p10-p90 0.187-0.249) and 0.210 m (0.168-0.268); every 3rd frame with confidence > 0.6 (n = 164 / 169) → model ground scale is ~0.65x too large (0.56-0.74 over the 0.12-0.16 m range) | | VERIFIED-CODE (2026-12-21) |
| The car used in the owner's videos may not be the owner's car; its steering may be stronger | | VERIFIED-USER (owner statement, 2026-12-21) |
| On the floor, full lock, raw throttle 132 (normalized 0.4): the car barely moved (~1 cm in 10 s per side) → floor dead zone is at least ~0.4 normalized (raw >= 132), far above the 0.08 ASSUMPTION in the controller/sim models. Owner note: right side 'tighter' | | VERIFIED-USER (circle test 2026-12-21, log `recordings/stand_tests/20261221_153403_circle.json`) |
| ~~Camera model effective height 0.0209 m~~ (2026-12-21, assumed class road 0.14 m) — **withdrawn 2026-12-22 (R1, D-048)**: the camera uses the measured lens height **0.032 m**. Check on the pink mat (tape 0.113–0.124 m): the detector reads ~0.110 m (manual lap start straight). With 0.032 m the class videos read ~0.21 m (KI-46) | | VERIFIED-USER height; lens model uncalibrated (KI-36) |
| Pink mat road width 0.113–0.124 m (nominal 0.1185 m), tape measure | | VERIFIED-USER (2026-12-22) |
| A **second mat** (not the class mat) used for the first autonomous runs 2026-12-21: white road, black edge lines, black dashed centre line, on a grey office floor. Width UNKNOWN; the detector follows one lane (tracked width at its 0.10 m lower clamp) | | VERIFIED-USER (owner: different mat) + VERIFIED-CODE (race videos `recordings/races/20261221_19*_car`) |
| Track recordings (owner): 1920×1080 H.264, avg 25 FPS, VFR (Δt σ ≈ 16.6 ms, 5–122 ms) | | VERIFIED-CODE (decoded 2026-12-16) |
| **Lens intrinsics (2026-12-23)**: OpenCV fisheye (Kannala-Brandt), 1280×720 live stream. Laptop-screen checkerboard 10×7 (9×6 inner), square 26.8 mm; frames `recordings/calib/intrinsics_20261223_162626/` (113). Cloud fit: 81 views, RMS 0.586 px, K fx 580.6 fy 580.3 cx 621.43 cy 358.63, D [0.16674, -0.02746, -0.02176, 0.00799], FOV h 112.5° v 67.5° diag 127.0°, half-sample spread fx ±4.0, cx ±1.9, cy ±1.1, HFOV ±0.3°. **Local reproduction** (`scripts/calibrate_intrinsics.py`, OpenCV 5.1.0): board found in 82/113, 70 views after dropping 12, RMS 0.494 px, fx 575.7 fy 575.3 cx 622.54 cy 357.30, D [0.15802, 0.03804, -0.14962, 0.09661], FOV h 112.0° v 67.9° diag 123.9°, half-sample fx 578.0±12.9, HFOV 111.7±1.4°. The two fits differ by 2–5 px over most of the image (up to 20 px in the extreme corners) and by ≤1 % in ground distance on the centre column; D differs because its terms are strongly correlated. Saved: `configs/camera/xk6401_intrinsics_20261223.json` (local fit). Principal point ≈ (−18, −2) px from the centre. The manufacturer's "120°" is closer to the diagonal than to the horizontal FOV | | VERIFIED (measured; this car, this mount) |
| Lens vs ground scale: on the centre column with the same horizon (0.555 H) and height 0.032 m, the calibrated lens gives ground z within 0.5–5.5 % of the current equidistant-120° model (row 500: 0.184 vs 0.193 m; row 600: 0.091 vs 0.094 m). The lens does **not** explain a 0.65 scale factor (KI-36). Pitch-up at horizon 0.555 H: 4.0–4.2° calibrated vs 3.71° model | | VERIFIED-CODE (2026-12-23) |
| **Mount pose (part B, 2026-12-23)**: car on the pink board (back side), facing a long edge, front 8 / 15 / 25 cm from it (`recordings/calib/floor_{08,15,25}_*`, 8 frames each); lens 16.5 mm behind the front. Pink-to-floor edge per column + calibrated fisheye lens, height/pitch/roll shared, small yaw per placement (prior 3°), field ≤ 45° (`scripts/calibrate_floor_pose.py` → `configs/camera/xk6401_pose_20261223.json`): **camera height 29.6 mm, pitch up 5.5°, roll −0.45°**, yaw per placement −3.0 / −5.6 / +0.2°; **horizon row 412.7 px = 0.573 H** (current model: 0.555 H). Edge distances fit within 1.3–3.4 mm rms. **Independent check:** the owner's dots on the board at 8 and 15 cm from the edge (pixels (615.4, 606.7) in floor_15; (587.6, 503.6) and (578.1, 559.8) in floor_25), not used in the fit, are predicted at 87.2 / 187.9 / 115.8 mm vs true 86.5 / 186.5 / 116.5 mm. The floor_25 frame alone (edge + 2 dots) gives 29.4 mm / 5.59°. Leave-one-placement-out (edges only): 27.3–31.6 mm, 4.6–6.1°. Realistic uncertainty ≈ ±1.5 mm, ±0.5° | | VERIFIED (measured; static car on the board — pitch while driving may differ) |
| Measured camera height 29.6 mm vs the owner's tape value 32 mm (lens centre, 2026-12-22): 2.4 mm lower | | open — both kept; the calibrated value is the optical centre |
| Road width re-read on pink-mat races (auto width, start straight): current model 114 / 110 / 105 mm; calibrated lens only 114 / 110 / 107 mm; **lens + measured pose 134 / 129 / 119 mm**; tape 113–124 mm (races 20261222_213446 / _211308 / _212622; widths quantized by the 5 mm BEV cell) → the current model reads ~8 % low, lens + pose ~8 % high; neither is a 0.65 factor | | VERIFIED-CODE (2026-12-23) |
| Camera-to-display latency ≈ 1.06 s with instructor code | | PROVISIONAL (stopwatch) |
| Live RTSP stream (PyAV backend): 25.0 FPS, frame interval mean 40.0 ms, σ 15.6 ms, max 82 ms; stream open 3.3 s | | VERIFIED (measured 2026-12-17, `latency_g2g.py fps`, 420 frames) |
| Glass-to-glass latency (PyAV, our pipeline): median **≈ 146 ms**, p95 ≈ 177 ms, range 106–189 ms over 3 runs (26 + 26 + 17 plausible samples; per-run medians 147.5 / 144.5 / 148.4 ms). Samples of 1.1–3.8 s were measurement artefacts: camera auto-exposure drifted a steady patch across the threshold and the matcher paired it with the previous toggle (fixed 2026-12-18, KI-25). Includes ~1 monitor refresh of display bias | | VERIFIED (measured 2026-12-17, `latency_g2g.py g2g`, 3 runs); OpenCV backend not yet measured |

Implication: CSV "at original frame rate" must use **per-frame timestamps (PTS)**, not
`frame_index / 25`, because recordings are variable-frame-rate.

## 4. Control protocol (from `beginner_car_control.py`, instructor repo commit `e1d820c`, file sha256 `6bc3dbed…b117`)

| Item | Value | Status |
|---|---|---|
| Transport | UDP, to 172.16.11.1:23458, no reply expected | VERIFIED-CODE |
| Packet | 16 bytes, template `ca 47 d5 00 00 00 00 00 66 80 80 80 00 00 80 99` | VERIFIED-CODE |
| Byte 9 | steering (0–255) | VERIFIED-CODE |
| Byte 10 | throttle (0–255), 0x80 = stop, >0x80 forward, <0x80 backward (code comment says "or vice versa — verify") | VERIFIED-CODE (direction: VERIFIED-USER that 138 drives) |
| Byte 14 | checksum = XOR(byte9, byte10, byte11) | VERIFIED-CODE; template consistent (0x80^0x80^0x80 = 0x80) |
| Bytes 0–7 (`ca 47 d5 00…`) | meaning unknown (header/session id?) | UNKNOWN |
| Bytes 8 / 15 (`0x66` … `0x99`) | look like the start/end markers of the common "0x66…0x99" toy-drone/car control frame | ASSUMPTION |
| Byte 11 (0x80) | unused third channel (yaw/aux?) — included in checksum | ASSUMPTION |
| Bytes 12–13 | flags (0x00) — in the common 0x66 frame, flags are also XORed into the checksum; currently 0 so both formulas agree | ASSUMPTION |
| Instructor ranges | steering clamp 0x40–0xC0 (64–192), step 4; throttle fwd 0x8A (138), back 0x76 (118) | VERIFIED-CODE (software clamps, **not** mechanical limits) |
| Heartbeat | ~20 Hz, but sent **inside the video loop** → it stalls whenever `cap.read()`/`imshow` stalls | VERIFIED-CODE (design flaw we will fix) |
| Initialisation | none; RTSP stream is opened **before** the first UDP packet | VERIFIED-CODE |
| Shutdown | 10× (center, stop) at 50 ms | VERIFIED-CODE |
| Firmware failsafe on packet loss | wheels stopped ≈ 1.1 s after transmission stopped (throttle 138) | VERIFIED-USER (stand test 2026-12-17, owner's estimate by eye, single trial) |
| Continuous stream works | 20 Hz and 50 Hz heartbeats at (128, 138) moved the wheels with and without an RTSP session | VERIFIED-USER (stand `diff` 2026-12-17) |
| 5-packet burst (0.25 s) | answered "no reaction", but a brief twitch may have been missed | UNKNOWN (inconclusive) |
| Steering response range | wheels react between raw ≈ 60 and ≈ 204; raw ≤ 56 and ≥ 208 gave no further movement (saturation) | VERIFIED-USER (stand sweep 2026-12-17, step 8, so ±8 counts) |

Worked checksum examples (computed this session): steer 100/thr 128 → 0x64;
steer 100/thr 138 → 0x6E; steer 128/thr 138 → 0x8A.

### 4.1 Why the owner's separate UDP test may have failed — hypotheses to test in M1

**Result (stand `diff`, 2026-12-17):** a continuous heartbeat works (cases A, B, D
reacted). The short-burst case C is inconclusive (a brief twitch may have been missed),
so hypothesis 1 is likely but not proven; it does not matter for our design, which always
streams. Hypothesis 2 rejected —
control works without RTSP (case B). Hypotheses 3–4 not needed: the default route used
the car-subnet address 172.16.11.2 and the instructor packet format works.

Ranked by our estimate of likelihood (before the test):

1. **No continuous stream** — single/short bursts instead of a steady ≥20 Hz heartbeat; firmware may require several consecutive valid frames or time out quickly.
2. **No active RTSP session** — the instructor app always opens RTSP first; some WiFi-camera firmwares enable the control channel only while a video client is connected.
3. **Wrong network interface / Windows firewall** — on a multi-adapter laptop the packet can leave via another adapter; we will bind the socket to the car-subnet interface and log the source address.
4. **Byte/offset/checksum mismatch** — e.g. different template, endianness of a hex string, checksum over 9..13 vs 9..11 with non-zero flags.
5. **Throttle below the motor dead-zone** (e.g. 129–135 does nothing).
6. **Another client owns the car** (phone app still connected; module supports one connection).

M1 will include a *differential* test utility that replays the instructor packet stream byte-for-byte and then varies exactly one factor at a time.

## 5. Steering (all PROVISIONAL)

| Observation | Status |
|---|---|
| raw 128 steers visibly right | VERIFIED-USER |
| raw ≈100 looks straight | PROVISIONAL |
| Response is asymmetric | VERIFIED-USER (qualitative) |
| Several distinct proportional positions | PROVISIONAL |
| External video: ≈ −8° … +25° change vs. initial position | PROVISIONAL — not limits, not a curve |
| Stand sweep 2026-12-17 (raw 0…216, step 8): 0 → full left; 8–56 no further movement; 64–96 moved, labelled "straight-ish"; 104 ambiguous (typo); 112–200 moved, "right", except 128 → 136, which did **not** move (owner confirmed 2026-12-18: a flat step / coarse servo resolution, not a missed observation); 208 no further movement | VERIFIED-USER (by eye; angles not measured) |

Hypothesis H-STEER-1 (to test, not to hard-code): with center ≈100 and the
instructor clamp 64–192, available raw travel is 36 units left vs 92 right
(ratio 0.39); the observed angle ratio 8/25 = 0.32 is of the same order. This is
consistent with a roughly linear servo whose **neutral is offset (trim)**, rather
than an intrinsically asymmetric mechanism. If true, the left lock may be reached
only below raw 64 (outside the instructor clamp). Possible cause: a trim value
stored by the phone app or the transmitter. The calibration sweep in M1/M9 will
cover raw 0–255 on a stand.

Result (stand sweep 2026-12-17): travel is ≈ 40 counts left of 100 (lock ≈ 60) vs
≈ 104 right (lock ≈ 204); ratio ≈ 0.38, close to the angle ratio 0.32 → **consistent
with H-STEER-1** (linear servo, offset neutral). The left lock sits at the instructor
clamp (≈ 60), not far below it. Profile end points updated to 64 / 200. Angles in
degrees and the exact centre are still to be measured (M9).

### 5.1 Overhead floor video — effective steering angle (2026-12-21) — PROVISIONAL

Phone video from above, ruler for reference, 28 s, two constant-steer arcs.
Method: per-frame tracking of the car body pose (OpenCV); scale from car length 65.6 mm;
turning radius from a yaw-vs-arc-length regression (cross-checked with a circle fit and
sub-intervals); effective steering angle = atan(WB / R_rear), WB = 41.6 mm. Body centre
assumed 20.8 mm ahead of the rear axle (equal overhangs — ASSUMPTION).

| Arc | Heading change | Path length | R_rear | Effective steering | Status |
|---|---|---|---|---|---|
| 1 (LEFT) | 27° | ~80–95 mm | ~0.19–0.22 m | ~11° (circle fit 14°) | PROVISIONAL |
| 2 (RIGHT) | 53° | ~85–90 mm | ~0.07–0.09 m | ~25° (circle fit 30°) | PROVISIONAL |

- Speed during the test ~7–12 mm/s (very low): tyre slip at racing speed is not represented.
- Consistent with the earlier external wheel observation (−8° / +25°): right travel ≈ 2×
  left. Supports H-STEER-1 (neutral offset / trim).
- UNKNOWN: the raw steering bytes commanded in each arc and whether they were full lock.
  Direction assumes front = headlight end and forward motion. Note: every floor `circle`
  run logged on 2026-12-21 (`recordings/stand_tests/20261221_15*_circle.json`) commanded
  raw 64 for LEFT and raw 200 for RIGHT (the profile ends); whether this video belongs to
  one of those runs is not confirmed.
- Next: repeat with known raw values (e.g. 64, 80, 100, 128, 160, 192, and below 64 for
  left), one constant value per run, to build the asymmetric calibration map.

Design consequence: steering mapping = monotone piecewise-curve
`normalized ∈ [-1,1] → raw byte` with separate left/right branches, a dead-band and
saturation, stored in a versioned calibration profile.

### 5.2 Pink mat, manual laps + photo (2026-12-22) — PROVISIONAL

Owner drove two full laps by keyboard (`recordings/races/20261222_213446_car`, throttle cap 0.5
with `--throttle-raw-max 170`), plus a top-down photo of the mat with the car for scale.
- **Steering centre:** at raw 100 the car yaws left (+14 px/frame image shift, both manual runs);
  at raw 108 ≈ straight (−1.6 px/frame median). → `--steering-center-raw 108`. PROVISIONAL.
- **Yaw rate at full lock, throttle 0.5:** right ≈ 56 °/s, left ≈ 37 °/s (image shift, equidistant
  lens f = 611 px). Right is ~1.5x sharper.
- **Speed:** straight 0.10–0.14 model m/s (≈0.14–0.19 m/s real) at throttle 0.44–0.5 from dash
  motion; lap 2 took 19.7 s for 2.78 m real.
- **Throttle at lock:** the car once stalled at full lock with throttle 0.46 (run
  `20261222_215441_car`); 0.5 moved it (manual laps).
- **Pink mat (photo, scale = car length 72.3 px = 65.6 mm):** mat ≈ 0.67 × 0.95 m; road 11.2 cm
  line-centre to line-centre; lap 2.78 m; turns R90, U-right (R ≈ 6–9 cm on the centre line),
  L76, L80, U-right, R76. The camera model sees this road as 8.1 cm (KI-44).

## 6. Powertrain / sensors

| Item | Value | Status |
|---|---|---|
| Max speed ≈ 3 km/h (0.83 m/s) | MANUFACTURER |
| Battery 3.7 V 100 mAh 20C, ≈15 min runtime | MANUFACTURER |
| Gyroscope | MANUFACTURER claim; **not accessible** over known protocol | ASSUMPTION |
| Telemetry (battery, speed, encoders) | none known | ASSUMPTION: unavailable |
| Throttle start of motion (stand, wheels unloaded) | raw 129 still, **130 spins** | VERIFIED-USER (2026-12-17, single trial; loaded threshold on the floor UNKNOWN) |
| Throttle→speed curve, latency, braking | — | UNKNOWN |
| Wi-Fi 2.4 GHz, one client | MANUFACTURER |


### Turning from the manual lap (2026-12-23, PROVISIONAL)
Floor visual odometry of `20261222_213446_car` (owner, manual, full lock +-1, throttle 0.5,
`scripts/vehicle_from_video.py`; command -> motion lag 0.35 s):

| Command | Speed | Rear-axle radius | Effective angle |
|---|---|---|---|
| full right (+1) | 0.083 m/s | 0.069 m | 31.2 deg |
| full left (-1) | 0.119 m/s | 0.187 m | 12.5 deg |
| straight (0) | 0.102 m/s | - | - |

Distances +-7 % (camera scale, KI-36). Right turns are ~2.7x tighter than left.
