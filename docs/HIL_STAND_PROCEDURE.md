# M1 Stand-Test Procedure (HIL ladder step 1–2)

**Nothing in this document may be run on the physical car without explicit owner
approval for that specific test.** Every test is first dry-run against the mock car.
Results are recorded only as observed; nothing is marked passed without a log file
(`recordings/stand_tests/*.json`) and, where stated, phone video evidence.

## 0. Preconditions (checklist, every session)

- [ ] Car on a stand, **all wheels off the ground**, nothing touching them.
- [ ] Phone app closed / disconnected (the car accepts one client — hypothesis H6).
- [ ] Laptop connected to the car's Wi-Fi; note the laptop IP on that adapter
      (`ipconfig`), e.g. `172.16.11.x` → pass as `--bind-ip` if tests fail (H3).
- [ ] Hand ready on the car's power switch. Ctrl+C in the script sends a stop burst.
- [ ] Dry run passed: `python scripts/stand_test.py --mock --auto <test>`.

Physical runs require both `--i-confirm-wheels-off-ground` and typing `STAND`.

## 1. Differential UDP test (`diff`) — why did the earlier UDP test fail?

```
python scripts/stand_test.py --i-confirm-wheels-off-ground diff
```
Cases (each 3 s, raw steer 128 / throttle 138 = instructor values; you answer y/n):

| Case | Changes vs. baseline | Hypothesis |
|---|---|---|
| A | baseline: RTSP opened first, continuous 20 Hz | instructor behaviour |
| B | no RTSP session | H2 |
| C | only 5 packets, then 10 stop packets | H1 |
| D | 50 Hz | rate sensitivity |
| E | socket bound to `--bind-ip` (only if given) | H3 |

Acceptance: log file exists; for each case an observed y/n; the log also records the
OS-selected source IP (`route_source_ip`) for H3. Checksum variant H4 is identical while
flags are 0, so it is not a separate case.

## 2. Steering sweep (`steer-sweep`)

```
python scripts/stand_test.py --i-confirm-wheels-off-ground steer-sweep --start 0 --end 255 --step 8
```
Throttle = stop. Press Enter per step; optional note (e.g. "no change", "max left").
Take a top-down phone photo per step (or one continuous video). Acceptance: one log row
per step; photos/video kept locally. Output feeds the steering map (calibration
profile v2) — PROVISIONAL values in `configs/vehicles/xk6401_provisional.json` are
replaced only from these measurements.

## 3. Throttle dead-zone (`throttle-steps`)

```
python scripts/stand_test.py --i-confirm-wheels-off-ground throttle-steps --max-raw 145
```
Steering = profile centre. Raw 129 → 145 step 1, one Enter per step; note the first
value where the wheels turn, type `q` to stop. Hard cap in the script: 160.

## 4. Firmware failsafe (`failsafe`) — SR-10

```
python scripts/stand_test.py --i-confirm-wheels-off-ground failsafe --throttle-raw 138 --silence 5
```
Wheels spin 2 s with heartbeat, then **all transmission stops** for 5 s (no stop
packet), then a stop burst is sent. Film the wheels together with the laptop screen
(the console prints `SILENCE_START` with a timestamp). Record: do the wheels stop during
the silence, and after how long. Our software does not rely on the result (the mock
defaults to the worst case "keeps driving"), but it is reported (SR-10, KI-7).

## 5. Keyboard drive (`drive`)

```
python scripts/stand_test.py --i-confirm-wheels-off-ground drive --max-throttle 0.3
```
Goes through the safety supervisor and the provisional profile. Checks: SPACE latches
E-stop; releasing keys > 0.6 s zeroes throttle; Q sends the stop burst.

## 6. Video latency (car stationary, no control packets)

```
python scripts/latency_g2g.py fps --backend opencv --seconds 20 --out recordings/latency
python scripts/latency_g2g.py g2g --backend opencv --samples 30 --out recordings/latency
```
Repeat with `--backend pyav` once PyAV is installed (`pip install av`, needs approval).
Point the car camera at the full-screen pattern. `--min-period` must be larger than the
expected latency (default 2 s). Acceptance: JSON per backend with n ≥ 30, median and p95;
results go into the latency table in `PROJECT_STATUS.md`. The figure includes the
monitor refresh delay (one refresh period bias).
