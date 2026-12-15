# Testing Strategy (v0.1)

## Levels

| Level | Tooling | Runs where | Gate |
|---|---|---|---|
| Unit | pytest | CI-like local run, any OS | every commit |
| Integration | pytest + mock car (UDP listener) + file video sources | local | every milestone |
| Simulation scenario suites | `racelab.benchmark` headless, fixed seeds | local / laptop | controller & perception changes |
| Offline real-video evaluation | annotated frames from real recordings | laptop | perception changes |
| Hardware-in-the-loop (HIL) | real car, **owner approval per test** | Windows laptop only | M1 / M9 |

## Unit test targets
Packet codec & checksum (golden vectors from the instructor template), steering/throttle
maps (monotonic, clamping, dead-band, asymmetry), config validation, geometry/IPM,
track generation (closed, non-self-intersecting, curvature ≤ feasible), controllers
(known-answer cases), safety state machine (every transition), timestamp handling,
lap counter (shortcut, wrong direction, false crossing), CSV writer (one row per frame).

## Integration
Video file → perception → controller → safety → mock sink; sim end-to-end; recording
sync (frame count of CSV == frame count of original video; timestamps monotonic);
API ↔ frontend smoke test with Playwright; dataset → training smoke run (1 epoch).

## Simulation scenarios
Straight, gentle, sharp, S-curves, variable width, colour sets (blue/white, pink/black,
gray/yellow, light/dark, dark/light), missing centerline, dashed vs solid, lighting,
blur, frame loss, latency 50–400 ms, steering asymmetry, initial offsets, held-out
unseen tracks (seed families never used in tuning).

## Failure injection
Camera disconnect, frozen/repeated frames, stale frames, NaN commands, controller
timeout, UI disconnect during manual, recording disk failure, UDP send errors, invalid
model file, low confidence, E-stop during race.

## HIL ladder (each step needs explicit owner approval)
1. Car powered, wheels **off the ground** on a stand: steering sweep, throttle dead-zone,
   heartbeat-loss failsafe (stop sending → do the wheels stop? after how long?).
2. Video latency glass-to-glass (car stationary).
3. Floor, lowest throttle, straight line, E-stop test.
4. Turning-radius & speed calibration runs.
5. Track, low speed, one lap, operator with E-stop.
6. Speed increments; 60 s races, recorded.

Acceptance criteria per step are written in the milestone report before the test.
No HIL result is recorded as passed unless observed and logged with video evidence.

## Metrics
See `PROJECT_PLAN.md` (benchmark section) and SRS NFRs.
