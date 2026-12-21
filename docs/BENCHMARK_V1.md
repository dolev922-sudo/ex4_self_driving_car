# Benchmark v1 — classical controllers (M4)

Measured 2026-12-16 on the owner's laptop (`python scripts/benchmark.py --tune-budget 24
--tuning-n 16 --heldout-n 50`, 1326 s wall). **Simulation only** — vehicle and latency
parameters are ASSUMPTION/PROVISIONAL; this does not predict the real car (KI-19).

## Protocol
- Tuning: random search, 24 candidates per controller (default included) × 16 tuning
  scenarios (seeds 0–15), 30 s races. Tuned configs: `configs/controllers/*.json`.
- Held-out: 50 scenarios (seeds 10000–10049), evaluated once, 60 s races from a standing
  start, stop at the first lane departure. Randomized per scenario (D-020): track shape
  and width 0.24–0.30 m, mat colours (50 %), video latency 0.08–0.30 s, latency estimate
  error ±20 %, actuator latency 0.02–0.06 s, steering full-scale 20–30° per side, trim
  ±2°, top speed ±15 %, dead-zone, motor lag, understeer, frame drops ≤ 5 %.
- Clean race = ≥ 1 lap, no departure, no safety fault. Ranking = PROJECT_PLAN policy.

## Result (held-out)
| rank | controller | safety viol. | lane retention | clean races | first-lap success | valid laps / 60 s | mean best lap (s) | deadline miss |
|---|---|---|---|---|---|---|---|---|
| 1 | pid | 0 | 94.0 % | 94.0 % | 98.0 % | 3.64 | 13.84 | 0.03 % |
| 2 | mpc | 0 | 94.0 % | 94.0 % | 98.0 % | 3.56 | 14.45 | 0.03 % |
| 3 | pure_pursuit | 0 | 86.0 % | 86.0 % | 96.0 % | 3.74 | 14.12 | 0.03 % |

**Best by the ranking policy: PID** (ties with MPC on safety, retention and first-lap
success; wins on laps/60 s). **M4 exit target ≥ 95 % clean races: not met — 94.0 %.**

## Failure analysis
- PID and MPC: all 3 failures each are random-colour mats with many perception
  *hold* frames (confidence below 0.25 for 17–25 % of frames) → perception, not
  control, is the limit (KI-18 → M6). The held-out suite was **not** retuned after
  seeing these results.
- Pure Pursuit: 7 failures, mixed (3 on default colours) — faster tuned speed cap
  (0.62 m/s) costs retention.
- Latency compensation (D-019) matters: in a 4-track check at 0.2 s video latency, PP
  finished 4/4 with compensation and 2/4 without.
- Zero safety faults and 0.03 % perception+control deadline misses (> 50 ms) under a
  16-process load.

## Benchmark v2 at the real scale (2026-12-21, D-031)
Same suite design and ranking policy, after the scale fix (road 0.12-0.16 m, camera
effective height 0.0209 m, tracks 1.2 x 0.8 m, min radius 0.15 m). Re-tuned: 24 candidates x
16 tuning scenarios per controller; held-out: 50 scenarios (seeds 10000-10049). Sim only.
Raw output: `recordings/benchmark/20261221_141835/` (not in git). Wall time 1085 s.

| rank | controller | safety viol. | clean races | first-lap success | valid laps / 60 s | mean best lap (s) |
|---|---|---|---|---|---|---|
| 1 | pure_pursuit | 0 | 92.0 % | 96.0 % | 3.50 | 14.76 |
| 2 | pid | 0 | 80.0 % | 94.0 % | 4.20 | 11.41 |
| 3 | mpc | 0 | 74.0 % | 84.0 % | 3.88 | 10.67 |

All failures are departures. The v1 numbers (PID/MPC 94 %) were measured at the wrong
scale and are superseded. Class mat at 0.14 m (latency 0.15 s, 2 laps): all three
controllers leave the road in the first lap - the mat's tightest turns (R = 0.049 m left,
0.061 m right on the centreline) are below the sim car's kinematic minimum (0.089 m at the
PROVISIONAL 25 deg lock). Kinematically, R = 0.049 m needs ~40 deg of lock; a path that
uses the full road width (R ~ 0.08 m, rough estimate) needs ~27 deg.

### v2 + corner mode (2026-12-21, KI-37)
Same tuned specs (`configs/controllers/*.json`), corner mode on (armed only when the
visible path is < 0.25 m and bends > 30 deg at its far end). Sim only.

Held-out procedural suite (`recordings/benchmark/20261221_150627/`):

| controller | clean (no corner mode) | clean (corner mode) | laps / 60 s |
|---|---|---|---|
| pure_pursuit | 92 % | **94 %** | 3.54 |
| pid | 80 % | 86 % | 4.26 |
| mpc | 74 % | 68 % | 3.76 |

Class mat, nominal car (25 deg lock, latency 0.15 s, default colours): Pure Pursuit 2 clean
laps, 25.3 s and 25.5 s (before: departure in lap 1). Class mat, 50 randomised scenarios
(`recordings/benchmark/20261221_150437/`): clean 8-12 % only. Over the 150 races, the
steering lock dominates: races reaching >= 1 lap were 3/75 with min lock 20-23 deg, 9/54
with 23-26 deg, 13/21 with 26-30 deg; random colours 6/81 vs default colours 19/69; latency
0.08-0.30 s had little effect. (An earlier corner-mode variant without the visibility
condition lowered the procedural results to 86 / 70 / 62 %.)
