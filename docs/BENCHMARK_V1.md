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
