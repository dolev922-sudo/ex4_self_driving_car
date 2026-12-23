# Recovery milestone R1 — one valid autonomous physical lap (opened 2026-12-22)

Goal: one full autonomous lap of the pink mat in < 60 s, no departure, no intervention.
Pre-recovery state: tag `pre-recovery` (commit 90eae29). No new AI, UI or training work.

## Verified findings (reproduced 2026-12-22)
| ID | Finding | Evidence | Status |
|---|---|---|---|
| A | Controller model symmetric 25°, wheelbase 0.0416, v_max 0.83; built separately in live/session, benchmark/run, training/driving; sim preset asymmetric | code; `NominalModel` | confirmed |
| B | Controller history stores the requested command, not the supervisor-approved one | requested 0.546 → history 0.546, live cap 0.5 | confirmed |
| C | Camera ground scale wrong: pink road read 0.0815 m, owner measured 0.113–0.124 m → ×1.454 → effective height 0.0209 → ~0.0304 m (lens measured 0.032 m) | real frames, tape measure | confirmed |
| D1 | First chain cue already inside the trigger: corner starts, commitment does not (`_cue_t` unset) | targeted repro | confirmed |
| D2 | `commit_release_dash` releases with confidence 0 and a dash heading −80° during a right commit | targeted repro; clause added 2026-12-22, never run on the car | confirmed |
| E | Pure Pursuit target = Euclidean-distance sort; detector path = quadratic x(z) | code | confirmed |

## Plan (one subsystem at a time; measure after each)
- P0 preserve state ✔ · P1 SI units / camera height (checkerboard calibration postponed by the owner)
- P2 one vehicle model + versioned experiment profile (live = sim)
- P3 controller history from approved/transmitted commands
- P4 oracle mode (evaluation only) + per-turn feasibility with the full footprint + scenario suite
- P5 ordered polyline path, arc-length target selection · P6 explicit turn state machine
- P7 manual-lap per-corner analysis · P8 full per-run diagnostics · P9 gates 3 → 4

## Acceptance gates
1 software correctness (all tests + regressions) · 2 scenarios both directions, no stall/shortcut
· 3 ten consecutive valid pink laps in sim (< 60 s), class + unseen tracks, no ground-truth leak
· 4 physical, owner-approved only: one valid lap < 60 s, then repeat.

## Rejected / evidence log
- Arc-centre turn-in (`arc_trigger`): 0 valid laps / 24 pink-sim runs (4 offsets × 6 seeds).
- Chain-trigger distance tuning 0.12/0.16/0.20: 1 lap with departures in 18 runs.

## Progress log
- 2026-12-22 P0 done (tag `pre-recovery`). P1 done (D-048, SI). AI + MPC frozen (D-047).
- 2026-12-22 P2 done (D-049): one model, profile `pink_v1`. Pink sim baseline: 0/6 valid laps.
- 2026-12-22 P3 done (D-050): history = approved commands. Pink sim: 0/6 valid laps.
- 2026-12-22 P4 (part): oracle + feasibility (D-051, KI-48). Only valid oracle lap: left lock 18, 0.04 m/s. Scenario suite still open.
- 2026-12-23 P7 (turning) done (D-052): pink_v2 from the manual lap; oracle valid up to 0.10 m/s; camera pipeline 0/6 -> P5-P6 next.
- 2026-12-23 P5/P6 opt-in (D-053): perception is the main fault; march + FSM -> 6/12 laps completed, 0 valid (U-turn region leak). Next: leak fix.
