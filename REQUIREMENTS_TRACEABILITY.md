# Requirements Traceability Matrix

Status: ⬜ not started · 🟨 in progress · ✅ done with evidence · ❌ failed/blocked.
Requirement IDs refer to `docs/SRS.md`.

| Req | Assignment item | Implementation | Tests | Evidence | Status |
|---|---|---|---|---|---|
| FR-01 | To-Do 1: repo + README (problem, scope) | `README.md` | — | README | 🟨 (draft scope; final after M10) |
| FR-02 | To-Do 2: SRS | `docs/SRS.md` | — | v0.1 draft | 🟨 |
| FR-03 | To-Do 3: simulator review | `docs/SIMULATOR_REVIEW.md` | — | v0.1 | 🟨 (awaiting D-001 approval) |
| FR-04 | To-Do 4 / Guideline 2b: simulation close to real | M3 `racelab.simulation` | sim tests | side-by-side frames | ⬜ |
| FR-05 | To-Do 5: control loop in simulation | M3/M4 | sim scenario suite | benchmark report | ⬜ |
| FR-06 | To-Do 6 / Guideline 2a: real video overlay | M2 | integration tests on videos | overlay MP4s | ⬜ (blocked: track videos missing) |
| FR-07 | To-Do 7: training mechanism & benchmark | M4 (Optuna), M6, M7 | training smoke tests | benchmark tables | ⬜ |
| FR-08 | To-Do 8: testing strategy | `docs/TESTING_STRATEGY.md` | — | v0.1 | 🟨 |
| FR-09 | To-Do 9: races recorded (orig, overlay, CSV at original rate) | M2 (CSV/overlay), M9 | recording sync tests | race folders | ⬜ |
| FR-10 | To-Do 10: recorded class demo | M10 | — | demo video | ⬜ |
| FR-11 | To-Do 11: results description | M10 report | — | report | ⬜ |
| FR-12 | Requirement 2: smartphone web app (KISS) | M4 minimal, M8 full | Playwright | screenshots | ⬜ |
| FR-13 | Guidelines 1,3,4: autonomous ≥1 lap < 60 s, physical | M9 | HIL ladder | race recording | ⬜ |
| FR-14 | Guideline 1: track may change | M2, M6, sim colour suite | unseen-track suite | benchmark | ⬜ |
| FR-15–24 | Project brief extensions | see `PROJECT_PLAN.md` | — | — | ⬜ |
| SR-01–10 | Safety | M1 supervisor, M9 tests | unit + HIL | logs | ⬜ |
| NFR-01–08 | Performance/quality | M1–M9 | benchmarks | measured tables | ⬜ |
