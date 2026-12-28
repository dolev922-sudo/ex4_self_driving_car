# Profiles

One file = one complete setup (camera, car, vehicle model, detection, controller). Use with `--profile <file>`.

| Profile | Use | Driven on the real car |
|---|---|---|
| `race.json` | **Default for the real car.** Normal mode; also offers Turbo and Smart Turbo | easy pink mat: 60 s, no fault |
| `turbo.json`, `turbo_smart.json` | The two fast modes, loaded by `race.json` (`--turbo`, `--smart-turbo` or the buttons) | easy pink mat: 60 s, no fault |
| `white_bend.json` | White mat | 3 laps in 60 s |
| `pink_u.json` | Pink mat with two U-turns (`--steering-left-raw 48`) | 1 full lap, not reliable |
| `draw_drive.json` | Draw & Drive extension | simulator only |

Earlier steps, kept so that old races and tests can be repeated: `pink_v1`, `pink_v2`, `pink_v2_fast`, `white_fast`, `white_sprint`.
