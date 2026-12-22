# Tracks

Track Studio files (JSON, `schema_version` 2). Each file holds the editable control points
(closed centripetal Catmull-Rom spline, order = driving direction, point 0 = start line),
the road width, colours, provenance (`source`) and a sampled `centre`, so the simulator's
`Track.load` reads it directly.

| File | What | Status |
|---|---|---|
| `pink_mat.json` (+ `pink_mat_texture.jpg`) | The pink office mat of the 2026-12-22 runs, traced from the owner's top-down photo (`scripts/make_pink_mat_track.py`); the photo is the world texture, colours matched to the FPV camera. Start: left straight, heading to the first right turn. | Shape VERIFIED by overlay; scale from the car length; **camera-model units** (×0.73, KI-44). |
| `class_mat.json` | The class race mat, traced from the top-down photo in the assignment PDF (`scripts/make_class_mat_track.py`). Start: chequered line, driving down the left straight (mat chevrons). | Shape VERIFIED by overlay on the photo; **scale PROVISIONAL** (road width 0.27 m assumed = 48 px on the photo). Re-run the script with `--road-width <measured>` once the mat is measured. |

Use a track:

```powershell
.venv\Scripts\python.exe scripts/sim_run.py --track-file tracks/class_mat.json --controller pid --latency 0.15
.venv\Scripts\python.exe scripts/live_server.py --sim --track-file tracks/class_mat.json
.venv\Scripts\python.exe scripts/benchmark.py --no-tune --track-file tracks/class_mat.json --heldout-n 20
.venv\Scripts\python.exe scripts/track_studio.py      # editor: http://127.0.0.1:8001/studio?track=class_mat
```
