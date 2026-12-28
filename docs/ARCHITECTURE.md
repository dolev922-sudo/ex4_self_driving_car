# Architecture

Written before the implementation and kept as the design rationale; how the delivered system works is summarised in
[`REPORT.md`](REPORT.md) §2. Main difference: MPC and the learned parts are experiments, not in the live path (D-047).

## 1. Guiding constraints

- One autonomous-driving core, three input modes: **simulation**, **recorded video**,
  **physical car**.
- Live control must always act on the **freshest** frame; nothing on the control path
  may wait on recording, UI or training.
- Safety supervisor is independent of controllers and UI and always has the last word.
- Simulator ground truth is physically separated from the inference path.
- Windows 11 first, pip-only installation, offline operation.

## 2. Runtime data flow (physical mode)

```
 RTSP (H.265)                                   UDP 23458 (16 B @ 20–50 Hz)
     │                                                   ▲
┌────▼─────────┐  latest-frame slot  ┌───────────────┐   │
│ FrameSource  │────────────────────▶│ Perception    │   │
│ (thread/proc)│  (overwrite, drop   │ → LaneEstimate│   │
│ PyAV low-lat │   counter)          └──────┬────────┘   │
└──────┬───────┘                            │            │
       │ tee (bounded, drop-oldest)  ┌──────▼────────┐   │
       │                             │ Controller    │   │
┌──────▼───────┐                     │ PID/PP/MPC/AI │   │
│ Recorder     │◀── command log ───  └──────┬────────┘   │
│ (own thread) │                            │ requested  │
└──────────────┘                     ┌──────▼────────┐   │
                                     │ Safety        │   │
┌──────────────┐  state snapshots    │ Supervisor    │   │
│ API / Web UI │◀────────────────────│ (arming, E-   │   │
│ FastAPI+WS   │── E-stop / arm ────▶│ stop, stale,  │   │
└──────────────┘                     │ limits)       │   │
                                     └──────┬────────┘   │
                                     ┌──────▼────────┐   │
                                     │ CommandSink   │───┘
                                     │ heartbeat thr.│
                                     └───────────────┘
```

Key points:

- **FrameSource** runs its own decode thread and publishes into a *single latest-frame
  slot* (`LatestValue[T]`): writers overwrite, readers never block on old data, and the
  number of overwritten (skipped) frames is counted.
- **CommandSink (heartbeat)** runs in its own thread at a fixed rate and transmits
  whatever the safety supervisor last approved. If the approved command is older than a
  timeout, it transmits *stop*. This fixes the instructor design where the heartbeat
  stalls with the video loop.
- **Recorder** receives frames through a bounded drop-oldest queue; if it falls behind,
  it drops and logs, never back-pressures the control path. The original stream is
  recorded by **remuxing the encoded packets** (no re-encode, preserves timestamps) where
  possible; the overlay video is rendered separately (can be offline after the race).
- **API** reads state snapshots; UI loss never affects driving except via the dead-man
  rule for manual mode.

## 3. Module layout (improved from the suggested tree)

A src-layout package named `racelab` (avoids `import src.…`):

```
src/racelab/
  core/          types (Frame, LaneEstimate, Command, Timestamps), LatestValue, clock, config loading
  hardware/      protocol.py (packet codec), udp_link.py (heartbeat), rtsp_source.py, mock_car.py
  video/         file_source.py, rtsp backends (pyav / opencv / ffmpeg-pipe), latency tools
  calibration/   steering/throttle maps, camera intrinsics, profiles, wizard logic
  perception/    classical/, neural/, hybrid/, tracking.py, ipm.py (bird's-eye geometry)
  planning/      local path, curvature, speed planner
  controllers/   base.py, pid.py, pure_pursuit.py, mpc.py, hybrid_ai/
  safety/        supervisor.py, state machine, validators
  simulation/    vehicle_model.py, renderer.py, world.py, env (Gymnasium), lap_counter.py
  track_studio/  track model, procedural generator, editor backend, image import
  data_studio/   datasets, frame extraction, annotation I/O, splits
  training/      segmentation, imitation, ppo, optuna tuning, curriculum
  benchmark/     scenario suites, metrics, ranking policy
  recording/     race recorder, CSV writer, overlay renderer
  api/           FastAPI app, websocket, routes
frontend/        static HTML/CSS/JS (no build step), three.js vendored
configs/         vehicle profiles, camera profiles, controllers, experiments (YAML)
```

## 4. Common interfaces (sketch)

```python
class FrameSource(Protocol):
    def latest(self) -> Frame | None: ...          # non-blocking, freshest frame
    def stats(self) -> SourceStats: ...            # fps, dropped, decode ms

@dataclass(frozen=True)
class Frame:
    image: np.ndarray            # BGR uint8
    index: int                   # source frame number
    t_capture: float | None      # best estimate of exposure time (source clock)
    t_receive: float             # monotonic host time when decoded
    pts: float | None            # stream/file presentation timestamp

@dataclass(frozen=True)
class LaneEstimate:
    centerline_vehicle: np.ndarray   # (N,2) metres, vehicle frame
    left/right boundaries (optional), lateral_error, heading_error, curvature,
    lane_width, confidence ∈ [0,1], t_frame, t_done

class Controller(Protocol):
    def reset(self) -> None: ...
    def step(self, obs: ControlObservation) -> CommandRequest: ...   # normalized

@dataclass(frozen=True)
class Command:  steering: float  # [-1, 1]   throttle: float  # [0, 1]

class CommandSink(Protocol):
    def submit(self, cmd: ApprovedCommand) -> None: ...
```

`ControlObservation` only contains fields available on the real car (lane estimate,
previous commands, estimated speed, frame age). Simulator ground truth lives in
`simulation.privileged.GroundTruth` and is only handed to evaluators, label generators
and reward functions; a unit test asserts controllers never import that module.

Normalized → raw mapping happens only in `hardware/` through the calibration profile.

## 5. Latency strategy (critical)

Budget target (engineering goal, not guaranteed): camera+encode ? + network ? + decode
≤ 20 ms + perception ≤ 40 ms + control ≤ 5 ms + send ≤ 1 ms.

Most probable causes of the measured ≈1.06 s (hypotheses):

1. FFmpeg **frame-threaded HEVC decoding**: decoder delay grows with thread count; on a
   32-thread CPU auto-threading can add many frames (each 50 ms at 20 FPS).
2. RTSP demuxer reorder/jitter buffer (`max_delay`, default 0.5 s for UDP) and probing
   (`probesize`, `analyzeduration`).
3. `cv2.CAP_PROP_BUFFERSIZE` is ignored by the FFmpeg backend; the loop reads frames
   serially while doing `resize`+`imshow`, so a backlog accumulates.
4. The camera's own encoder GOP/buffering (cannot be changed; only measured).

Plan (M1): benchmark backends — OpenCV/FFmpeg with `OPENCV_FFMPEG_CAPTURE_OPTIONS`,
PyAV with low-delay options (`fflags=nobuffer`, `flags=low_delay`, `max_delay=0`,
`reorder_queue_size=0`, decoder `thread_count=1` or slice threads, TCP vs UDP),
ffmpeg subprocess pipe, and NVDEC (`hevc_cuvid`) if available — each with a dedicated
grab thread.

Additional latency benchmark items (owner, 2026-12-21; some are not run yet):
- (a) RTSP over **UDP vs TCP** (`rtsp_transport`).
- (b) Decoder **single thread / slice threads vs the FFmpeg default** (frame threading).
- (c) **Display decoupled from the control loop**: drawing or `imshow` must never sit
  between frame grab and command; the UI reads the latest frame from its own thread.
- (d) **NVDEC** (`hevc_cuvid`) as a measurement only, not a dependency.
- (e) Read-only check whether another RTSP stream exists (e.g. `live/ch00_0` next to the
  verified `live/ch00_1`) with a different latency. Read-only: no commands are sent.

**Windows checklist before latency measurements and races:**
- Wi-Fi adapter power saving off (Device Manager → adapter → Power Management /
  Advanced → power saving mode off).
- Laptop on mains power, Windows power mode "Best performance".
- Close OneDrive and other network-heavy apps (sync, updates, VPN, browsers streaming).
- Disconnect the phone app from the car (only one controller on the car).
- Laptop close to the car.

**Measurement method (no stopwatch):** a "glass-to-glass" tool shows a full-screen
pattern that toggles black/white (and a frame counter as a binary code) on the
laptop screen; the car camera looks at the screen; the tool detects the toggle in the
received stream and records Δt with the host monotonic clock. Repeated 200× gives a
latency distribution (median, p95) per backend. Decoder latency is isolated by
timestamping packet arrival vs. decoded frame output.

If latency stays high, speed is limited by the rule
`v_max ≈ (d_preview − d_margin) / t_latency_p95`, and the controller predicts the
current pose forward using the logged command history (dead-reckoning with the
calibrated bicycle model) — documented as compensation, never a replacement for fresh
frames.

## 6. Perception for unseen, arbitrary-colour tracks

Classical baseline (M2), colour-agnostic by construction:

1. **Self-supervised road model**: when racing, the region directly in front of the
   bumper is road (validated by temporal consistency). Each frame, sample that seed
   region and model road appearance in a robust colour/texture space (e.g. Lab +
   local gradient statistics, Mahalanobis distance). No fixed colour.
2. **Boundary evidence**: contrast-polarity-agnostic edges and ridge filters (lines
   brighter *or* darker than road) on the undistorted bird's-eye (IPM) image.
3. **Geometric fitting**: in the bird's-eye vehicle frame fit left/right boundaries
   (RANSAC polynomial / spline) with a lane-width prior; centerline = midpoint, or
   offset from one boundary when the other is missing.
4. **Temporal tracking**: Kalman filter on (lateral offset, heading, curvature, width)
   propagated with the commanded motion; confidence from inlier ratio, width
   plausibility, innovation and appearance separability.

Neural (M6): lightweight U-Net (MobileNetV3/ ResNet18 encoder) trained on
domain-randomised synthetic renders + a small annotated real set; hybrid fusion of
both in the tracker.

## 7. Web application

FastAPI backend in the same process tree; static frontend (HTML + ES modules, no Node
build), video as MJPEG over HTTP, telemetry over WebSocket. The phone talks only to the
laptop. Movement endpoints require a local session token and are bound to localhost /
the private LAN interface.

## 8. Process model

- Live race: one process, threads for I/O (GIL released in decode/socket/OpenCV), with
  perception optionally in a worker process if profiling shows GIL contention.
- Training/benchmark: separate processes (`multiprocessing`, configurable workers); never
  started automatically during a physical race.
