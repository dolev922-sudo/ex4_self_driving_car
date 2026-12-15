# Technical Review of Candidate Simulators

Assignment item: *"Perform a short technical review on related simulations"* and
*"Find or construct your optimal simulation (as close as possible to the real video and
control nature of the RC mini car)."*

Date: 2026-12-15. Package facts marked (PyPI) were queried from pypi.org JSON in this
session; everything else is from documentation knowledge and must be re-checked when
installing.

## 1. What our problem actually needs

The racing world is a **flat printed mat** (≈1–3 m) seen by a **very low (≈3 cm),
wide-angle (≈120°), distorted, compressed, laggy** camera on a ~6.5 cm car.
The essential simulation features are therefore:

1. Photometrically realistic **ground texture** (the printed track) under correct
   perspective — this dominates the image.
2. Realistic **camera artefacts**: barrel distortion, noise, blur, H.264/H.265 artefacts,
   frame drops, latency.
3. Plausible **small-vehicle dynamics**: kinematic bicycle + steering/throttle
   lag + slip; calibrated asymmetric steering.
4. Thousands of **headless, parallel** episodes for tuning / RL, on Windows, offline.
5. Exact ground truth for labels, lap counting and footprint boundary checks.

Full rigid-body physics (suspension, collisions) is *not* essential.

## 2. Candidates

| Criterion | PyBullet | Donkey Car Sim (Unity) | Unity (custom) | Godot (custom) | Webots | F1TENTH Gym | **Custom "planar-world" sim (proposed)** |
|---|---|---|---|---|---|---|---|
| Similar to micro FPV car | Medium (URDF racecar exists) | High concept (small RC + camera) but 1:16 scale tracks | Any | Any | Good (vehicle library) | 1:10 car, **LiDAR not camera** | Built for it |
| Custom tracks | Yes (meshes/textures) | Limited (fixed scenes; custom needs Unity editor) | Yes (editor) | Yes (editor) | Yes (`.wbt`) | Occupancy maps only | Yes (any image / generated) |
| Camera realism | Low: TinyRenderer/OpenGL, no lens distortion | Good | Very good | Good | Good | none | Ground plane is **exact** projective warp of the real texture; distortion/noise/codec via OpenCV |
| Physics | Full rigid-body | Unity physics | Full | Full | Full (ODE) | Single-track dynamic model | Kinematic/dynamic bicycle (NumPy) |
| Python integration | Native | gym-donkeycar via TCP | ML-Agents / sockets | sockets / GDExtension | Controller API (process-bound) | Native Gym | Native, same process |
| Headless | Yes (DIRECT, CPU render slow) | Partly | Build server | Yes | Yes (`--no-rendering` but camera needs GL) | Yes | Yes |
| Synthetic labels | Seg mask via render buffer | Manual | Custom | Custom | Seg camera | n/a | Same warp applied to label image → pixel-exact |
| Throughput (est.) | 10s–100s FPS w/ camera | ~real-time per instance | high w/ GPU, heavy | medium | ~real-time | 1000s (no camera) | Est. 300–1000+ FPS/core at 320×180 (to be benchmarked in M3) |
| Windows install | **No Windows wheel on PyPI for any 3.2.x release (PyPI)** → needs MSVC Build Tools or conda-forge | Binary download | Unity Hub + license | Small binary | Installer | pip | `pip install` only (numpy, opencv) |
| License | zlib | MIT | Unity personal license | MIT | Apache-2.0 | MIT | Ours (Apache-2.0) |
| Install complexity for "common student" (KISS) | Medium–High on Windows | Medium | High | Medium | Medium | Low | **Low** |
| Sim-to-real suitability | Medium | Medium | High (effort) | Medium | Medium | Low for vision | High for flat tracks; limited for 3D clutter |

## 3. Recommendation (requires owner approval — deviates from "PyBullet preferred")

**Primary simulator: a custom lightweight "planar-world" simulator** in Python:

- Vehicle: calibrated kinematic bicycle (default) with optional dynamic bicycle
  (linear tyre model) for slip; first-order + dead-time actuator models; asymmetric
  steering map identical to the real calibration profile.
- Rendering: every visible surface of a mat world is a plane (floor, track, optional
  walls/backdrop billboards). A plane maps to the image by a **homography**
  H = K [r1 r2 t]; rendering = near-plane clipping + `cv2.warpPerspective` +
  `cv2.remap` for fisheye distortion, followed by exposure, noise, motion blur, JPEG/H.264
  re-encoding, frame drop and a delay line. Labels are rendered by the same warp.
- External 3D view: rendered in the browser with three.js from the same track file
  (no Python 3D dependency).

**PyBullet is kept as an optional backend** (behind the same `Simulator` interface) for
a 3D external view or obstacles, installable via conda-forge or with Build Tools.
It is not on the critical path, which removes a known Windows install risk.

Why not Donkey Sim / Unity: high fidelity, but scale, track customisation and
Windows/Unity tooling cost more than they return for a flat mat; F1TENTH Gym has no camera.

Risks of the proposal: we own the renderer code (≈ a few hundred lines); 3D objects
standing on the mat (cones, other cars) are only approximated by billboards.
Acceptance for M3: side-by-side real vs. simulated frame from the same pose looks
comparable, and perception error statistics on sim vs. real are reported.
