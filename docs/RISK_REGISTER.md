# Risk Register (v0.1)

L = likelihood, I = impact (1–5).

| ID | Risk | L | I | Mitigation | Owner/Milestone |
|---|---|---|---|---|---|
| R1 | Video latency stays ≫ 100 ms (camera encoder bound) | 3 | 5 | Low-delay decoding benchmark; latency-aware speed limit; motion prediction from command history | M1 |
| R2 | UDP control unreliable from our code (owner's failed test) | 3 | 5 | Differential replay of instructor stream; one-factor tests; bind to car interface | M1 |
| R3 | Firmware does not stop on comms loss | 3 | 4 | Test on stand; operator procedure; low speed; physical barrier | M1/M9 |
| R4 | Steering mapping non-linear / trim drift / battery dependent | 4 | 4 | Calibration profile with sweep; re-check before races; closed-loop control tolerant to gain error | M1/M9 |
| R5 | Unseen track colours break perception | 3 | 5 | Colour-agnostic seed model + edges + neural + domain randomisation; test colour suite | M2/M6 |
| R6 | Sim-to-real gap (camera look, dynamics) | 4 | 4 | Calibrated renderer from real frames; dynamics from measured runs; real-video evaluation | M3/M9 |
| R7 | PyBullet Windows install (no PyPI wheel) | 5 | 2 | Custom planar sim as primary; PyBullet optional via conda-forge | M0 decision |
| R8 | Scope explosion (AI, studios) delays mandatory items | 4 | 5 | MoSCoW ordering; classical baseline + physical lap before M6/M7 | all |
| R9 | Phone cannot reach laptop while laptop is on car Wi-Fi | 3 | 3 | USB Wi-Fi dongle / Ethernet / hotspot test; desktop fallback | M8 |
| R10 | Low camera height (3 cm) → short usable preview, poor far resolution | 4 | 4 | Wide FOV use, IPM confidence by distance, lower speeds in curves | M2/M4 |
| R11 | Variable frame timing in recordings | 5 | 2 | Use PTS per frame in CSV | M2 |
| R12 | Battery sag changes speed during races | 4 | 3 | Speed-adaptive control, charge protocol, log race order | M9 |
| R13 | Missing reference videos / track definition | 4 | 4 | Ask owner (Q-list); Git LFS or local `references/` | M0 |
| R14 | Cloud dev container cannot reach car | 5 | 3 | All HIL tools run on Windows laptop; owner runs scripts / remote attach | M1 |
| R15 | GPU/CUDA mismatch on Windows | 2 | 2 | Torch wheel from official index; CPU fallback; env report | M6 |
