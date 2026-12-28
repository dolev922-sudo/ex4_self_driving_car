"""Live control session: plant -> perception -> controller / manual -> safety -> plant.

One control thread; everything the UI needs is published to latest-value slots (no
queues on the live path, D-005). UI actions call thread-safe methods. Every command goes
through the safety supervisor; faults latch and need an explicit acknowledge (SR-08).
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from dataclasses import dataclass, field, replace
from pathlib import Path

import cv2
import numpy as np

from racelab.controllers.base import ControllerParams, NominalModel
from racelab.controllers.classical import CONTROLLERS
from racelab.controllers.pure_pursuit import speed_percent, wheel_percent
from racelab.core.clock import now
from racelab.core.latest import LatestValue
from racelab.core.types import ApprovedCommand, Command
from racelab.perception.classical import ClassicalLaneDetector, DetectorParams
from racelab.recording.overlay import draw_overlay
from racelab.safety.supervisor import SafetyLimits, SafetyState, SafetySupervisor

MANUAL_TIMEOUT_S = 0.3   # a joystick value older than this counts as "released"
SURFACE_REF_FRAMES = 10


def surface_chroma(image: np.ndarray) -> np.ndarray:
    """Median colour (Lab a, b around 0; no brightness) of the patch right in front of the car."""
    h, w = image.shape[:2]
    patch = image[int(0.80 * h):int(0.97 * h), int(0.25 * w):int(0.75 * w)]
    lab = cv2.cvtColor(cv2.resize(patch, (64, 16), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2LAB)
    return np.median(lab.reshape(-1, 3)[:, 1:].astype(float), axis=0) - 128.0


def surface_light(image: np.ndarray) -> float:
    """Median brightness (Lab L, 0-255) of the same patch."""
    h, w = image.shape[:2]
    patch = image[int(0.80 * h):int(0.97 * h), int(0.25 * w):int(0.75 * w)]
    lab = cv2.cvtColor(cv2.resize(patch, (64, 16), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2LAB)
    return float(np.median(lab[:, :, 0]))


@dataclass
class SessionConfig:
    max_throttle: float = 0.3          # car default (SafetyLimits); sim may raise it
    max_frame_age_s: float = 0.5
    # autonomous mode: latched FAULT (acknowledge + Start needed) once the path is really lost, so a
    # car put back by hand never drives off by itself (run 20261223_174356). 0 = off.
    lost_stop_s: float = 0.5           # controller status "lost" (it already asks for throttle 0) this long
    blind_stop_s: float = 1.5          # no valid lane estimate this long, whatever the controller does
    # > 0: this long instead of blind_stop_s while the controller is finishing a turn ("corner") AND
    # the surface check below confirms the car is still on its start surface. In a U-turn the dashes
    # came back into view just as the 1.5 s stop fired (run 20261224_141414).
    blind_corner_stop_s: float = 0.0
    # > 0: this long instead of blind_corner_stop_s while the floor shows that the car really keeps
    # turning to the side it steers to. A slow car was stopped in the middle of a U-turn, still on the
    # road (run 20261224_175653). Ends after blind_turn_max_deg, so it cannot circle.
    blind_turning_stop_s: float = 0.0
    blind_turn_min_deg: float = 10.0   # at least this much in the last second
    blind_turn_max_deg: float = 120.0  # since the lane was last seen
    seen_again_s: float = 0.3          # both timers only restart after a lane seen this long: single
                                       # valid frames kept a car on the floor going (run 20261223_180515)
    # latched FAULT when the surface right in front of the car stops looking like the one it started
    # on (lifted by hand, or on the floor), this long; 0 = off. A lifted car stayed ARMED for 2.5 s
    # because the ceiling gave a "valid" lane (run 20261223_190054). Colour is learned at each start.
    surface_stop_s: float = 0.0
    surface_change: float = 0.6        # chroma distance / chroma of the start surface
    surface_min_chroma: float = 15.0   # greyer start surface: cannot tell by colour
    # > 0: on such a grey/white start surface compare the brightness instead: changed when it falls
    # below this fraction of the start surface (white mat on a grey floor). 0 = the check stays off there.
    surface_light_min: float = 0.0
    video_latency_estimate_s: float = 0.15   # MEASURED g2g median ≈ 0.148 s (PyAV, 2026-12-17)
    throttle_dead_zone: float | None = None  # override of the controller model (KI-38: floor >> 0.08)
    road_width_m: float | None = None        # detector road/lane width for this mat (default 0.14, class mat)
    auto_width: bool = False                 # measure the width at each start (fallback: road_width_m)
    controller_overrides: dict = field(default_factory=dict)  # ControllerParams fields (live tuning)
    detector_overrides: dict = field(default_factory=dict)    # DetectorParams scalar fields (per mat)
    jpeg_quality: int = 75
    realtime: bool = True              # sim: pace to wall clock
    record: bool = True                # per-race directory while ARMED (FR-09/FR-24)
    record_video: bool = True
    races_dir: str | None = None       # default recordings/races
    vehicle: dict | None = None        # VehicleParams fields (profile) -> the controller model (R1-P2)
    profile: dict | None = None        # effective experiment profile, saved with every race
    drive_mode: str = "normal"         # chosen drive mode (see LiveSession.add_drive_modes), saved with every race


# Active racing pipeline (D-047, 2026-12-22): classical perception, Pure Pursuit (primary) and PID
# (comparison). The M6 neural/hybrid detectors, the M7 learned controller and MPC stay in the
# repository (scripts, tests) but are frozen: the live session refuses them and never loads a model.
PERCEPTION_MODES = ("classical",)
ACTIVE_CONTROLLERS = ("pure_pursuit", "pid")
FROZEN = {"hybrid": "M6 perception AI", "neural": "M6 perception AI",
          "learned": "M7 driving AI", "mpc": "MPC"}


class FrozenFeature(RuntimeError):
    """A frozen option (D-047) was requested on the live path."""


def _check_not_frozen(name: str) -> None:
    if name in FROZEN:
        raise FrozenFeature(f"{name} ({FROZEN[name]}) is frozen until the classical system completes "
                            "physical laps (D-047)")


class LiveSession:
    def __init__(self, plant, config: SessionConfig | None = None,
                 command_slot: LatestValue[ApprovedCommand] | None = None,
                 controller: str = "pure_pursuit", controller_specs: dict | None = None) -> None:
        self.plant = plant
        self.cfg = config or SessionConfig()
        self.slot = command_slot if command_slot is not None else LatestValue()
        self.supervisor = SafetySupervisor(self.slot, SafetyLimits(max_throttle=self.cfg.max_throttle,
                                                                   max_frame_age_s=self.cfg.max_frame_age_s))
        self._width_cal_reported = None
        self.detector = ClassicalLaneDetector(plant.camera, self._det_params())
        self.perception = "classical"
        self._segmenter = None
        self.specs = controller_specs or {}
        self.recorder = None
        self.last_race: dict | None = None
        self.mode = "auto"
        self._lock = threading.Lock()
        self._plant_lock = threading.Lock()
        self._manual = (Command.stop(), -1e9)
        self.controller = self._make_controller(controller)
        self._drive_modes: dict[str, dict] = {}
        self.add_drive_modes({})
        self.jpeg: LatestValue[bytes] = LatestValue()
        self.telemetry: LatestValue[dict] = LatestValue()
        self._stop_evt = threading.Event()
        self._reset_detector = threading.Event()
        self._thread = threading.Thread(target=self._run, name="live-control", daemon=True)
        self.loop_hz = 0.0
        self._last_frame_wall: float | None = None
        self._lost_t0: float | None = None
        self._blind_t0: float | None = None
        self._blind_turned0: float | None = None
        self._turned: deque = deque(maxlen=90)            # (time, measured heading) of the last ~2-3 s
        self._seen_t0: float | None = None
        self._surf_ref: list | np.ndarray = []
        self._light_ref: list | float = []
        self._surf_t0: float | None = None

    # ------------------------------------------------------------------ setup
    def _det_params(self) -> DetectorParams:
        w = self.cfg.road_width_m
        dp = DetectorParams(work_width=640) if w is None else DetectorParams(
            work_width=640, road_width_init_m=w, road_width_range_m=(0.7 * w, 1.5 * w))
        dp.auto_width = bool(self.cfg.auto_width)
        for k, v in self.cfg.detector_overrides.items():
            cur = getattr(dp, k, None)
            if not isinstance(cur, (bool, int, float)):
                raise ValueError(f"unknown or non-scalar detector parameter: {k}")
            setattr(dp, k, type(cur)(v))
        return dp

    def controller_names(self) -> list[str]:
        """Active controllers only (D-047): Pure Pursuit and PID."""
        return [n for n in ACTIVE_CONTROLLERS if n in CONTROLLERS]

    def _make_controller(self, name: str):
        _check_not_frozen(name)
        if name not in self.controller_names():
            raise ValueError(name)
        spec = self.specs.get(name, {})
        cp = ControllerParams(**spec.get("params", {}))
        cp.video_latency_s = self.cfg.video_latency_estimate_s
        for k, v in self.cfg.controller_overrides.items():
            if not hasattr(cp, k) or k == "model":
                raise ValueError(f"unknown controller parameter: {k}")
            setattr(cp, k, type(getattr(cp, k))(v))
        ahead = self.plant.camera.camera_ahead_of_rear_axle_m
        if self.cfg.vehicle:
            from racelab.simulation.vehicle import VehicleParams
            cp.model = NominalModel.from_vehicle(VehicleParams(**self.cfg.vehicle), ahead)
        else:
            cp.model = NominalModel(camera_ahead_m=ahead)
        if self.cfg.throttle_dead_zone is not None:
            cp.model.throttle_dead_zone = float(self.cfg.throttle_dead_zone)
        from racelab.benchmark.run import GAINS
        return CONTROLLERS[name](cp, GAINS[name](**spec.get("gains", {})))

    def start(self) -> "LiveSession":
        self.plant.start()
        self._thread.start()
        return self

    def close(self) -> None:
        self.supervisor.disarm("session closed")
        self._stop_evt.set()
        self._thread.join(timeout=2.0)
        if self.recorder is not None:
            self.recorder.close({"end_state": "SESSION_CLOSED"})
            self.recorder = None
        self.plant.close()

    # ------------------------------------------------------------------ UI actions
    def arm(self) -> None:
        """Arm only with live video: arming before the first frame would latch a
        stale-frame fault immediately, so it is refused with a clear reason instead."""
        if self._last_frame_wall is None or now() - self._last_frame_wall > self.cfg.max_frame_age_s:
            raise RuntimeError("no recent camera frame - check the video stream before starting")
        self.controller.reset()
        # Re-learn the road colour from the patch in front of the car at every Start: a model
        # seeded earlier (e.g. while the car sat on the floor) otherwise never re-seeds,
        # because the seed must agree with the old model (seen on the real car 2026-12-21).
        self._reset_detector.set()
        self.supervisor.arm(authorized=True, reason="ui start")

    def disarm(self) -> None:
        self.supervisor.disarm("ui stop")

    def estop(self) -> None:
        self.supervisor.estop("ui e-stop")

    def acknowledge(self) -> None:
        self.supervisor.acknowledge("ui acknowledge")

    def set_mode(self, mode: str) -> None:
        if mode not in ("auto", "manual"):
            raise ValueError(mode)
        with self._lock:
            self.mode = mode
            self._manual = (Command.stop(), -1e9)
            self.controller.reset()

    def set_controller(self, name: str) -> None:
        _check_not_frozen(name)
        if name not in self.controller_names():
            raise ValueError(name)
        if self.supervisor.state == SafetyState.ARMED:
            raise RuntimeError("stop the car before switching controllers")
        with self._lock:
            self.controller = self._make_controller(name)

    def add_drive_modes(self, modes: dict[str, dict]) -> None:
        """Modes to choose from besides "normal" (the start settings): name -> {"controller_overrides",
        "max_throttle", "profile"}."""
        normal = {k: getattr(self.cfg, k) for k in ("controller_overrides", "max_throttle", "profile")}
        self._drive_modes = {"normal": normal, **modes}

    def drive_modes(self) -> list[str]:
        return list(self._drive_modes)

    def set_drive_mode(self, name: str) -> None:
        if name not in self._drive_modes:
            raise ValueError(name)
        if self.supervisor.state == SafetyState.ARMED:
            raise RuntimeError("stop the car before switching the drive mode")
        with self._lock:
            old = {k: getattr(self.cfg, k) for k in self._drive_modes[name]}
            for k, v in self._drive_modes[name].items():
                setattr(self.cfg, k, v)
            try:
                self.controller = self._make_controller(self.controller.name)
            except Exception:
                for k, v in old.items():
                    setattr(self.cfg, k, v)
                raise
            self.supervisor.limits = replace(self.supervisor.limits, max_throttle=self.cfg.max_throttle)
            self.cfg.drive_mode = name

    def set_perception(self, mode: str) -> None:
        """classical only on the live path (D-047; hybrid/neural are frozen and never loaded)."""
        _check_not_frozen(mode)
        if mode not in PERCEPTION_MODES:
            raise ValueError(mode)
        if self.supervisor.state == SafetyState.ARMED:
            raise RuntimeError("stop the car before switching perception")
        det = ClassicalLaneDetector(self.plant.camera, self._det_params())
        with self._lock:
            self.detector = det
            self.perception = mode

    def joystick(self, steering: float, throttle: float) -> None:
        c = Command(float(np.clip(steering, -1, 1)), float(np.clip(throttle, 0, 1)))
        with self._lock:
            self._manual = (c, now())

    def reset_plant(self, new_track: bool = False, random_style: bool | None = None) -> None:
        if self.supervisor.state == SafetyState.ARMED:
            raise RuntimeError("stop the car before resetting")
        with self._plant_lock, self._lock:
            self.plant.reset(new_track=new_track, random_style=random_style)
            self.controller.reset()

    # ------------------------------------------------------------------ loop
    def _run(self) -> None:
        cmd = Command.stop()
        last_idx = -1
        est = None
        out = None
        t_prev = time.perf_counter()
        period = getattr(self.plant, "period", 0.05)
        while not self._stop_evt.is_set():
            t_loop = time.perf_counter()
            with self._plant_lock:           # UI actions never wait for a camera frame
                obs = self.plant.tick(cmd)
                t = self.plant.now()
                info = self.plant.info()
            with self._lock:
                mode, manual = self.mode, self._manual
                ctrl = self.controller
            perc_ms = ctrl_ms = 0.0
            if obs is not None and obs.index != last_idx:
                last_idx = obs.index
                self._last_frame_wall = now()
                t0 = time.perf_counter()
                if self._reset_detector.is_set():
                    self._reset_detector.clear()
                    self.detector.reset()
                est = self.detector.detect(obs.image)
                t1 = time.perf_counter()
                perc_ms = 1000 * (t1 - t0)
                age_est = (t - obs.t_receive) + self.cfg.video_latency_estimate_s
                out = ctrl.step(est.center_xz[:, 0], est.center_xz[:, 1],
                                est.confidence if est.valid else 0.0, t, frame_age_s=age_est,
                                turn_hint=getattr(est, "turn_hint", None),
                                centre_line=getattr(est, "centre_line", None),
                                road_width=getattr(est, "road_width_m", None),
                                road_grid=getattr(est, "road_grid", None),
                                **(est.controller_extra() if hasattr(est, "controller_extra") else {}))
                ctrl_ms = 1000 * (time.perf_counter() - t1)
            if mode == "manual":
                mc, mt = manual
                request = mc if now() - mt <= MANUAL_TIMEOUT_S else Command(mc.steering, 0.0)
            else:
                request = out.command if out is not None else Command.stop()
            frame_age = None if obs is None else t - obs.t_receive
            self._check_path_lost(mode, est, out, t)
            self._check_surface(mode, obs, t)
            ac = self.supervisor.process(request, frame_age_s=frame_age)
            cmd = ac.command
            na = getattr(ctrl, "note_applied", None)
            if na is not None:             # history = transmitted commands (R1-P3)
                na(t, cmd)
            self._update_recorder(mode, info)
            if obs is not None and est is not None:
                self._publish(obs, est, cmd, mode, info, perc_ms, ctrl_ms, frame_age)
            dt = time.perf_counter() - t_prev
            t_prev = time.perf_counter()
            self.loop_hz = 0.9 * self.loop_hz + 0.1 * (1.0 / dt if dt > 0 else 0.0)
            if getattr(self.plant, "kind", "") == "sim" and self.cfg.realtime:
                rest = period - (time.perf_counter() - t_loop)
                if rest > 0:
                    time.sleep(rest)

    def _check_path_lost(self, mode: str, est, out, t: float) -> None:
        """Latch a FAULT when the car drives itself and the path stays lost (no auto-resume)."""
        if mode != "auto" or self.supervisor.state != SafetyState.ARMED:
            self._lost_t0 = self._blind_t0 = self._seen_t0 = None
            self._turned.clear()
            return
        lost = out is None or out.status == "lost"
        blind = est is None or not est.valid
        c = self.cfg
        if lost or blind:
            self._seen_t0 = None
        elif self._seen_t0 is None:
            self._seen_t0 = t
        if self._seen_t0 is not None and t - self._seen_t0 >= c.seen_again_s:
            self._lost_t0 = self._blind_t0 = None
        if lost and self._lost_t0 is None:
            self._lost_t0 = t
        turned = getattr(est, "turned_rad", None)
        if turned is None:
            self._turned.clear()
        else:
            self._turned.append((t, float(turned)))
        if blind and self._blind_t0 is None:
            self._blind_t0 = t
            self._blind_turned0 = turned
        if c.lost_stop_s > 0 and lost and t - self._lost_t0 >= c.lost_stop_s:
            self.supervisor.fault(f"path lost for {t - self._lost_t0:.1f} s")
            return
        limit = c.blind_stop_s
        if out is not None and out.status in ("corner", "memory") and self._on_start_surface():
            limit = max(limit, c.blind_corner_stop_s)
            if c.blind_turning_stop_s > limit and self._still_turning(out, t):
                limit = c.blind_turning_stop_s
        if c.blind_stop_s > 0 and blind and t - self._blind_t0 >= limit:
            self.supervisor.fault(f"no valid lane for {t - self._blind_t0:.1f} s")

    def _still_turning(self, out, t: float) -> bool:
        """The measured motion shows the car turning to the side it steers to, and not yet too far."""
        c = self.cfg
        cmd = getattr(out, "command", None)
        q = [r for u, r in self._turned if t - u <= 1.0]
        if cmd is None or cmd.steering == 0 or self._blind_turned0 is None or not self._turned or \
                t - self._turned[0][0] < 1.0:
            return False
        side = 1.0 if cmd.steering > 0 else -1.0
        return (side * (q[-1] - q[0]) >= math.radians(c.blind_turn_min_deg)
                and abs(q[-1] - self._blind_turned0) <= math.radians(c.blind_turn_max_deg))

    def _on_start_surface(self) -> bool:
        """True only when the surface check is on, can tell (coloured mat) and sees no change."""
        return (self.cfg.surface_stop_s > 0 and isinstance(self._surf_ref, np.ndarray)
                and (float(np.hypot(*self._surf_ref)) >= self.cfg.surface_min_chroma
                     or self.cfg.surface_light_min > 0) and self._surf_t0 is None)

    def _check_surface(self, mode: str, obs, t: float) -> None:
        """Latch a FAULT when the car, driving itself, is no longer on the surface it started on."""
        c = self.cfg
        if c.surface_stop_s <= 0 or mode != "auto" or self.supervisor.state != SafetyState.ARMED:
            self._surf_ref, self._light_ref, self._surf_t0 = [], [], None
            return
        if obs is None or obs.image is None:
            return
        ab = surface_chroma(obs.image)
        if isinstance(self._surf_ref, list):
            self._surf_ref.append(ab)
            self._light_ref.append(surface_light(obs.image))
            if len(self._surf_ref) >= SURFACE_REF_FRAMES:
                self._surf_ref = np.median(self._surf_ref, axis=0)
                self._light_ref = float(np.median(self._light_ref))
            return
        chroma = float(np.hypot(*self._surf_ref))
        if chroma >= c.surface_min_chroma:
            changed = float(np.hypot(*(ab - self._surf_ref))) > c.surface_change * chroma
        else:
            changed = c.surface_light_min > 0 and surface_light(obs.image) < c.surface_light_min * self._light_ref
        if not changed:
            self._surf_t0 = None
            return
        if self._surf_t0 is None:
            self._surf_t0 = t
        elif t - self._surf_t0 >= c.surface_stop_s:
            self.supervisor.fault(f"not on the start surface for {t - self._surf_t0:.1f} s (lifted or off the mat)")

    # ------------------------------------------------------------------ recording
    def _update_recorder(self, mode: str, info: dict) -> None:
        armed = self.supervisor.state == SafetyState.ARMED
        if armed and self.recorder is None and self.cfg.record:
            from racelab.live.recorder import RACES_DIR, RaceRecorder
            meta = {"plant": getattr(self.plant, "kind", "?"), "controller": self.controller.name,
                    "controller_spec": self.specs.get(self.controller.name, {}), "perception": self.perception,
                    "mode": mode, "session": {k: v for k, v in vars(self.cfg).items()},
                    "camera": vars(self.plant.camera) if hasattr(self.plant.camera, "__dict__") else str(self.plant.camera),
                    "plant_info": {k: v for k, v in info.items() if k not in ("lap_times",)}}
            self.recorder = RaceRecorder(meta, Path(self.cfg.races_dir) if self.cfg.races_dir else RACES_DIR,
                                         fps=getattr(self.plant, "fps", 20.0), video=self.cfg.record_video)
        elif not armed and self.recorder is not None:
            rec, self.recorder = self.recorder, None
            result = {"end_state": self.supervisor.state.value, "fault_reason": self.supervisor.fault_reason,
                      "laps": info.get("laps"), "lap_times": info.get("lap_times"),
                      "departures": info.get("departures")}
            self.last_race = {"id": rec.dir.name, **result}
            threading.Thread(target=rec.close, args=(result,), daemon=True).start()

    def _publish(self, obs, est, cmd, mode, info, perc_ms, ctrl_ms, frame_age) -> None:
        st = self.supervisor.state
        img = draw_overlay(obs.image, est.center_px, wheel_percent(cmd), speed_percent(cmd),
                           est.confidence, est.valid, est.left_px, est.right_px,
                           info=f"{mode.upper()} {self.controller.name} {st.value}")
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.cfg.jpeg_quality])
        if ok:
            self.jpeg.publish(buf.tobytes())
        tel = {
            "t": round(self.plant.now(), 3), "plant": getattr(self.plant, "kind", "?"),
            "state": st.value, "fault_reason": self.supervisor.fault_reason, "mode": mode,
            "controller": self.controller.name, "steering": round(cmd.steering, 3),
            "throttle": round(cmd.throttle, 3), "wheel_pct": round(wheel_percent(cmd), 1),
            "speed_pct": round(speed_percent(cmd), 1), "confidence": round(float(est.confidence), 3),
            "valid": bool(est.valid), "frame_index": obs.index,
            "frame_age_ms": None if frame_age is None else round(1000 * frame_age, 1),
            "perception_ms": round(perc_ms, 2), "control_ms": round(ctrl_ms, 2),
            "loop_hz": round(self.loop_hz, 1), "max_throttle": self.cfg.max_throttle, "drive_mode": self.cfg.drive_mode,
            "track_state": self.controller.track_state() if hasattr(self.controller, "track_state") else None,
            "perception": self.perception, "recording": None if self.recorder is None else self.recorder.dir.name,
            "last_race": self.last_race, **info,
            **self._width_telemetry(est),
        }
        self.telemetry.publish(tel)
        rec = self.recorder
        if rec is not None:
            rec.add(self.plant.now(), obs.index, obs.image, img, tel)

    def _width_telemetry(self, est) -> dict:
        w = getattr(est, "road_width_m", None)
        cal = getattr(self.detector, "width_calibration", None)
        if not getattr(getattr(self.detector, "p", None), "auto_width", False):
            src = "fixed"
        elif cal is None:
            src = "measuring"
        else:
            src = "auto" if cal.get("ok") else "auto failed - default"
        if cal is not None and cal is not self._width_cal_reported:
            self._width_cal_reported = cal
            msg = (f"road width measured: {100 * cal['width_m']:.1f} cm (model units), spread {cal['spread']:.2f}"
                   if cal.get("ok") else f"road width measurement inconsistent ({cal}); using the default")
            print(msg, flush=True)
        return {"road_width_cm": None if w is None else round(100 * float(w), 1), "road_width_src": src}

    def status(self) -> dict:
        return self.telemetry.get() or {"state": self.supervisor.state.value, "mode": self.mode,
                                        "controller": self.controller.name, "perception": self.perception}
