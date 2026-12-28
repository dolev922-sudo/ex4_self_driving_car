"""Draw & Drive session: overhead pose -> path follower -> stop rules -> safety supervisor.

Beside ``LiveSession`` and with the same outer methods, so the web app can run either one (never
both: one commander, D-066). One control thread; pictures for the page are made in a second
thread from latest-value slots, so drawing them never delays a command. Every problem ends in a
latched FAULT that needs Acknowledge and a new Go (no auto-resume).
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from dataclasses import asdict, dataclass
from pathlib import Path

import cv2
import numpy as np

from racelab.controllers.base import NominalModel
from racelab.controllers.path_follower import FollowerParams, PathFollower
from racelab.controllers.pure_pursuit import speed_percent, wheel_percent
from racelab.core.clock import now
from racelab.core.latest import LatestValue
from racelab.core.types import ApprovedCommand, Command
from racelab.drawdrive.check import RED, check_path
from racelab.drawdrive.limits import CarLimits
from racelab.drawdrive.path import PathPlan, Pose
from racelab.drawdrive.preview import preview
from racelab.overhead.floor import MovedCheck
from racelab.overhead.markers import MarkerLayout
from racelab.overhead.tracker import MarkerTracker, PoseTrack
from racelab.perception.fpv_guard import FpvGuard
from racelab.safety.supervisor import SafetyLimits, SafetyState, SafetySupervisor

VIEW_PAD_M = 0.05           # floor shown around the drive area, as on the page
VIEW_WIDTH = 960


@dataclass
class DrawSessionConfig:
    """Stop limits from design section 8 (all ASSUMPTION until E4)."""

    max_throttle: float = 0.5
    latency_s: float = 0.15             # overhead camera: picture taken -> in memory (measured in E2)
    fpv_latency_s: float = 0.15
    pose_missing_s: float = 0.30
    off_path_m: float = 0.040
    off_path_s: float = 0.3
    stuck_s: float = 1.0
    stuck_move_m: float = 0.010
    camera_shift_mm: float = 5.0
    camera_frames: int = 3
    markers_unseen: int = 12            # checks in a row without any corner marker (~0.4 s)
    fpv_frames: int = 3
    fpv_missing_s: float = 0.5
    edge_stop_m: float = 0.010          # stop this far before the body reaches the edge (plans keep 20 mm)
    stop_margin_s: float = 0.42         # reaction time used for "will leave the area"
    page_timeout_s: float = 2.5
    require_page: bool = True           # a drive needs an open, answering page
    settle_s: float = 1.0               # standing after the end before DISARMED
    realtime: bool = True
    record: bool = True
    record_video: bool = True
    races_dir: str | None = None
    view_fps: float = 15.0


class DriveRefused(RuntimeError):
    """Go was pressed but the drive must not start; the message says why."""


@dataclass
class _Drive:
    """One drive from Go to its end."""

    plan: PathPlan
    follower: PathFollower
    t0: float
    limit_s: float
    s: float = 0.0
    offset: float = 0.0
    max_offset: float = 0.0
    done_t: float | None = None
    off_t0: float | None = None
    push_t0: float | None = None


class DrawSession:
    kind = "draw"

    def __init__(self, plant, car: CarLimits | None = None, config: DrawSessionConfig | None = None,
                 command_slot: LatestValue[ApprovedCommand] | None = None,
                 follower_params: FollowerParams | None = None, layout: MarkerLayout | None = None) -> None:
        self.plant, self.car = plant, car or CarLimits.load()
        self.cfg = config or DrawSessionConfig()
        self.area = plant.area
        self.layout = layout or MarkerLayout()
        self.slot = command_slot if command_slot is not None else LatestValue()
        self.supervisor = SafetySupervisor(self.slot, SafetyLimits(max_throttle=self.cfg.max_throttle, max_frame_age_s=0.5))
        self.floor = plant.calibrate()
        self.tracker = MarkerTracker(self.floor, self.layout)
        self.track = PoseTrack()
        self.moved = MovedCheck(self.floor, self.area, self.layout)
        vp = self.car.vehicle
        self.guard = FpvGuard(plant.camera, vp.length - vp.rear_overhang)
        self.model = NominalModel.from_vehicle(vp, 0.0)
        self.fp = follower_params or FollowerParams(steer_lag_s=vp.steer_tau, actuator_latency_s=vp.actuator_latency)
        self.mode, self.controller_name = "path", "path_follower"
        self.jpeg: LatestValue[bytes] = LatestValue()
        self.fpv_jpeg: LatestValue[bytes] = LatestValue()
        self.telemetry: LatestValue[dict] = LatestValue()
        self._view: LatestValue[tuple] = LatestValue()
        self._drive: _Drive | None = None
        self.last_drive: dict | None = None
        self.recorder = None
        self._lock = threading.RLock()                  # drive state, plant placement
        self._pages: dict[int, float] = {}
        self._cmd = Command.stop()
        self._idx = self._fpv_idx = -1
        self._thumb: np.ndarray | None = None
        self._t_fpv: float | None = None
        self._ahead: deque = deque(maxlen=90)           # (t, x, y) of the last ~3 s, for "stuck"
        self._shift_n = self._block_n = 0
        self._log: list[tuple] = []
        self.loop_hz, self.step_ms = 0.0, 0.0
        self._stop_evt = threading.Event()
        self._thread = threading.Thread(target=self._run, name="draw-control", daemon=True)
        self._viewer = threading.Thread(target=self._run_view, name="draw-view", daemon=True)

    # ------------------------------------------------------------------ life cycle
    def start(self) -> "DrawSession":
        self.plant.start()
        self._thread.start()
        self._viewer.start()
        return self

    def close(self) -> None:
        self.supervisor.disarm("session closed")
        self._stop_evt.set()
        for th in (self._thread, self._viewer):
            if th.is_alive():
                th.join(timeout=2.0)
        self._end_drive("SESSION_CLOSED")
        self.plant.close()

    # ------------------------------------------------------------------ what LiveSession also offers
    def controller_names(self) -> list[str]:
        return []

    def arm(self) -> None:
        raise RuntimeError("draw a path and press Go")

    def disarm(self) -> None:
        self.supervisor.disarm("ui stop")

    def estop(self) -> None:
        self.supervisor.estop("ui e-stop")

    def acknowledge(self) -> None:
        self.supervisor.acknowledge("ui acknowledge")

    def joystick(self, steering: float, throttle: float) -> None:
        """No manual driving in this mode."""

    def _not_here(self, *_, **__) -> None:
        raise RuntimeError("not available in the Draw & Drive session")

    set_mode = set_controller = set_perception = reset_plant = _not_here

    # ------------------------------------------------------------------ pages
    def page_alive(self, key: int) -> None:
        with self._lock:
            self._pages[key] = now()

    def page_closed(self, key: int) -> None:
        with self._lock:
            known = self._pages.pop(key, None) is not None
            if known and not self._pages and self.cfg.require_page and self.supervisor.state == SafetyState.ARMED:
                self.supervisor.fault("the page was closed")

    def _page_ok(self) -> bool:
        with self._lock:
            return not self.cfg.require_page or any(now() - t <= self.cfg.page_timeout_s for t in self._pages.values())

    # ------------------------------------------------------------------ actions
    def rest_pose(self) -> Pose | None:
        """Where the standing car is, or None while it is not seen or still moves."""
        with self._lock:
            m, t_seen = self.track.rest_pose(), self.track.t_arrival
            if m is None or t_seen is None or self.plant.now() - t_seen > self.cfg.pose_missing_s:
                return None
            if len(self.track.hist) < 6 or self.track.speed() > 0.025:
                return None
            return Pose(m.x, m.y, m.yaw)

    def go(self, points: np.ndarray, v_cap: float | None = None) -> dict:
        """Check the path once more from where the car really is, then start."""
        st = self.supervisor.state
        if st != SafetyState.DISARMED:
            raise DriveRefused("the car is already driving" if st == SafetyState.ARMED else "acknowledge the stop first")
        if not self._page_ok():
            raise DriveRefused("no page is connected")
        start = self.rest_pose()
        if start is None:
            raise DriveRefused("the overhead camera does not see the car standing still")
        if self._t_fpv is None or self.plant.now() - self._t_fpv > self.cfg.fpv_missing_s:
            raise DriveRefused("no picture from the car's own camera")
        if self._shift_n >= self.cfg.camera_frames or self.moved.unseen >= self.cfg.markers_unseen:
            raise DriveRefused("the overhead camera moved: calibrate again")
        plan = PathPlan(np.asarray(points, float))
        rep = check_path(plan, self.car, start, self.area, self.car.params.v_cap_mps if v_cap is None else v_cap)
        if rep.verdict_level < RED:
            preview(rep, self.car, start, self.area)
        if rep.verdict_level >= RED:
            why = next((c.message for c in rep.checks if not c.ok and c.severity == "error"), "the car cannot drive this path")
            raise DriveRefused(why)
        with self._lock:
            again = self.rest_pose()                    # the check took a moment
            if again is None or math.hypot(again.x - start.x, again.y - start.y) > 0.01:
                raise DriveRefused("the car moved while the path was checked")
            self.guard.reset()
            self._shift_n = self._block_n = self.moved.unseen = 0
            self._ahead.clear()
            self._log = []
            fol = PathFollower(plan.xy, plan.s, plan.heading, plan.curvature, rep.speed, self.model, self.fp,
                               v_start=self.car.params.v_min_mps)
            self._drive = _Drive(plan, fol, self.plant.now(), 2.5 * rep.time_s + 4.0)
            self.last_drive = None
            self.supervisor.arm(authorized=True, reason="ui go")
        return {"state": self.supervisor.state.value, "verdict": rep.verdict, "time_s": round(rep.time_s, 1)}

    def place(self, x: float, y: float, yaw: float) -> None:
        """Simulator only: put the car somewhere, like picking it up by hand."""
        if self.plant.kind != "sim":
            raise RuntimeError("move the real car by hand")
        with self._lock:
            if self.supervisor.state == SafetyState.ARMED:
                raise RuntimeError("stop the car before moving it")
            self.plant.place(x, y, yaw)

    def set_fault(self, name: str) -> None:
        """Simulator only: make something go wrong, to see the car stop."""
        if self.plant.kind != "sim":
            raise RuntimeError("only in the simulator")
        at = None
        with self._lock:
            if name == "obstacle":
                d, m = self._drive, self.track.last
                if d is not None:                       # on the path, 25 cm ahead of the car
                    p = d.plan.pose_at(min(d.plan.length, d.s + 0.25))
                    at = (p.x, p.y)
                elif m is not None:
                    at = (m.x + 0.25 * math.cos(m.yaw), m.y + 0.25 * math.sin(m.yaw))
            self.plant.set_fault(name, at)

    # ------------------------------------------------------------------ control thread
    def _run(self) -> None:
        t_prev = time.perf_counter()
        while not self._stop_evt.is_set():
            t0 = time.perf_counter()
            self.cycle()
            t1 = time.perf_counter()
            self.loop_hz += 0.1 * (1.0 / max(1e-6, t1 - t_prev) - self.loop_hz)
            t_prev = t1
            if self.plant.kind == "sim" and self.cfg.realtime:
                rest = self.plant.period - (time.perf_counter() - t0)
                if rest > 0:
                    time.sleep(rest)

    def cycle(self) -> None:
        """One control step. Tests and batches call this directly, without threads."""
        with self._lock:
            obs = self.plant.tick(self._cmd)
            t0 = time.perf_counter()
            t = self.plant.now()
            jumped = self._see_overhead(obs.overhead)
            self._see_fpv(obs.fpv)
            armed = self.supervisor.state == SafetyState.ARMED
            request = Command.stop()
            if armed and self._drive is not None:
                request = self._step_drive(self._drive, t, jumped)
            seen = self.track.t_arrival
            ac = self.supervisor.process(request, frame_age_s=None if seen is None else t - seen)
            self._cmd = ac.command
            d = self._drive
            if d is not None:
                d.follower.note_applied(t, ac.command)
                self._record(obs, t)
                if self.supervisor.state != SafetyState.ARMED:
                    self._end_drive(self.supervisor.state.value)
            self.step_ms += 0.1 * (1000 * (time.perf_counter() - t0) - self.step_ms)
            self._view.publish((obs.overhead, obs.fpv))
            self.telemetry.publish(self._telemetry(t))

    def _see_overhead(self, f) -> bool:
        if f is None or f.index == self._idx:
            return False
        self._idx = f.index
        thumb = f.image[::24, ::24, 1]
        if self._thumb is not None and np.array_equal(thumb, self._thumb):
            return False                                # the same picture again: not news about the car
        self._thumb = thumb.copy()
        gray = cv2.cvtColor(f.image, cv2.COLOR_BGR2GRAY)
        d = self.moved.update(gray)
        if d is not None:
            self._shift_n = self._shift_n + 1 if d > self.cfg.camera_shift_mm else 0
        m = self.tracker.track(gray, f.t_receive - self.cfg.latency_s)
        if m is None:
            return False
        got = self.track.add(m, f.t_receive)
        if got != "rejected":
            self._ahead.append((m.t, m.x, m.y))
        return got == "jumped"

    def _see_fpv(self, f) -> None:
        if f is None or f.index == self._fpv_idx:
            return
        self._fpv_idx, self._t_fpv = f.index, f.t_receive
        d = self._drive
        m = self.track.last
        if d is None or m is None:
            self._block_n = 0
            return
        x, y, yaw = d.follower.predictor.predict(m.x, m.y, m.yaw, self.track.speed(), m.t,
                                                 max(m.t, f.t_receive - self.cfg.fpv_latency_s))
        self._block_n = self._block_n + 1 if self.guard.blocked(f.image, (x, y, yaw), self.area) else 0

    def _step_drive(self, d: _Drive, t: float, jumped: bool) -> Command:
        c, m = self.cfg, self.track.last
        why = self._why_stop(d, t, jumped)
        if why is not None:
            self.supervisor.fault(why)
            return Command.stop()
        v = self.track.speed()
        out = d.follower.step(m.x, m.y, m.yaw, v, m.t, t)
        d.s, d.offset = max(d.s, out.s), out.offset_m
        d.max_offset = max(d.max_offset, abs(out.offset_m))
        if out.done and d.done_t is None:
            d.done_t = t
        if d.done_t is not None:
            if t - d.done_t >= c.settle_s and (v < 0.02 or t - d.done_t > 2.5):
                self.supervisor.disarm("finished")
            return Command(out.command.steering, 0.0)
        why = self._why_stop_after_step(d, t, out)
        if why is not None:
            self.supervisor.fault(why)
            return Command.stop()
        return out.command

    def _why_stop(self, d: _Drive, t: float, jumped: bool) -> str | None:
        """Rules that need no steering command. First match wins."""
        c = self.cfg
        if not self._page_ok():
            return "the page was closed or does not answer"
        if self._shift_n >= c.camera_frames:
            return "the overhead camera moved: calibrate again"
        if jumped:
            return "the car's position jumped"
        if self.track.t_arrival is None or t - self.track.t_arrival > c.pose_missing_s:
            return "the overhead camera lost the car"
        if self.moved.unseen >= c.markers_unseen:
            return "the overhead camera sees none of the corner markers"
        if self._t_fpv is None or t - self._t_fpv > c.fpv_missing_s:
            return "no picture from the car's own camera"
        if self._block_n >= c.fpv_frames:
            return "something is right in front of the car"
        if t - d.t0 > d.limit_s:
            return "the drive takes too long"
        return None

    def _why_stop_after_step(self, d: _Drive, t: float, out) -> str | None:
        c, m, p = self.cfg, self.track.last, d.plan
        # the body now, and along the path until the car could stand, shifted by the present error
        if self.car.room(m.x, m.y, m.yaw, self.area)[0] < 0:
            return "the car left the drive area"
        reach = max(self.track.speed(), self.car.params.v_min_mps) * c.stop_margin_s
        i = np.unique(np.clip(np.searchsorted(p.s, [out.s, out.s + 0.5 * reach, out.s + reach]), 0, len(p.s) - 1))
        h = p.heading[i]
        x, y = p.xy[i, 0] - out.offset_m * np.sin(h), p.xy[i, 1] + out.offset_m * np.cos(h)
        if self.car.room(x, y, h, self.area).min() < c.edge_stop_m:
            return "the car is about to leave the drive area"
        if abs(out.offset_m) > c.off_path_m:
            d.off_t0 = t if d.off_t0 is None else d.off_t0
            if t - d.off_t0 >= c.off_path_s:
                return f"too far from the path ({100 * abs(out.offset_m):.0f} cm)"
        else:
            d.off_t0 = None
        # stuck: throttle on for a while, but the pictures of that time show no movement
        cmd = self._cmd
        if cmd.throttle > self.model.dead_zone(cmd.steering):
            d.push_t0 = t if d.push_t0 is None else d.push_t0
            if t - d.push_t0 >= c.stuck_s + c.latency_s:
                q = [(a, b) for u, a, b in self._ahead if u >= m.t - c.stuck_s]
                if len(q) > 5 and math.hypot(q[-1][0] - q[0][0], q[-1][1] - q[0][1]) < c.stuck_move_m:
                    return "the car does not move"
        else:
            d.push_t0 = None
        return None

    # ------------------------------------------------------------------ results
    def _end_drive(self, state: str) -> None:
        d, self._drive = self._drive, None
        if d is None:
            return
        finished = d.done_t is not None and state == SafetyState.DISARMED.value
        m = self.track.last
        end = None if m is None else math.hypot(m.x - d.plan.xy[-1, 0], m.y - d.plan.xy[-1, 1])
        self.last_drive = {
            "finished": finished, "end_state": "FINISHED" if finished else state,
            "fault_reason": self.supervisor.fault_reason, "time_s": round(self.plant.now() - d.t0, 1),
            "progress": round(d.s / d.plan.length, 3), "max_offset_mm": round(1000 * d.max_offset, 1),
            "end_error_mm": None if end is None or not finished else round(1000 * end, 1)}
        rec, self.recorder = self.recorder, None
        if rec is not None:
            log, plan, res = self._log, d.plan, self.last_drive

            def save() -> None:
                np.savetxt(rec.dir / "poses.csv", np.asarray(log, float), delimiter=",", fmt="%.4f", comments="",
                           header="time,x,y,yaw,v,s,offset,steering,throttle")
                np.savetxt(rec.dir / "path.csv", np.column_stack([plan.s, plan.xy, plan.curvature]), delimiter=",",
                           fmt="%.5f", header="s,x,y,curvature", comments="")
                rec.close(res)
            threading.Thread(target=save, daemon=True).start()

    def _record(self, obs, t: float) -> None:
        d, m = self._drive, self.track.last
        if d is None or m is None:
            return
        if len(self._log) < 20_000:
            self._log.append((t - d.t0, m.x, m.y, m.yaw, self.track.speed(), d.s, d.offset,
                              self._cmd.steering, self._cmd.throttle))
        if not self.cfg.record:
            return
        if self.recorder is None:
            from racelab.live.recorder import RACES_DIR, RaceRecorder
            meta = {"plant": self.plant.kind, "controller": self.controller_name, "perception": "overhead", "mode": "draw",
                    "session": asdict(self.cfg), "follower": asdict(self.fp), "area_m": list(self.area),
                    "floor_calibration": {"H": self.floor.H.tolist(), "residual_mm": self.floor.residual_mm}}
            self.recorder = RaceRecorder(meta, Path(self.cfg.races_dir) if self.cfg.races_dir else RACES_DIR,
                                         fps=1.0 / self.plant.period, video=self.cfg.record_video)
        top = None if obs.overhead is None or not self.cfg.record_video else self._top_view(obs.overhead.image)
        self.recorder.add(t, self._idx, None if obs.fpv is None else obs.fpv.image, top, self._telemetry(t))

    # ------------------------------------------------------------------ pictures and numbers for the page
    def _top_view(self, image: np.ndarray) -> np.ndarray:
        W, size = self.floor.view(self.area, VIEW_PAD_M, VIEW_WIDTH)
        return cv2.warpPerspective(image, W, size, flags=cv2.INTER_LINEAR)

    def _run_view(self) -> None:
        ver, last = 0, (None, None)
        while not self._stop_evt.is_set():
            t0 = time.perf_counter()
            item, ver = self._view.wait_new(ver, timeout=0.2)
            if item is None:
                continue
            q = [cv2.IMWRITE_JPEG_QUALITY, 75]
            for f, old, slot, prep in ((item[0], last[0], self.jpeg, self._top_view),
                                       (item[1], last[1], self.fpv_jpeg, lambda im: cv2.resize(im, (320, 180)))):
                if f is not None and f.index != old:
                    ok, buf = cv2.imencode(".jpg", prep(f.image), q)
                    if ok:
                        slot.publish(buf.tobytes())
            last = tuple(None if f is None else f.index for f in item)
            rest = 1.0 / self.cfg.view_fps - (time.perf_counter() - t0)
            if rest > 0:
                self._stop_evt.wait(rest)

    def _telemetry(self, t: float) -> dict:
        m, d, seen = self.track.last, self._drive, self.track.t_arrival
        visible = seen is not None and t - seen <= self.cfg.pose_missing_s
        standing = visible and len(self.track.hist) >= 6 and self.track.speed() < 0.025
        if standing:
            m = self.track.rest_pose()                  # steadier for planning
        st = self.supervisor.state
        return {
            "session": "draw", "t": round(t, 3), "plant": self.plant.kind, "state": st.value, "mode": self.mode,
            "controller": self.controller_name, "perception": "overhead", "fault_reason": self.supervisor.fault_reason,
            "tracking": visible, "standing": standing,
            "pose": None if m is None else [round(m.x, 4), round(m.y, 4), round(m.yaw, 4)],
            "seen": None if m is None else [round(float(q), 4) for q in self.floor.seen_at((m.x, m.y), self.layout.card_height_m)],
            "speed_mps": round(self.track.speed(), 3), "steering": round(self._cmd.steering, 3),
            "throttle": round(self._cmd.throttle, 3), "wheel_pct": round(wheel_percent(self._cmd), 1),
            "speed_pct": round(speed_percent(self._cmd), 1),
            "progress": None if d is None else round(d.s / d.plan.length, 3),
            "offset_mm": None if d is None else round(1000 * d.offset, 1),
            "frame_age_ms": None if seen is None else round(1000 * (t - seen), 1), "valid": visible,
            "confidence": 1.0 if visible else 0.0, "control_ms": round(self.step_ms, 2),
            "loop_hz": round(self.loop_hz, 1), "last_drive": self.last_drive,
            "recording": None if self.recorder is None else self.recorder.dir.name}

    def status(self) -> dict:
        return dict(self.telemetry.get() or {"session": "draw", "state": self.supervisor.state.value, "tracking": False})
