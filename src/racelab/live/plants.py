"""Plants for the live session: the simulator, or the real car (video + UDP heartbeat).

A plant hides where frames come from and where approved commands go:

* ``tick(cmd)`` - advance/wait one control period, return the newest delivered frame
  (or None). The sim steps physics; the car only waits for the next camera frame
  (approved commands reach the car through the supervisor's output slot, which the
  heartbeat thread reads on its own - D-004).
* ``now()``     - the plant clock (sim time / monotonic).
* ``info()``    - display-only extras (sim: laps, on-road from the evaluator).
"""

from __future__ import annotations

import time
from pathlib import Path

from racelab.core.clock import now
from racelab.core.latest import LatestValue
from racelab.core.types import ApprovedCommand, Command, Frame

ROOT = Path(__file__).resolve().parents[3]


class SimPlant:
    kind = "sim"

    def __init__(self, seed: int = 3, random_style: bool = False, video_latency: float = 0.10,
                 oval_track: bool = False, track_file: str | Path | None = None,
                 vehicle: dict | None = None, camera_file: str | Path | None = None) -> None:
        self.seed, self.random_style, self.video_latency, self.oval_track = seed, random_style, video_latency, oval_track
        self.vehicle, self.camera_file = vehicle, camera_file
        self.track_file = None if track_file is None else Path(track_file)
        self._build()

    def _build(self) -> None:
        import numpy as np

        from racelab.perception.camera import CameraModel
        from racelab.simulation.env import SimConfig, SimEnv
        from racelab.simulation.track import TrackStyle, generate, oval
        cf = Path(self.camera_file) if self.camera_file else ROOT / "configs/camera/xk6401_provisional.json"
        self.camera = CameraModel.load(cf if cf.is_absolute() else ROOT / cf)
        style = TrackStyle.random(np.random.default_rng(self.seed)) if self.random_style else TrackStyle()
        if self.track_file is not None:            # Track Studio file (schema v1/v2)
            from racelab.track_studio.spec import TrackSpec
            spec = TrackSpec.load(self.track_file)
            if self.random_style:
                spec.style = style
            track = spec.to_track()
        elif self.oval_track:
            track = oval(style=style)
        else:
            track = generate(self.seed, style=style)
        vp = None
        if self.vehicle:
            from racelab.simulation.vehicle import VehicleParams
            vp = VehicleParams(**self.vehicle)
        self.env = SimEnv(track, self.camera, vehicle=vp, config=SimConfig(video_latency=self.video_latency),
                          seed=self.seed)
        self.period = 1.0 / self.env.cfg.camera_fps
        self._obs = self.env.reset()

    def start(self) -> "SimPlant":
        return self

    def reset(self, new_track: bool = False, random_style: bool | None = None) -> None:
        if random_style is not None:
            self.random_style = random_style
        if new_track:
            self.seed += 1
            self.track_file = None
        self._build()

    def tick(self, cmd: Command) -> Frame | None:
        self._obs = self.env.step(cmd)
        return self._obs

    def now(self) -> float:
        return self.env.t

    def info(self) -> dict:
        gt = self.env.ground_truth()   # display only (evaluator side), never given to the controller
        return {"laps": self.env.laps.laps, "lap_times": [round(x, 2) for x in self.env.laps.lap_times],
                "on_road": gt.on_road, "departures": self.env.laps.departures,
                "track": self.env.track.name, "speed_mps": round(gt.v, 3)}

    def close(self) -> None:
        pass


STEERING_LEFT_RAW_FLOOR = 48   # stand sweep 2026-12-17: raw 56 and below gave no further movement (+-8)
THROTTLE_RAW_CEILING = 200   # software safety ceiling for --throttle-raw-max (byte range 0-255)


def with_steering_center(profile, center_raw: int):
    """Profile with the steering neutral moved (trim, H-STEER-1); the lock end points stay."""
    import dataclasses
    from racelab.calibration.profile import PiecewiseMap
    pts = profile.steering.points
    lo, hi = pts[0][1], pts[-1][1]
    if not min(lo, hi) < int(center_raw) < max(lo, hi):
        raise ValueError(f"steering centre must lie strictly between {lo} and {hi}")
    new = tuple((x, int(center_raw)) if x == 0 else (x, y) for x, y in pts)
    return dataclasses.replace(profile, steering=PiecewiseMap(new))


def with_steering_left(profile, left_raw: int):
    """Profile with another raw value for full left (the servo may turn a little past the default end point).
    Up to 0.9 left nothing changes, so small corrections stay as calibrated."""
    import dataclasses
    from racelab.calibration.profile import PiecewiseMap
    pts = profile.steering.points
    if not STEERING_LEFT_RAW_FLOOR <= int(left_raw) < profile.steering_center_raw:
        raise ValueError(f"steering_left_raw must be in [{STEERING_LEFT_RAW_FLOOR}, {profile.steering_center_raw})")
    keep = ((-0.9, profile.steering(-0.9)),)
    return dataclasses.replace(profile, steering=PiecewiseMap(((pts[0][0], int(left_raw)),) + keep + tuple(
        q for q in pts[1:] if q[0] > -0.9)))


class CarPlant:
    """Real car: threaded video source + heartbeat thread reading ``command_slot``.

    Nothing is transmitted except through the heartbeat, which sends *stop* whenever the
    supervisor's latest approved command is stale (SR-05). Construction does not move the
    car: the supervisor starts DISARMED and publishes stop.
    """

    kind = "car"

    def __init__(self, command_slot: LatestValue[ApprovedCommand], source=None, heartbeat=None,
                 backend: str = "pyav", url: str | None = None, bind_ip: str | None = None,
                 target: tuple[str, int] | None = None, period_s: float = 0.05,
                 throttle_raw_max: int | None = None, source_options: dict | None = None,
                 steering_center_raw: int | None = None, steering_left_raw: int | None = None,
                 camera_file: str | Path | None = None) -> None:
        import dataclasses
        from racelab.calibration import ActuatorProfile
        from racelab.calibration.profile import PiecewiseMap
        from racelab.hardware.udp_link import DEFAULT_CAR_ADDR, HeartbeatSender, PacketEncoder
        from racelab.perception.camera import CameraModel
        from racelab.video.sources import DEFAULT_RTSP_URL, make_source
        cf = Path(camera_file) if camera_file else ROOT / "configs/camera/xk6401_provisional.json"
        self.camera = CameraModel.load(cf if cf.is_absolute() else ROOT / cf)
        self.period = period_s
        self.source = source if source is not None else make_source(backend, url or DEFAULT_RTSP_URL,
                                                                    **(source_options or {}))
        if heartbeat is None:
            profile = ActuatorProfile.load(ROOT / "configs/vehicles/xk6401_provisional.json")
            if throttle_raw_max is not None:
                # KI-38: the instructor's 138 is a software choice; raw > 138 is untested.
                stop = profile.throttle_stop_raw
                if not stop < throttle_raw_max <= THROTTLE_RAW_CEILING:
                    raise ValueError(f"throttle_raw_max must be in ({stop}, {THROTTLE_RAW_CEILING}]")
                profile = dataclasses.replace(profile, throttle=PiecewiseMap(
                    ((0.0, stop), (1.0, int(throttle_raw_max)))))
            if steering_center_raw is not None:
                profile = with_steering_center(profile, steering_center_raw)
            if steering_left_raw is not None:
                profile = with_steering_left(profile, steering_left_raw)
            self.profile = profile
            heartbeat = HeartbeatSender(command_slot, PacketEncoder(profile), target or DEFAULT_CAR_ADDR,
                                        bind_ip=bind_ip)
        self.heartbeat = heartbeat
        self._last_idx = -1
        self._slot_ver = 0

    def start(self) -> "CarPlant":
        self.heartbeat.start()
        self.source.start()
        return self

    def reset(self, **_) -> None:
        pass

    def tick(self, cmd: Command) -> Frame | None:
        t_end = now() + self.period * 2
        slot = getattr(self.source, "slot", None)
        while now() < t_end:
            if slot is not None:            # wake on the new frame itself (no polling delay)
                f, self._slot_ver = slot.wait_new(self._slot_ver, timeout=max(0.0, t_end - now()))
            else:
                f = self.source.latest()
            if f is not None and f.index != self._last_idx:
                self._last_idx = f.index
                return f
            if slot is None:
                time.sleep(0.003)
        return self.source.latest()

    def now(self) -> float:
        return now()

    def info(self) -> dict:
        st = self.heartbeat.stats
        prof = getattr(self, "profile", None)
        return {"throttle_raw_full": prof.throttle(1.0) if prof else None,
                "heartbeat_sent": st.sent, "heartbeat_stop_sent": st.stop_sent,
                "heartbeat_stale_ticks": st.stale_ticks, "heartbeat_errors": st.send_errors,
                "video_frames": self.source.stats.frames, "video_error": self.source.stats.last_error}

    def close(self) -> None:
        try:
            self.source.close()
        finally:
            self.heartbeat.close()
