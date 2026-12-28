"""Draw & Drive session (stage E3): drives, every stop rule, no auto-resume, and the UDP path to a mock car."""

from __future__ import annotations

import dataclasses
import math
import threading
import time

import numpy as np
import pytest

from racelab.calibration import ActuatorProfile
from racelab.calibration.profile import PiecewiseMap
from racelab.core.clock import now
from racelab.core.latest import LatestValue
from racelab.core.types import Command
from racelab.drawdrive.limits import CarLimits
from racelab.drawdrive.path import PathPlan
from racelab.hardware.mock_car import MockCar
from racelab.hardware.udp_link import HeartbeatSender, PacketEncoder
from racelab.live.draw_plants import DrawSimPlant
from racelab.live.plants import with_steering_center, with_steering_left
from racelab.live.draw_session import DrawSession, DrawSessionConfig, DriveRefused
from racelab.perception.camera import CameraModel
from racelab.profile import Profile
from racelab.safety.supervisor import SafetyState

CAR = CarLimits.load()
CAMERA = CameraModel.load("configs/camera/xk6401_provisional.json")


def session(plant=None, **cfg) -> DrawSession:
    s = DrawSession(plant or DrawSimPlant(CAR, CAMERA, seed=1), CAR,
                    DrawSessionConfig(**{"require_page": False, "record": False, "realtime": False, **cfg}))
    for _ in range(20):
        s.cycle()
    return s


def path(s: DrawSession, length=1.0, bend=0.06) -> np.ndarray:
    """A gentle bend that starts at the car in its own direction."""
    p = s.rest_pose()
    u = np.linspace(0, 1, 60)
    a, b, c, d = length * u, bend * length ** 2 * np.sin(math.pi * u) ** 2 * u, math.cos(p.yaw), math.sin(p.yaw)
    return PathPlan.from_points(np.column_stack([p.x + a * c - b * d, p.y + a * d + b * c])).xy


def run(s: DrawSession, seconds: float) -> None:
    for _ in range(int(seconds / s.plant.period)):
        s.cycle()


def finish(s: DrawSession, limit_s=30.0) -> None:
    t0 = s.plant.now()
    while s.supervisor.state == SafetyState.ARMED and s.plant.now() - t0 < limit_s:
        s.cycle()


def test_drives_to_the_end_and_disarms(tmp_path):
    s = session(record=True, record_video=False, races_dir=str(tmp_path))
    xy = path(s, 0.6)
    s.go(xy)
    finish(s)
    d, st = s.last_drive, s.plant.world.vehicle.state
    assert s.supervisor.state == SafetyState.DISARMED and d["finished"] and d["max_offset_mm"] < 30
    assert math.hypot(st.x - xy[-1, 0], st.y - xy[-1, 1]) < 0.02 and st.v < 0.01
    x = st.x
    run(s, 1.0)
    assert abs(s.plant.world.vehicle.state.x - x) < 1e-3
    for _ in range(100):
        if (rec := next(tmp_path.iterdir()) / "meta.json").exists() and '"FINISHED"' in rec.read_text():
            break
        time.sleep(0.05)
    assert '"FINISHED"' in rec.read_text()
    log = np.loadtxt(rec.parent / "poses.csv", delimiter=",", skiprows=1)
    assert len(log) > 50 and log[-1, 5] == pytest.approx(PathPlan(xy).length, abs=0.01)


# name -> (what the operator reads, slowest stop command after the problem starts, in seconds)
STOPS = {"cover": ("lost the car", 0.55), "freeze": ("lost the car", 0.55), "camera_off": ("lost the car", 0.55),
         "bump": ("camera moved", 0.60), "hold": ("does not move", 1.60), "fpv_off": ("car's own camera", 0.75),
         "jump": ("jumped", 0.35), "off_path": ("too far from the path|jumped", 0.9)}


@pytest.mark.parametrize("name", STOPS)
def test_every_problem_latches_a_stop(name):
    s = session()
    s.go(path(s))
    run(s, 2.5)
    assert s.supervisor.state == SafetyState.ARMED and s.plant.world.vehicle.state.v > 0.08
    if name == "jump":
        s.plant.world.faults.jump = (0.10, 0.06)
    elif name == "off_path":                       # pushed sideways
        s.plant.world.vehicle.state.y += 0.055
    else:
        s.set_fault(name)
    t0 = s.plant.now()
    finish(s, 5.0)
    want, limit = STOPS[name]
    assert s.supervisor.state == SafetyState.FAULT
    assert any(w in s.supervisor.fault_reason for w in want.split("|")), s.supervisor.fault_reason
    assert s.plant.now() - t0 <= limit + 1e-6 and s._cmd == Command.stop()
    # the problem goes away: the car still stays where it is
    s.set_fault("none")
    run(s, 0.7)
    x = s.plant.world.vehicle.state.x
    run(s, 0.7)
    assert s.supervisor.state == SafetyState.FAULT and abs(s.plant.world.vehicle.state.x - x) < 1e-3
    with pytest.raises(DriveRefused, match="acknowledge"):
        s.go(path(s, 0.2))
    s.acknowledge()
    run(s, 0.7)
    assert s.supervisor.state == SafetyState.DISARMED and abs(s.plant.world.vehicle.state.x - x) < 1e-3


def test_object_in_front_stops_the_car_before_it():
    s = session()
    s.go(path(s, bend=0.0))
    run(s, 2.5)
    s.set_fault("obstacle")
    edge = s.plant.world.faults.obstacle[0] - 0.02
    finish(s, 6.0)
    run(s, 1.0)
    st = s.plant.world.vehicle.state
    assert "in front" in s.supervisor.fault_reason
    assert st.x + CAR.vehicle.length - CAR.vehicle.rear_overhang < edge


def test_drifting_towards_the_edge_stops_inside_the_area():
    s = session()
    s.place(0.12, 0.06, 0.0)
    run(s, 0.8)
    s.go(path(s, bend=0.0))
    run(s, 2.0)
    y = s.plant.world.vehicle.state.y
    for _ in range(150):                            # pushed to the edge at 4.5 cm/s
        if s.supervisor.state != SafetyState.ARMED:
            break
        s.plant.world.vehicle.state.y -= 0.0015
        s.cycle()
    assert "about to leave" in s.supervisor.fault_reason and y > 0.05
    run(s, 1.0)
    st = s.plant.world.vehicle.state
    assert CAR.room(st.x, st.y, st.yaw, CAR.params.area_m)[0] > 0


def test_estop_and_stop_button():
    s = session()
    s.go(path(s))
    run(s, 2.0)
    s.estop()
    s.cycle()
    assert s.supervisor.state == SafetyState.ESTOP and s._cmd == Command.stop() and not s.last_drive["finished"]
    s.acknowledge()
    run(s, 1.5)
    s.go(path(s, 0.5))
    run(s, 1.5)
    s.disarm()
    s.cycle()
    assert s.supervisor.state == SafetyState.DISARMED and s.last_drive["end_state"] == "DISARMED"


def test_go_is_refused_when_it_should_be():
    s = session()
    xy = path(s)
    with pytest.raises(DriveRefused, match="[Tt]urn|radius"):
        a, b = xy[0], xy[0] + (0.3, 0.0)
        s.go(PathPlan.from_points(np.array([a, b, b + (0.0, 0.25)]), 0.01).xy)
    with pytest.raises(DriveRefused):                # the path starts somewhere else
        s.go(xy + (0.2, 0.0))
    s.set_fault("cover")
    run(s, 1.0)
    with pytest.raises(DriveRefused, match="does not see"):
        s.go(xy)
    s.set_fault("bump")
    run(s, 1.0)
    with pytest.raises(DriveRefused, match="calibrate"):
        s.go(xy)
    assert s.supervisor.state == SafetyState.DISARMED
    with pytest.raises(RuntimeError, match="press Go"):
        s.arm()


def test_a_drive_needs_an_open_page():
    s = session(require_page=True, page_timeout_s=0.4)
    with pytest.raises(DriveRefused, match="page"):
        s.go(path(s))
    s.page_alive(1)
    s.page_alive(2)
    s._pages[1] = s._pages[2] = now() + 1e6
    s.go(path(s))
    run(s, 1.0)
    s.page_closed(2)
    s.cycle()
    assert s.supervisor.state == SafetyState.ARMED      # another page is still there
    s.page_closed(1)
    assert s.supervisor.state == SafetyState.FAULT and "page" in s.supervisor.fault_reason
    s.acknowledge()
    run(s, 1.0)
    s.page_alive(3)
    s.go(path(s, 0.4))
    time.sleep(0.45)                                    # open, but it no longer answers
    s.cycle()
    assert s.supervisor.state == SafetyState.FAULT


def car_profile() -> ActuatorProfile:
    """The raw bytes of the draw_drive profile: they are coarse (one throttle step is about 0.06 m/s)."""
    raw = Profile.load("configs/profiles/draw_drive.json").car()
    p = ActuatorProfile.load("configs/vehicles/xk6401_provisional.json")
    p = dataclasses.replace(p, throttle=PiecewiseMap(((0.0, p.throttle_stop_raw), (1.0, raw["throttle_raw_max"]))))
    p = with_steering_center(p, raw["steering_center_raw"])
    return with_steering_left(p, raw["steering_left_raw"]) if raw.get("steering_left_raw") else p


class UdpPlant(DrawSimPlant):
    """The simulated car obeys only the packets that reach a mock car; physics runs by itself in real time."""

    def __init__(self, mock: MockCar, profile: ActuatorProfile) -> None:
        super().__init__(CAR, CAMERA, seed=2)
        self.mock, self.obs, self._ver = mock, LatestValue(), 0
        u = np.linspace(-1, 1, 401)
        self.steer = np.array([(profile.steering_raw(a), a) for a in u])
        self.thr = np.array([(profile.throttle_raw(a), a) for a in np.linspace(0, 1, 401)])
        self._stop = threading.Event()
        self.lock = threading.Lock()
        self.th = threading.Thread(target=self._physics, daemon=True)

    def start(self):
        self.th.start()
        return self

    def close(self):
        self._stop.set()
        self.th.join(2)

    def command(self) -> Command:
        s, t = self.mock.state()
        near = lambda tab, raw: float(tab[np.abs(tab[:, 0] - raw) <= np.abs(tab[:, 0] - raw).min()][:, 1].mean())  # noqa: E731
        return Command(0.0 if s is None else near(self.steer, s), 0.0 if t <= self.thr[0, 0] else near(self.thr, t))

    def _physics(self):
        t0 = now() - self.world.t
        while not self._stop.is_set():
            self.world.advance(self.command(), self.period)
            self.world.capture()
            self.obs.publish(self.world.observe())
            time.sleep(max(0.0, t0 + self.world.t - now()))

    def tick(self, cmd):
        o, self._ver = self.obs.wait_new(self._ver, timeout=0.1)
        return o if o is not None else self.world.observe()


def test_whole_chain_over_udp_and_a_hung_control_thread():
    profile = car_profile()
    with MockCar() as mock:                             # worst case: it keeps the last command for ever
        slot = LatestValue()
        plant = UdpPlant(mock, profile)
        s = DrawSession(plant, CAR, DrawSessionConfig(require_page=False, record=False, realtime=False), command_slot=slot)
        with HeartbeatSender(slot, PacketEncoder(profile), mock.address):
            s.start()
            try:
                def wait(cond, limit):
                    t0 = now()
                    while not cond() and now() - t0 < limit:
                        time.sleep(0.02)
                    return cond()
                assert wait(lambda: s.rest_pose() is not None, 5)
                s.go(path(s, 0.4))
                assert wait(lambda: s.supervisor.state != SafetyState.ARMED, 15)
                assert s.last_drive["finished"], s.last_drive
                assert s.last_drive["max_offset_mm"] < 30
                # second drive: the control thread hangs in the middle; the heartbeat must stop the car
                assert wait(lambda: s.rest_pose() is not None, 5)
                s.go(path(s, 0.6))
                assert wait(lambda: plant.world.vehicle.state.v > 0.08, 4)
                release, cycle = threading.Event(), s.cycle
                s.cycle = lambda: (release.wait(3), cycle())
                time.sleep(0.05)
                t0, stop_raw = now(), profile.throttle_stop_raw
                assert wait(lambda: mock.state()[1] == stop_raw, 2)
                assert now() - t0 < 0.45                # 0.25 s stale limit + one heartbeat period + margin
                assert wait(lambda: plant.world.vehicle.state.v < 0.01, 2)
                release.set()
                s.cycle = cycle
                s.estop()
                time.sleep(0.2)
                assert mock.state()[1] == stop_raw
            finally:
                s.close()
