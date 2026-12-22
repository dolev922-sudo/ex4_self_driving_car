"""Benchmark suite/ranking, live session (sim + car plant on the mock car), web API."""

import json
import threading
import time
from pathlib import Path


import pytest

from racelab.benchmark.run import ControllerSpec, run_one
from racelab.benchmark.suite import ControllerScore, make_suite, rank
from racelab.calibration import ActuatorProfile
from racelab.core.clock import now
from racelab.core.latest import LatestValue
from racelab.core.types import Frame
from racelab.hardware.mock_car import MockCar
from racelab.hardware.udp_link import HeartbeatSender, PacketEncoder
from racelab.live.plants import CarPlant, SimPlant
from racelab.live.session import LiveSession, SessionConfig
from racelab.safety.supervisor import SafetyState

ROOT = Path(__file__).resolve().parents[1]
PROFILE = ActuatorProfile.load(ROOT / "configs/vehicles/xk6401_provisional.json")


def wait_until(pred, timeout=5.0):
    t_end = time.time() + timeout
    while time.time() < t_end:
        if pred():
            return True
        time.sleep(0.02)
    return False


# ---------------------------------------------------------------------- benchmark
def test_suites_are_deterministic_and_disjoint():
    a, b = make_suite("tuning", 5), make_suite("tuning", 5)
    assert a == b
    h = make_suite("heldout", 5)
    assert not ({s.seed for s in a} & {s.seed for s in h})
    assert all(0.08 <= s.video_latency <= 0.30 for s in h)


def _score(name, viol=0, ret=1.0, first=1.0, laps=4.0, best=12.0, miss=0.0, cx=1):
    return ControllerScore(name, 10, viol, ret, ret, first, laps, best, miss, cx)


def test_ranking_policy_is_lexicographic():
    fast_unsafe = _score("a", viol=1, laps=6)
    safe_slow = _score("b", laps=3)
    safe_fast = _score("c", laps=5)
    assert [s.controller for s in rank([fast_unsafe, safe_slow, safe_fast])] == ["c", "b", "a"]
    # retention beats speed; ties -> simpler controller
    assert rank([_score("x", ret=0.9, laps=9), _score("y", ret=1.0, laps=1)])[0].controller == "y"
    assert rank([_score("mpc", cx=3), _score("pp", cx=1)])[0].controller == "pp"


def test_run_one_short_race():
    sc = make_suite("tuning", 1)[0]
    r = run_one(ControllerSpec("pure_pursuit"), sc, race_s=4.0)
    assert r["controller"] == "pure_pursuit" and r["sim_time"] > 0 and r["extra"]["safety_faults"] == 0
    json.dumps(r, default=str)


# ---------------------------------------------------------------------- live: simulator
@pytest.fixture
def sim_session():
    s = LiveSession(SimPlant(seed=1, oval_track=True), SessionConfig(max_throttle=1.0, realtime=False))
    with pytest.raises(RuntimeError):
        s.arm()                                    # no video yet -> refused, not latched
    s.start()
    assert wait_until(lambda: s.telemetry.get() is not None)
    yield s
    s.close()


def test_sim_session_drives_and_estop_latches(sim_session):
    s = sim_session
    assert wait_until(lambda: s.telemetry.get() is not None)
    assert s.status()["state"] == "DISARMED" and s.status()["throttle"] == 0.0
    s.arm()
    assert wait_until(lambda: (s.telemetry.get() or {}).get("throttle", 0) > 0.1)
    s.estop()
    assert wait_until(lambda: s.status()["state"] == "ESTOP" and s.status()["throttle"] == 0.0)
    # arming is refused while latched
    with pytest.raises(Exception):
        s.arm()
    s.acknowledge()
    assert s.supervisor.state == SafetyState.DISARMED
    assert s.jpeg.get()[:2] == b"\xff\xd8"


def test_manual_joystick_times_out(sim_session):
    s = sim_session
    s.set_mode("manual")
    s.arm()
    def alive():                       # a page that keeps sending (as the UI does at 20 Hz)
        s.joystick(0.0, 0.5)
        return s.status().get("throttle", 0) == pytest.approx(0.5, abs=1e-6)
    assert wait_until(alive, 5.0)
    # no further joystick messages -> released after MANUAL_TIMEOUT_S
    assert wait_until(lambda: s.status().get("throttle", 1) == 0.0, 3.0)
    s.disarm()


def test_controller_switch_refused_while_armed(sim_session):
    s = sim_session
    s.arm()
    with pytest.raises(RuntimeError):
        s.set_controller("pid")
    s.disarm()
    s.set_controller("pid")
    assert s.controller.name == "pid"


# ---------------------------------------------------------------------- live: car plant on the mock car
class FakeCamera:
    """Looping 20 FPS source of rendered frames (stands in for RTSP)."""

    class _Stats:
        frames = 0
        last_error = ""

    def __init__(self):
        from racelab.perception.camera import CameraModel
        from racelab.simulation.render import FpvRenderer, WorldMap
        from racelab.simulation.track import oval
        tr = oval()
        r = FpvRenderer(WorldMap(tr), CameraModel.load(ROOT / "configs/camera/xk6401_provisional.json"), 640, 360)
        self.img = r.render(*tr.pose_at(0.1), clean=True)
        self.slot = LatestValue()
        self.stats = self._Stats()
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._t.start()
        return self

    def _run(self):
        i = 0
        while not self._stop.is_set():
            self.slot.publish(Frame(self.img, i, now(), i / 20))
            self.stats.frames = i = i + 1
            time.sleep(0.05)

    def latest(self):
        return self.slot.get()

    def close(self):
        self._stop.set()
        self._t.join(1.0)


def test_car_plant_end_to_end_on_mock_car():
    stop_raw = (PROFILE.steering_center_raw, PROFILE.throttle_stop_raw)
    with MockCar() as car:
        slot = LatestValue()
        hb = HeartbeatSender(slot, PacketEncoder(PROFILE), car.address, rate_hz=50)
        plant = CarPlant(slot, source=FakeCamera(), heartbeat=hb)
        s = LiveSession(plant, SessionConfig(max_throttle=0.3), command_slot=slot)
        s.start()
        try:
            assert wait_until(lambda: len(car.snapshot()) > 10 and s.telemetry.get() is not None)
            assert car.state()[1] == stop_raw[1]                 # DISARMED -> stop only
            s.set_mode("manual")
            s.arm()
            t_end = time.time() + 1.0
            while time.time() < t_end:                          # keep the joystick alive
                s.joystick(0.0, 1.0)
                time.sleep(0.05)
            assert car.state()[1] == PROFILE.throttle_raw(0.3)   # clamped by the supervisor
            s.estop()
            assert wait_until(lambda: car.state()[1] == stop_raw[1], 1.0)
        finally:
            s.close()
        assert car.snapshot()[-1].throttle == stop_raw[1]


# ---------------------------------------------------------------------- web API
def test_web_api_and_websocket():
    from fastapi.testclient import TestClient

    from racelab.web.app import create_app
    s = LiveSession(SimPlant(seed=2, oval_track=True), SessionConfig(max_throttle=1.0, realtime=False))
    s.start()
    try:
        app = create_app(s, manage_lifecycle=False)
        assert wait_until(lambda: s.telemetry.get() is not None)
        with TestClient(app) as c:
            assert c.get("/").status_code == 200
            st = c.get("/api/status").json()
            assert st["plant"] == "sim" and set(st["controllers"]) == {"pure_pursuit", "pid"}   # mpc frozen (D-047)
            assert c.post("/api/mode", json={"mode": "bogus"}).status_code == 400
            assert c.post("/api/controller", json={"name": "pid"}).json()["controller"] == "pid"
            assert c.post("/api/arm", json={}).json()["state"] == "ARMED"
            assert c.post("/api/controller", json={"name": "pure_pursuit"}).status_code == 409   # armed
            assert c.post("/api/estop").json()["state"] == "ESTOP"
            assert c.post("/api/ack").json()["state"] == "DISARMED"
            assert c.post("/api/reset", json={"new_track": True}).status_code == 200
            c.post("/api/mode", json={"mode": "manual"})
            with c.websocket_connect("/ws") as ws:
                msg = json.loads(ws.receive_text())
                assert "state" in msg
                ws.send_text(json.dumps({"type": "joystick", "steering": 0.5, "throttle": 0.2}))
                assert wait_until(lambda: s._manual[0].steering == 0.5, 1.0)
            assert wait_until(lambda: s._manual[0].throttle == 0.0, 1.0)   # closed page -> zero
    finally:
        s.close()


def test_web_arm_real_car_requires_confirmation():
    from fastapi.testclient import TestClient

    from racelab.web.app import create_app
    with MockCar() as car:
        slot = LatestValue()
        plant = CarPlant(slot, source=FakeCamera(), heartbeat=HeartbeatSender(slot, PacketEncoder(PROFILE), car.address))
        s = LiveSession(plant, SessionConfig(), command_slot=slot)
        s.start()
        try:
            with TestClient(create_app(s, manage_lifecycle=False)) as c:
                assert c.post("/api/arm", json={}).status_code == 400
                assert s.supervisor.state == SafetyState.DISARMED
                assert c.post("/api/reset", json={}).status_code == 400
        finally:
            s.close()



def test_live_session_throttle_dead_zone_override():
    """KI-38: the floor dead zone is far above the 0.08 assumption; the live server can set it."""
    s = LiveSession(SimPlant(seed=1, oval_track=True),
                    SessionConfig(max_throttle=1.0, realtime=False, throttle_dead_zone=0.55))
    m = s.controller.p.model
    assert m.throttle_dead_zone == 0.55
    assert m.throttle_for(0.0) == 0.0 and 0.55 < m.throttle_for(0.01) < 0.57
    assert m.throttle_for(10.0) == 1.0
    s2 = LiveSession(SimPlant(seed=1, oval_track=True), SessionConfig(max_throttle=1.0, realtime=False))
    assert s2.controller.p.model.throttle_dead_zone == 0.08


def test_car_plant_throttle_raw_max_override():
    """KI-38: the floor needs more than the instructor's raw 138; the range can be widened."""
    p = CarPlant(LatestValue(), source=object(), throttle_raw_max=150)
    assert p.profile.throttle(1.0) == 150 and p.profile.throttle_raw(0.0) == 128
    assert p.profile.throttle_raw(0.5) == 139
    assert CarPlant(LatestValue(), source=object()).profile.throttle(1.0) == 138
    for bad in (128, 201):
        with pytest.raises(ValueError):
            CarPlant(LatestValue(), source=object(), throttle_raw_max=bad)


def test_start_relearns_road_colour(sim_session):
    """A colour model learned off the road (e.g. floor) must not survive Start."""
    import numpy as np
    s = sim_session
    wrong = np.array([5.0, 200.0, 5.0], np.float32)       # a colour the sim road never has
    s.detector._mu, s.detector._cov = wrong.copy(), np.eye(3, dtype=np.float32)
    s.arm()
    assert wait_until(lambda: s.detector._mu is not None and not np.allclose(s.detector._mu, wrong))
    assert wait_until(lambda: (s.telemetry.get() or {}).get("valid") in (1, True))
    s.disarm()


def test_live_session_controller_overrides():
    s = LiveSession(SimPlant(seed=1, oval_track=True),
                    SessionConfig(max_throttle=1.0, realtime=False, road_width_m=0.065,
                                  controller_overrides={"corner_entry_mps": 0.06}))
    assert s.controller.p.corner_entry_mps == 0.06
    assert s.detector.p.road_width_init_m == 0.065
    with pytest.raises(ValueError):
        LiveSession(SimPlant(seed=1, oval_track=True),
                    SessionConfig(realtime=False, controller_overrides={"no_such": 1.0}))


def test_live_session_detector_overrides():
    s = LiveSession(SimPlant(seed=1, oval_track=True),
                    SessionConfig(realtime=False, detector_overrides={"seed_inlier_update": 1.0,
                                                                      "maha_threshold": 16.0}))
    assert s.detector.p.seed_inlier_update is True
    assert s.detector.p.maha_threshold == 16.0
    for bad in ({"no_such": 1.0}, {"road_width_range_m": 1.0}):
        with pytest.raises(ValueError):
            LiveSession(SimPlant(seed=1, oval_track=True), SessionConfig(realtime=False, detector_overrides=bad))


def test_live_session_auto_width_reports_in_telemetry():
    s = LiveSession(SimPlant(seed=1, oval_track=True), SessionConfig(realtime=False, auto_width=True))
    assert s.detector.p.auto_width is True
    est = type("E", (), {"road_width_m": None})()
    assert s._width_telemetry(est)["road_width_src"] == "measuring"
