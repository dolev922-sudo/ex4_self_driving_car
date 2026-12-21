"""Mock hardware-in-the-loop: supervisor -> heartbeat thread -> UDP -> mock car."""

import threading
import time
from pathlib import Path

import pytest

from racelab.calibration import ActuatorProfile
from racelab.core.clock import now
from racelab.core.latest import LatestValue
from racelab.core.types import ApprovedCommand, Command
from racelab.hardware import protocol as proto
from racelab.hardware.mock_car import MockCar, summarize
from racelab.hardware.udp_link import HeartbeatSender, PacketEncoder, RawOverrideEncoder
from racelab.safety import SafetyLimits, SafetySupervisor

PROFILE = ActuatorProfile.load(Path(__file__).resolve().parents[1] / "configs/vehicles/xk6401_provisional.json")
STOP = (PROFILE.steering_center_raw, PROFILE.throttle_stop_raw)


@pytest.fixture
def car():
    with MockCar() as c:
        yield c


def wait_until(pred, timeout=2.0):
    t_end = time.time() + timeout
    while time.time() < t_end:
        if pred():
            return True
        time.sleep(0.01)
    return False


def test_sends_stop_when_nothing_approved(car):
    slot = LatestValue()
    with HeartbeatSender(slot, PacketEncoder(PROFILE), car.address, rate_hz=50):
        assert wait_until(lambda: len(car.snapshot()) >= 5)
    log = car.snapshot()
    assert all(r.valid and (r.steering, r.throttle) == STOP for r in log)


def test_rate_and_jitter(car):
    slot = LatestValue()
    hb = HeartbeatSender(slot, PacketEncoder(PROFILE), car.address, rate_hz=20)
    hb.start()
    time.sleep(1.05)
    hb.close()
    s = summarize(car.snapshot())
    assert s["invalid"] == 0
    # 20 Hz for ~1 s + 10 shutdown stop packets; loose bounds for a loaded CI machine
    assert 15 <= s["valid"] - 10 <= 25
    assert hb.stats.max_interval_s < 0.2


def test_supervised_command_reaches_car_then_estop_stops(car):
    slot = LatestValue()
    sup = SafetySupervisor(slot, SafetyLimits(max_throttle=1.0, max_frame_age_s=None))
    with HeartbeatSender(slot, PacketEncoder(PROFILE), car.address, rate_hz=50,
                         stale_timeout_s=0.5):
        sup.arm(True)
        sup.process(Command(1.0, 1.0))
        assert wait_until(lambda: car.state() == (200, 138))
        sup.estop("test")
        assert wait_until(lambda: car.state() == STOP)


def test_stale_command_turns_into_stop_heartbeat_keeps_running(car):
    """Controller hangs (no new approvals) -> heartbeat sends stop on its own (SR-05)."""
    slot = LatestValue()
    sup = SafetySupervisor(slot, SafetyLimits(max_throttle=1.0, max_frame_age_s=None))
    hb = HeartbeatSender(slot, PacketEncoder(PROFILE), car.address, rate_hz=50,
                         stale_timeout_s=0.15).start()
    try:
        sup.arm(True)
        sup.process(Command(0.0, 1.0))
        assert wait_until(lambda: car.state()[1] == 138)
        t_last = now()
        assert wait_until(lambda: car.state()[1] == PROFILE.throttle_stop_raw, timeout=1.0)
        assert now() - t_last < 0.15 + 0.2
        assert hb.stats.stale_ticks > 0
    finally:
        hb.close()


def test_heartbeat_independent_of_blocked_consumer(car):
    """A blocked 'video loop' must not stall the heartbeat (KI-1)."""
    slot = LatestValue()
    hb = HeartbeatSender(slot, PacketEncoder(PROFILE), car.address, rate_hz=50).start()
    blocker = threading.Event()
    threading.Thread(target=lambda: blocker.wait(0.5), daemon=True).start()
    time.sleep(0.5)
    hb.close()
    assert summarize(car.snapshot())["max_gap_s"] < 0.15


def test_shutdown_burst_is_stop(car):
    slot = LatestValue()
    slot.publish(ApprovedCommand(Command(0.5, 1.0), now() + 10, 1))  # "fresh" forever
    hb = HeartbeatSender(slot, PacketEncoder(PROFILE), car.address, rate_hz=50).start()
    assert wait_until(lambda: car.state()[1] == 138)
    hb.close()
    time.sleep(0.05)
    assert car.state() == STOP
    assert [(r.steering, r.throttle) for r in car.snapshot()[-10:]] == [STOP] * 10


def test_suspend_stops_all_transmission(car):
    slot = LatestValue()
    hb = HeartbeatSender(slot, PacketEncoder(PROFILE), car.address, rate_hz=50).start()
    assert wait_until(lambda: len(car.snapshot()) > 3)
    hb.suspend(True)
    time.sleep(0.05)
    n = len(car.snapshot())
    time.sleep(0.3)
    assert len(car.snapshot()) == n
    hb.suspend(False)
    assert wait_until(lambda: len(car.snapshot()) > n)
    hb.close()


def test_mock_failsafe_models(car):
    worst = car  # default: no firmware failsafe -> keeps last throttle
    slot = LatestValue()
    enc = RawOverrideEncoder(PROFILE)
    enc.raw = proto.RawControl(100, 138)
    slot.publish(ApprovedCommand(Command.stop(), now() + 10, 1))
    hb = HeartbeatSender(slot, enc, worst.address, rate_hz=50, shutdown_stop_packets=0).start()
    assert wait_until(lambda: worst.state()[1] == 138)
    hb.suspend(True)
    time.sleep(0.3)
    assert worst.state()[1] == 138           # worst case: car keeps driving
    hb.close()
    with MockCar(failsafe_timeout_s=0.1) as safe:
        hb = HeartbeatSender(slot, enc, safe.address, rate_hz=50, shutdown_stop_packets=0).start()
        assert wait_until(lambda: safe.state()[1] == 138)
        hb.suspend(True)
        assert wait_until(lambda: safe.state()[1] == 128, timeout=1.0)
        hb.close()


def test_invalid_packets_are_flagged(car):
    import socket
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.sendto(b"\x00" * 16, car.address)
    s.sendto(b"\x00" * 3, car.address)
    s.close()
    assert wait_until(lambda: len(car.snapshot()) == 2)
    assert not any(r.valid for r in car.snapshot())
    assert car.state() == (None, 128)


def test_new_command_is_sent_immediately_not_at_next_period(car):
    """Latency: a new approved command must not wait for the next 20 Hz tick."""
    slot: LatestValue[ApprovedCommand] = LatestValue()
    sends: list[float] = []
    hb = HeartbeatSender(slot, PacketEncoder(PROFILE), car.address, rate_hz=5,   # 200 ms period
                         on_send=lambda t, pkt: sends.append(t)).start()
    try:
        time.sleep(0.05)
        delays = []
        for k in range(5):
            time.sleep(0.07)
            n = len(sends)
            t0 = now()
            slot.publish(ApprovedCommand(Command(0.0, 0.3), t0, k + 1))
            assert wait_until(lambda: len(sends) > n, timeout=0.5)
            delays.append(sends[n] - t0)
        assert max(delays) < 0.04          # vs up to 200 ms with a period-only heartbeat
        assert hb.stats.immediate_sent >= 5
    finally:
        hb.close()
