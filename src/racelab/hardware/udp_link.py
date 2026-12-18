"""Heartbeat command sender in its own thread (D-004, SR-05, KI-1 fix).

The sender transmits at a fixed rate whatever the safety supervisor last approved.
If no approved command exists, or the newest one is older than ``stale_timeout_s``,
it transmits the *stop* packet instead. It never waits on video, UI or controllers.
"""

from __future__ import annotations

import socket
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass

from racelab.calibration.profile import ActuatorProfile
from racelab.core.clock import now
from racelab.core.latest import LatestValue
from racelab.core.types import ApprovedCommand
from racelab.hardware import protocol as proto

DEFAULT_CAR_ADDR = ("172.16.11.1", 23458)  # VERIFIED-CODE


def route_source_ip(target: tuple[str, int]) -> str | None:
    """Local IP the OS routes ``target`` through (no packet is sent). Hypothesis H3."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(target)  # UDP connect only selects a route
        return s.getsockname()[0]
    except OSError:
        return None
    finally:
        s.close()


class PacketEncoder:
    """Normalized ApprovedCommand -> 16-byte packet through a calibration profile."""

    def __init__(self, profile: ActuatorProfile,
                 mode: proto.ChecksumMode = proto.ChecksumMode.INSTRUCTOR) -> None:
        self.profile = profile
        self.mode = mode

    def stop_packet(self) -> bytes:
        return proto.encode(proto.RawControl(self.profile.steering_center_raw,
                                             self.profile.throttle_stop_raw), self.mode)

    def packet(self, cmd: ApprovedCommand) -> bytes:
        s, t = self.profile.to_raw(cmd.command)
        return proto.encode(proto.RawControl(s, t), self.mode)


class RawOverrideEncoder(PacketEncoder):
    """STAND TESTS ONLY: send a fixed raw packet while fresh commands keep arriving.

    The heartbeat's staleness rule still applies (no fresh keep-alive -> stop packet),
    so a hung test loop cannot leave the car running.
    """

    def __init__(self, profile: ActuatorProfile,
                 mode: proto.ChecksumMode = proto.ChecksumMode.INSTRUCTOR,
                 template: bytes = proto.TEMPLATE) -> None:
        super().__init__(profile, mode)
        self.template = template
        self.raw: proto.RawControl | None = None

    def packet(self, cmd: ApprovedCommand) -> bytes:
        raw = self.raw
        if raw is None:
            return self.stop_packet()
        return proto.encode(raw, self.mode, self.template)


@dataclass
class HeartbeatStats:
    sent: int = 0
    stop_sent: int = 0          # ticks that sent stop (no command / stale)
    stale_ticks: int = 0        # subset: a command existed but was too old
    send_errors: int = 0
    max_interval_s: float = 0.0  # worst gap between two sends (jitter indicator)
    last_error: str = ""


class HeartbeatSender:
    def __init__(
        self,
        source: LatestValue[ApprovedCommand],
        encoder: PacketEncoder,
        target: tuple[str, int] = DEFAULT_CAR_ADDR,
        rate_hz: float = 20.0,
        stale_timeout_s: float = 0.25,
        bind_ip: str | None = None,
        shutdown_stop_packets: int = 10,
        on_send: Callable[[float, bytes], None] | None = None,
    ) -> None:
        if not 1.0 <= rate_hz <= 200.0:
            raise ValueError("rate_hz must be in 1..200")
        if stale_timeout_s <= 0:
            raise ValueError("stale_timeout_s must be > 0")
        self.source = source
        self.encoder = encoder
        self.target = target
        self.period = 1.0 / rate_hz
        self.stale_timeout_s = stale_timeout_s
        self.shutdown_stop_packets = shutdown_stop_packets
        self.on_send = on_send
        self.stats = HeartbeatStats()
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if bind_ip:  # hypothesis H3: force the car-subnet interface
            self._sock.bind((bind_ip, 0))
        self._stop_evt = threading.Event()
        self._suspended = threading.Event()
        self._thread = threading.Thread(target=self._run, name="heartbeat", daemon=True)

    def suspend(self, suspended: bool) -> None:
        """TEST ONLY (SR-10 failsafe test): stop transmitting entirely while set."""
        if suspended:
            self._suspended.set()
        else:
            self._suspended.clear()

    @property
    def local_address(self) -> tuple[str, int] | None:
        """Source address the OS picked (None until the first send on Windows)."""
        try:
            return self._sock.getsockname()
        except OSError:
            return None

    def start(self) -> "HeartbeatSender":
        self._thread.start()
        return self

    def _choose_packet(self, t: float) -> bytes:
        cmd = self.source.get()
        if cmd is None:
            self.stats.stop_sent += 1
            return self.encoder.stop_packet()
        if t - cmd.t_approved > self.stale_timeout_s:
            self.stats.stop_sent += 1
            self.stats.stale_ticks += 1
            return self.encoder.stop_packet()
        return self.encoder.packet(cmd)

    def _send(self, pkt: bytes) -> None:
        try:
            self._sock.sendto(pkt, self.target)
            self.stats.sent += 1
            if self.on_send:
                self.on_send(now(), pkt)
        except OSError as e:  # keep running; the car's own failsafe is UNKNOWN (KI-7)
            self.stats.send_errors += 1
            self.stats.last_error = repr(e)

    def _run(self) -> None:
        next_t = now()
        last_send: float | None = None
        while not self._stop_evt.is_set():
            t = now()
            if self._suspended.is_set():
                last_send = None
            else:
                pkt = self._choose_packet(t)
                self._send(pkt)
                if last_send is not None:
                    self.stats.max_interval_s = max(self.stats.max_interval_s, t - last_send)
                last_send = t
            next_t += self.period
            delay = next_t - now()
            if delay < -self.period:  # fell far behind (e.g. OS hiccup): resync, don't burst
                next_t = now()
                delay = 0.0
            if delay > 0:
                self._stop_evt.wait(delay)

    def close(self) -> None:
        """Stop the thread, then send a burst of stop packets (instructor: 10 x 50 ms)."""
        self._stop_evt.set()
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)
        stop = self.encoder.stop_packet()
        for _ in range(self.shutdown_stop_packets):
            self._send(stop)
            self.stats.stop_sent += 1
            time.sleep(0.05)
        self._sock.close()

    def __enter__(self) -> "HeartbeatSender":
        return self.start()

    def __exit__(self, *exc: object) -> None:
        self.close()
