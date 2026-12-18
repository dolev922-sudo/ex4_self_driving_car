"""Mock car: a UDP listener that decodes control packets like the real car would.

Used for integration tests and dry runs of every stand-test script. The firmware
failsafe of the real car is UNKNOWN (KI-7), so the mock defaults to the *worst case*
(keep the last command forever) — our software must not depend on a firmware timeout.

Run standalone:  python -m racelab.hardware.mock_car --port 23458
"""

from __future__ import annotations

import argparse
import socket
import threading
from collections import deque
from dataclasses import dataclass

from racelab.core.clock import now
from racelab.hardware import protocol as proto


@dataclass(frozen=True)
class Received:
    t: float
    valid: bool
    steering: int | None
    throttle: int | None
    error: str = ""


class MockCar:
    def __init__(self, host: str = "127.0.0.1", port: int = 0,
                 failsafe_timeout_s: float | None = None,
                 mode: proto.ChecksumMode = proto.ChecksumMode.INSTRUCTOR,
                 history: int = 100_000) -> None:
        self.failsafe_timeout_s = failsafe_timeout_s
        self.mode = mode
        self.log: deque[Received] = deque(maxlen=history)  # bounded
        self._lock = threading.Lock()
        self._last_valid: Received | None = None
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind((host, port))
        self._sock.settimeout(0.05)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="mock-car", daemon=True)

    @property
    def address(self) -> tuple[str, int]:
        return self._sock.getsockname()

    def start(self) -> "MockCar":
        self._thread.start()
        return self

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                data, _ = self._sock.recvfrom(64)
            except (TimeoutError, socket.timeout):
                continue
            except OSError:
                break
            t = now()
            try:
                raw = proto.decode(data, self.mode)
                rec = Received(t, True, raw.steering, raw.throttle)
            except proto.ProtocolError as e:
                rec = Received(t, False, None, None, str(e))
            with self._lock:
                self.log.append(rec)
                if rec.valid:
                    self._last_valid = rec

    def state(self, t: float | None = None) -> tuple[int | None, int]:
        """(steering_raw, throttle_raw) the simulated firmware would apply now."""
        t = now() if t is None else t
        with self._lock:
            last = self._last_valid
        if last is None:
            return None, proto.THROTTLE_STOP_RAW
        if self.failsafe_timeout_s is not None and t - last.t > self.failsafe_timeout_s:
            return last.steering, proto.THROTTLE_STOP_RAW
        return last.steering, last.throttle  # type: ignore[return-value]

    def snapshot(self) -> list[Received]:
        with self._lock:
            return list(self.log)

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
        self._sock.close()

    def __enter__(self) -> "MockCar":
        return self.start()

    def __exit__(self, *exc: object) -> None:
        self.close()


def summarize(log: list[Received]) -> dict:
    valid = [r for r in log if r.valid]
    gaps = [b.t - a.t for a, b in zip(valid, valid[1:])]
    return {
        "packets": len(log),
        "valid": len(valid),
        "invalid": len(log) - len(valid),
        "rate_hz": (len(valid) - 1) / (valid[-1].t - valid[0].t) if len(valid) > 1 and valid[-1].t > valid[0].t else 0.0,
        "max_gap_s": max(gaps) if gaps else 0.0,
    }


def main() -> None:
    ap = argparse.ArgumentParser(description="Print decoded car packets (mock car).")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=23458)
    a = ap.parse_args()
    car = MockCar(a.host, a.port).start()
    print(f"mock car listening on {car.address}; Ctrl+C to quit")
    seen = 0
    try:
        while True:
            threading.Event().wait(0.5)
            log = car.snapshot()
            for r in log[seen:][-5:]:
                print(f"{r.t:10.3f} valid={r.valid} steer={r.steering} thr={r.throttle} {r.error}")
            seen = len(log)
    except KeyboardInterrupt:
        pass
    finally:
        print(summarize(car.snapshot()))
        car.close()


if __name__ == "__main__":
    main()
