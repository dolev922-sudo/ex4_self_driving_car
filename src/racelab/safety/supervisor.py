"""Safety supervisor v1 (SR-01..SR-08).

States:
    DISARMED --arm(authorized)--> ARMED
    ARMED    --disarm()---------> DISARMED
    any      --estop(reason)----> ESTOP   (latched)
    ARMED    --fault------------> FAULT   (latched)
    ESTOP/FAULT --acknowledge()-> DISARMED  (explicit; never automatic, SR-08)

Only in ARMED does a requested command pass (clamped to configured limits). In every
other state the supervisor publishes *stop*. The heartbeat thread additionally sends
stop if the supervisor stops publishing (controller hang), so both layers protect.
"""

from __future__ import annotations

import math
import threading
from collections import deque
from dataclasses import dataclass
from enum import Enum

from racelab.core.clock import now
from racelab.core.latest import LatestValue
from racelab.core.types import ApprovedCommand, Command


class SafetyState(str, Enum):
    DISARMED = "DISARMED"
    ARMED = "ARMED"
    ESTOP = "ESTOP"
    FAULT = "FAULT"


class SafetyError(RuntimeError):
    pass


@dataclass(frozen=True)
class SafetyLimits:
    """Normalized limits (configurable per test; never raw bytes)."""

    max_abs_steering: float = 1.0
    max_throttle: float = 0.3          # conservative default for early tests
    max_frame_age_s: float | None = 0.5  # None = no camera check (e.g. stand tests)
    min_confidence: float | None = None  # None = not used (no perception yet)

    def __post_init__(self) -> None:
        if not 0 <= self.max_abs_steering <= 1 or not 0 <= self.max_throttle <= 1:
            raise ValueError("limits must be within the normalized ranges")


@dataclass(frozen=True)
class Transition:
    t: float
    src: SafetyState
    dst: SafetyState
    reason: str


class SafetySupervisor:
    def __init__(self, output: LatestValue[ApprovedCommand],
                 limits: SafetyLimits | None = None) -> None:
        self.output = output
        self.limits = limits or SafetyLimits()
        self._state = SafetyState.DISARMED  # SR-01
        self._lock = threading.RLock()
        self._seq = 0
        self.transitions: deque[Transition] = deque(maxlen=1000)
        self.fault_reason = ""
        self._publish(Command.stop(), "init")

    @property
    def state(self) -> SafetyState:
        with self._lock:
            return self._state

    # ---- transitions -------------------------------------------------------
    def _go(self, dst: SafetyState, reason: str) -> None:
        src = self._state
        if src != dst:
            self._state = dst
            self.transitions.append(Transition(now(), src, dst, reason))
        if dst != SafetyState.ARMED:
            self._publish(Command.stop(), f"{dst.value}: {reason}")

    def arm(self, authorized: bool, reason: str = "operator") -> None:
        """SR-01/SR-09: arming requires an explicit authorization from the caller."""
        with self._lock:
            if not authorized:
                raise SafetyError("arming refused: no physical-test authorization")
            if self._state != SafetyState.DISARMED:
                raise SafetyError(f"arming refused in state {self._state.value}; acknowledge first")
            self._go(SafetyState.ARMED, reason)

    def disarm(self, reason: str = "operator") -> None:
        with self._lock:
            if self._state == SafetyState.ARMED:
                self._go(SafetyState.DISARMED, reason)
            else:
                self._publish(Command.stop(), f"disarm in {self._state.value}")

    def estop(self, reason: str = "operator") -> None:
        """SR-02: latches until acknowledge(); overrides everything."""
        with self._lock:
            self.fault_reason = reason
            self._go(SafetyState.ESTOP, reason)

    def fault(self, reason: str) -> None:
        with self._lock:
            if self._state == SafetyState.ESTOP:
                self._publish(Command.stop(), f"fault during ESTOP: {reason}")
                return
            self.fault_reason = reason
            self._go(SafetyState.FAULT, reason)

    def acknowledge(self, reason: str = "operator") -> None:
        """Explicit operator reset ESTOP/FAULT -> DISARMED (re-arm still required)."""
        with self._lock:
            if self._state in (SafetyState.ESTOP, SafetyState.FAULT):
                self.fault_reason = ""
                self._go(SafetyState.DISARMED, f"acknowledged: {reason}")

    # ---- per-cycle ---------------------------------------------------------
    def process(self, request: Command, frame_age_s: float | None = None,
                confidence: float | None = None, deadline_ok: bool = True) -> ApprovedCommand:
        """Validate one controller request and publish the approved command (SR-03/04)."""
        with self._lock:
            if self._state != SafetyState.ARMED:
                return self._publish(Command.stop(), self._state.value)
            lim = self.limits
            if not request.is_finite():
                self.fault("non-finite command")
            elif not deadline_ok:
                self.fault("controller deadline missed")
            elif lim.max_frame_age_s is not None and (
                    frame_age_s is None or not math.isfinite(frame_age_s)
                    or frame_age_s > lim.max_frame_age_s):
                self.fault(f"stale frame (age={frame_age_s})")
            elif lim.min_confidence is not None and (
                    confidence is None or not confidence >= lim.min_confidence):
                self.fault(f"low confidence ({confidence})")
            if self._state != SafetyState.ARMED:
                return self.output.get()  # type: ignore[return-value]  # stop already published
            s = max(-lim.max_abs_steering, min(lim.max_abs_steering, request.steering))
            t = max(0.0, min(lim.max_throttle, request.throttle))
            return self._publish(Command(s, t), "ok")

    def _publish(self, cmd: Command, reason: str) -> ApprovedCommand:
        self._seq += 1
        ac = ApprovedCommand(cmd, now(), self._seq, reason)
        self.output.publish(ac)
        return ac
