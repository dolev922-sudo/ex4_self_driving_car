"""Latest-value slot: the only hand-off primitive on the live control path (D-005).

Writers overwrite; readers get the freshest value without blocking on a backlog.
The number of values that were overwritten before anyone read them is counted, so
dropped frames are visible in statistics instead of silently queuing up.
"""

from __future__ import annotations

import threading
from typing import Generic, TypeVar

T = TypeVar("T")


class LatestValue(Generic[T]):
    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._value: T | None = None
        self._version = 0
        self._read_version = 0
        self._overwritten = 0

    def publish(self, value: T) -> None:
        with self._cond:
            if self._version > self._read_version:
                self._overwritten += 1
            self._value = value
            self._version += 1
            self._cond.notify_all()

    def get(self) -> T | None:
        """Return the current value (possibly the same one as last time)."""
        with self._cond:
            self._read_version = self._version
            return self._value

    def wait_new(self, after_version: int, timeout: float | None = None) -> tuple[T | None, int]:
        """Block until a value newer than ``after_version`` exists or timeout.

        Returns ``(value, version)``; on timeout the version is unchanged.
        """
        with self._cond:
            self._cond.wait_for(lambda: self._version > after_version, timeout=timeout)
            self._read_version = self._version
            return self._value, self._version

    @property
    def version(self) -> int:
        with self._cond:
            return self._version

    @property
    def overwritten(self) -> int:
        """Values replaced before being read (e.g. frames skipped by the consumer)."""
        with self._cond:
            return self._overwritten
