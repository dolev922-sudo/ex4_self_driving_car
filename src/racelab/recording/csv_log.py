"""Per-frame CSV logs (FR-09).

``frames.csv``  — exactly the assignment format: time,frame,wheel,speed (one row per
                 frame of the original video, time = frame PTS in seconds).
``debug.csv``   — diagnostics (lateral/heading error, confidence, stage timings).
"""

from __future__ import annotations

import csv
from pathlib import Path

ASSIGNMENT_COLUMNS = ["time", "frame", "wheel", "speed"]


class FrameCsv:
    def __init__(self, path: str | Path, columns: list[str] | None = None) -> None:
        self.columns = columns or ASSIGNMENT_COLUMNS
        self._f = open(path, "w", newline="", encoding="utf-8")
        self._w = csv.writer(self._f)
        self._w.writerow(self.columns)
        self.rows = 0

    def write(self, **values) -> None:
        row = []
        for c in self.columns:
            v = values.get(c, "")
            row.append(f"{v:.4f}" if isinstance(v, float) else v)
        self._w.writerow(row)
        self.rows += 1

    def close(self) -> None:
        self._f.close()

    def __enter__(self) -> "FrameCsv":
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()
