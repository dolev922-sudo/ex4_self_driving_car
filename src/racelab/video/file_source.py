"""Recorded-video frame iterator with real per-frame timestamps (KI-4: VFR recordings).

PyAV is preferred (exact PTS from the container). OpenCV is the fallback; its
``CAP_PROP_POS_MSEC`` is the demuxer timestamp for most MP4 files.
"""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class FileFrame:
    image: np.ndarray   # BGR uint8
    index: int          # 0-based decode order
    pts: float          # seconds, relative to the first frame


@dataclass(frozen=True)
class VideoInfo:
    path: str
    width: int
    height: int
    frame_count_hint: int | None
    avg_fps: float | None
    backend: str


def probe(path: str | Path) -> VideoInfo:
    import cv2
    c = cv2.VideoCapture(str(path))
    if not c.isOpened():
        raise FileNotFoundError(path)
    info = VideoInfo(str(path), int(c.get(cv2.CAP_PROP_FRAME_WIDTH)),
                     int(c.get(cv2.CAP_PROP_FRAME_HEIGHT)),
                     int(c.get(cv2.CAP_PROP_FRAME_COUNT)) or None,
                     float(c.get(cv2.CAP_PROP_FPS)) or None, "opencv")
    c.release()
    return info


def _iter_pyav(path: str) -> Iterator[FileFrame]:
    import av
    with av.open(path) as container:
        stream = container.streams.video[0]
        stream.codec_context.thread_type = "AUTO"  # offline: throughput matters, not latency
        t0: float | None = None
        last = -1.0
        for i, f in enumerate(container.decode(stream)):
            t = float(f.time) if f.time is not None else (last + 1 / 25 if last >= 0 else 0.0)
            if t0 is None:
                t0 = t
            rel = t - t0
            if rel <= last:  # guarantee strictly monotone timestamps
                rel = last + 1e-6
            last = rel
            yield FileFrame(f.to_ndarray(format="bgr24"), i, rel)


def _iter_opencv(path: str) -> Iterator[FileFrame]:
    import cv2
    c = cv2.VideoCapture(path)
    if not c.isOpened():
        raise FileNotFoundError(path)
    fps = c.get(cv2.CAP_PROP_FPS) or 25.0
    i, t0, last = 0, None, -1.0
    try:
        while True:
            ok, img = c.read()
            if not ok:
                break
            ms = c.get(cv2.CAP_PROP_POS_MSEC)
            t = ms / 1000.0 if ms and ms > 0 else i / fps
            if t0 is None:
                t0 = t
            rel = t - t0
            if rel <= last:
                rel = last + 1e-6
            last = rel
            yield FileFrame(img, i, rel)
            i += 1
    finally:
        c.release()


def iter_frames(path: str | Path, backend: str = "auto") -> tuple[Iterator[FileFrame], str]:
    """Return (iterator, backend_used)."""
    path = str(path)
    if backend in ("auto", "pyav"):
        try:
            import av  # noqa: F401
            return _iter_pyav(path), "pyav"
        except ImportError:
            if backend == "pyav":
                raise
    return _iter_opencv(path), "opencv"
