"""Frame sources with a dedicated grab thread and a latest-frame slot (D-005).

Backends for the M1 latency benchmark:
  * ``opencv``  — cv2.VideoCapture(FFmpeg) with OPENCV_FFMPEG_CAPTURE_OPTIONS
  * ``pyav``    — PyAV with low-delay demuxer/decoder options (optional dependency)
Both read as fast as frames arrive and only publish the newest frame, so a slow
consumer causes counted drops instead of a growing backlog (KI-2).
"""

from __future__ import annotations

import os
import threading
from dataclasses import dataclass, field

from racelab.core.clock import now
from racelab.core.latest import LatestValue
from racelab.core.types import Frame

DEFAULT_RTSP_URL = "rtsp://172.16.11.1/live/ch00_1"  # VERIFIED-CODE + VERIFIED-USER


@dataclass
class SourceStats:
    frames: int = 0
    errors: int = 0
    opened: bool = False
    t_open_s: float | None = None        # time to first frame
    last_error: str = ""
    intervals: list[float] = field(default_factory=list)  # bounded ring (last 2000)

    def add_interval(self, dt: float) -> None:
        self.intervals.append(dt)
        if len(self.intervals) > 2000:
            del self.intervals[:1000]


class ThreadedSource:
    """Base: subclasses implement ``_open`` and ``_read`` (-> (image, pts) or None)."""

    name = "base"

    def __init__(self, url: str) -> None:
        self.url = url
        self.slot: LatestValue[Frame] = LatestValue()
        self.stats = SourceStats()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name=f"src-{self.name}", daemon=True)

    def start(self) -> "ThreadedSource":
        self._thread.start()
        return self

    def latest(self) -> Frame | None:
        return self.slot.get()

    def _open(self) -> None:
        raise NotImplementedError

    def _read(self):  # pragma: no cover - interface
        raise NotImplementedError

    def _close(self) -> None:
        pass

    def _run(self) -> None:
        t0 = now()
        try:
            self._open()
        except Exception as e:  # report, never crash the caller
            self.stats.last_error = f"open failed: {e!r}"
            self.stats.errors += 1
            return
        last_t: float | None = None
        idx = 0
        try:
            while not self._stop.is_set():
                try:
                    got = self._read()
                except StopIteration:
                    self.stats.last_error = "end of stream"
                    break
                except Exception as e:
                    self.stats.errors += 1
                    self.stats.last_error = repr(e)
                    break
                if got is None:
                    self.stats.errors += 1
                    if self.stats.errors > 50:
                        self.stats.last_error = "too many empty reads"
                        break
                    continue
                img, pts = got
                t = now()
                if not self.stats.opened:
                    self.stats.opened = True
                    self.stats.t_open_s = t - t0
                if last_t is not None:
                    self.stats.add_interval(t - last_t)
                last_t = t
                self.slot.publish(Frame(img, idx, t, pts))
                idx += 1
                self.stats.frames = idx
        finally:
            self._close()

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=3.0)


class OpenCvSource(ThreadedSource):
    name = "opencv"

    def __init__(self, url: str, ffmpeg_options: str | None = "rtsp_transport;udp|fflags;nobuffer|flags;low_delay|max_delay;0") -> None:
        super().__init__(url)
        self.ffmpeg_options = ffmpeg_options
        self._cap = None

    def _open(self) -> None:
        import cv2
        if self.ffmpeg_options:
            os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = self.ffmpeg_options
        self._cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG)
        if not self._cap.isOpened():
            raise RuntimeError(f"cannot open {self.url}")

    def _read(self):
        import cv2
        ok, img = self._cap.read()
        if not ok:
            return None
        pos = self._cap.get(cv2.CAP_PROP_POS_MSEC)
        return img, (pos / 1000.0 if pos and pos > 0 else None)

    def _close(self) -> None:
        if self._cap is not None:
            self._cap.release()


class PyAvSource(ThreadedSource):
    name = "pyav"

    def __init__(self, url: str, transport: str = "udp", thread_count: int = 1) -> None:
        super().__init__(url)
        self.transport = transport
        self.thread_count = thread_count
        self._container = None
        self._frames = None

    def _open(self) -> None:
        import av  # optional dependency: pip install av
        opts = {"rtsp_transport": self.transport, "fflags": "nobuffer", "flags": "low_delay",
                "max_delay": "0", "reorder_queue_size": "0", "probesize": "32768",
                "analyzeduration": "0"}
        self._container = av.open(self.url, options=opts, timeout=5.0)
        stream = self._container.streams.video[0]
        stream.codec_context.thread_type = "SLICE"  # frame threading adds whole frames of delay
        stream.codec_context.thread_count = self.thread_count
        self._frames = self._container.decode(stream)

    def _read(self):
        f = next(self._frames)
        return f.to_ndarray(format="bgr24"), (float(f.time) if f.time is not None else None)

    def _close(self) -> None:
        if self._container is not None:
            self._container.close()


BACKENDS = {"opencv": OpenCvSource, "pyav": PyAvSource}


def make_source(backend: str, url: str = DEFAULT_RTSP_URL, **kw) -> ThreadedSource:
    try:
        return BACKENDS[backend](url, **kw)
    except KeyError:
        raise ValueError(f"unknown backend {backend!r}; choose from {sorted(BACKENDS)}") from None
