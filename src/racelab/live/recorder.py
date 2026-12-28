"""Per-race experiment directory (FR-09, FR-24).

    recordings/races/<YYYYmmdd_HHMMSS>_<plant>/
        meta.json        config snapshot: plant, controller spec, perception, session
                         config, camera / vehicle profile, git revision, start/end, result
        race.csv         assignment format: time,frame,wheel,speed (one row per frame)
        telemetry.csv    + steering, throttle, confidence, valid, state, mode, lap, on_road,
                         frame_age_ms, perception_ms, control_ms, loop_hz (latency breakdown)
        original.mp4     camera frames as received
        overlay.mp4      frames with the lane overlay (what the Live page shows)

Writing happens in its own thread behind a *bounded* queue (D-005): the control loop
never waits for the disk; when the queue is full a frame is dropped and counted in
meta.json (``dropped_frames``) so a recording is never silently incomplete.
"""

from __future__ import annotations

import json
import queue
import subprocess
import threading
import time
from fractions import Fraction
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
RACES_DIR = ROOT / "recordings" / "races"
TELEMETRY_COLS = ["time", "frame", "wheel", "speed", "steering", "throttle", "confidence", "valid",
                  "state", "mode", "laps", "on_road", "frame_age_ms", "perception_ms", "control_ms",
                  "loop_hz"]


class _VideoWriter:
    """H.264 MP4 via PyAV (plays in browsers); falls back to OpenCV mp4v without PyAV.

    Every frame keeps its own time (variable frame rate), so 60 s of driving play as 60 s.
    The OpenCV fallback cannot do that and uses the nominal rate."""

    def __init__(self, path: Path, fps: float, size: tuple[int, int]) -> None:
        w, h = size
        self._av = None
        try:
            import av
            self._av = av.open(str(path), "w", options={"movflags": "+faststart"})
            s = self._av.add_stream("libx264", rate=int(round(fps)))
            cc = s.codec_context
            cc.width, cc.height, cc.pix_fmt = w - w % 2, h - h % 2, "yuv420p"
            cc.time_base = Fraction(1, 1000)
            cc.options = {"preset": "ultrafast", "crf": "23"}
            self._pts = -1
            self._stream, self._wh = s, (cc.width, cc.height)
        except Exception:
            if self._av is not None:
                self._av.close()
            self._av = None
            self._cv = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))

    def write(self, img: np.ndarray, t: float) -> None:
        if self._av is None:
            self._cv.write(img)
            return
        import av
        w, h = self._wh
        frame = av.VideoFrame.from_ndarray(np.ascontiguousarray(img[:h, :w]), format="bgr24")
        self._pts = max(self._pts + 1, round(t * 1000))          # ms, strictly increasing
        frame.pts, frame.time_base = self._pts, Fraction(1, 1000)
        for pkt in self._stream.encode(frame):
            self._av.mux(pkt)

    def release(self) -> None:
        if self._av is None:
            self._cv.release()
            return
        for pkt in self._stream.encode():
            self._av.mux(pkt)
        self._av.close()


def git_rev() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, text=True,
                                       stderr=subprocess.DEVNULL).strip()
    except Exception:
        return "unknown"


class RaceRecorder:
    def __init__(self, meta: dict, root: Path = RACES_DIR, fps: float = 20.0, queue_size: int = 120,
                 video: bool = True) -> None:
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.dir = Path(root) / f"{stamp}_{meta.get('plant', 'x')}"
        n = 1
        while self.dir.exists():
            n += 1
            self.dir = Path(root) / f"{stamp}_{meta.get('plant', 'x')}_{n}"
        self.dir.mkdir(parents=True)
        self.meta = {**meta, "id": self.dir.name, "start_wall": time.strftime("%Y-%m-%dT%H:%M:%S"),
                     "git": git_rev(), "fps_nominal": fps, "dropped_frames": 0, "frames": 0}
        self.fps, self.video = fps, video
        self._q: queue.Queue = queue.Queue(maxsize=queue_size)
        self._race = open(self.dir / "race.csv", "w", newline="", encoding="utf-8")
        self._race.write("time,frame,wheel,speed\n")
        self._tel = open(self.dir / "telemetry.csv", "w", newline="", encoding="utf-8")
        self._tel.write(",".join(TELEMETRY_COLS) + "\n")
        self._writers: dict[str, _VideoWriter] = {}
        self._t0: float | None = None
        self._closed = False
        self._write_meta()
        self._thread = threading.Thread(target=self._run, name="race-recorder", daemon=True)
        self._thread.start()

    # ------------------------------------------------------------------ producer (control thread)
    def add(self, t: float, frame_index: int, original: np.ndarray | None, overlay: np.ndarray | None,
            tel: dict) -> None:
        if self._closed:
            return
        if self._t0 is None:
            self._t0 = t
        try:
            self._q.put_nowait((t - self._t0, frame_index, original, overlay, tel))
        except queue.Full:
            self.meta["dropped_frames"] += 1

    def close(self, result: dict | None = None) -> Path:
        if self._closed:
            return self.dir
        self._closed = True
        self._q.put(None)
        self._thread.join(timeout=30)
        self.meta["end_wall"] = time.strftime("%Y-%m-%dT%H:%M:%S")
        if result:
            self.meta["result"] = result
        self._write_meta()
        return self.dir

    # ------------------------------------------------------------------ consumer (writer thread)
    def _run(self) -> None:
        while True:
            item = self._q.get()
            if item is None:
                break
            t, idx, orig, ovl, tel = item
            self._race.write(f"{t:.3f},{idx},{tel.get('wheel_pct', 0):.1f},{tel.get('speed_pct', 0):.1f}\n")
            row = [f"{t:.3f}", str(idx), f"{tel.get('wheel_pct', 0):.1f}", f"{tel.get('speed_pct', 0):.1f}",
                   f"{tel.get('steering', 0):.3f}", f"{tel.get('throttle', 0):.3f}",
                   f"{tel.get('confidence', 0):.3f}", str(int(bool(tel.get('valid', False)))),
                   str(tel.get("state", "")), str(tel.get("mode", "")), str(tel.get("laps", "")),
                   str(tel.get("on_road", "")),
                   "" if tel.get("frame_age_ms") is None else str(tel.get("frame_age_ms")),
                   str(tel.get("perception_ms", "")), str(tel.get("control_ms", "")),
                   str(tel.get("loop_hz", ""))]
            self._tel.write(",".join(row) + "\n")
            if self.video:
                for name, img in (("original", orig), ("overlay", ovl)):
                    if img is None:
                        continue
                    w = self._writers.get(name)
                    if w is None:
                        h, wd = img.shape[:2]
                        w = _VideoWriter(self.dir / f"{name}.mp4", self.fps, (wd, h))
                        self._writers[name] = w
                    w.write(img, t)
            self.meta["frames"] += 1
        self._race.close()
        self._tel.close()
        for w in self._writers.values():
            w.release()

    def _write_meta(self) -> None:
        (self.dir / "meta.json").write_text(json.dumps(self.meta, indent=2, default=str), encoding="utf-8")


def list_races(root: Path = RACES_DIR) -> list[dict]:
    out = []
    if not root.is_dir():
        return out
    for d in sorted(root.iterdir(), reverse=True):
        mf = d / "meta.json"
        if not mf.is_file():
            continue
        try:
            m = json.loads(mf.read_text(encoding="utf-8"))
        except Exception:
            continue
        out.append({k: m.get(k) for k in ("id", "plant", "controller", "perception", "mode", "start_wall",
                                          "end_wall", "frames", "dropped_frames", "result")})
    return out
