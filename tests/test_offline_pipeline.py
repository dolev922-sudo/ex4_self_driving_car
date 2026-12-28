"""End-to-end offline pipeline on a small synthetic video (FR-06, FR-09)."""

import csv
import json

import cv2
import numpy as np
import pytest

from racelab.offline import process_video
from racelab.perception.camera import CameraModel
from racelab.video.file_source import iter_frames
from synth import render

CAM = CameraModel(0.032, 120.0, 0.555)   # measured lens height (recovery R1)
N = 30


@pytest.fixture(scope="module")
def video(tmp_path_factory):
    p = tmp_path_factory.mktemp("v") / "synth.avi"
    w = cv2.VideoWriter(str(p), cv2.VideoWriter_fourcc(*"MJPG"), 25, (640, 360))
    for i in range(N):
        w.write(render(CAM, offset_m=0.02 * np.sin(i / 5), seed=i))
    w.release()
    return p


@pytest.mark.parametrize("backend", ["opencv", "pyav"])
def test_file_source_pts_monotonic(video, backend):
    if backend == "pyav":
        pytest.importorskip("av")
    it, used = iter_frames(video, backend)
    frames = list(it)
    assert used == backend and len(frames) == N
    pts = [f.pts for f in frames]
    assert pts[0] == 0.0 and all(b > a for a, b in zip(pts, pts[1:]))
    assert abs(pts[1] - 0.04) < 0.005


def test_process_video_outputs(video, tmp_path):
    meta = process_video(video, tmp_path, CAM, progress=False, debug_mask=True)
    rows = list(csv.reader(open(tmp_path / "frames.csv", encoding="utf-8")))
    assert rows[0] == ["time", "frame", "wheel", "speed"]      # exact assignment format
    assert len(rows) - 1 == N == meta["frames_processed"] == meta["csv_rows"]
    times = [float(r[0]) for r in rows[1:]]
    assert all(b > a for a, b in zip(times, times[1:]))
    assert [int(r[1]) for r in rows[1:]] == list(range(N))
    for r in rows[1:]:
        assert 0.0 <= float(r[2]) <= 100.0 and 0.0 <= float(r[3]) <= 100.0
    cap = cv2.VideoCapture(str(tmp_path / "overlay.mp4"))
    assert int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) == N
    m = json.loads((tmp_path / "metadata.json").read_text())
    assert m["config"]["camera"]["status"] == "PROVISIONAL"
    dbg = list(csv.DictReader(open(tmp_path / "debug.csv", encoding="utf-8")))
    assert len(dbg) == N and float(dbg[-1]["confidence"]) > 0.5
