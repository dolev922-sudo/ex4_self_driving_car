"""Renderer, environment timing, closed loop and the privileged-access rule."""

import ast
from pathlib import Path

import numpy as np
import pytest

from racelab.core.types import Command
from racelab.perception.camera import CameraModel
from racelab.perception.classical import ClassicalLaneDetector, DetectorParams
from racelab.simulation.env import SimConfig, SimEnv
from racelab.simulation.render import CameraArtifacts, FpvRenderer, WorldMap
from racelab.simulation.runner import run_episode
from racelab.simulation.track import oval

ROOT = Path(__file__).resolve().parents[1]
CAM = CameraModel(0.032, 120.0, 0.555, camera_ahead_of_rear_axle_m=0.037)   # measured lens height (recovery R1)


def test_render_shapes_and_horizon():
    tr = oval()
    r = FpvRenderer(WorldMap(tr), CAM, 320, 180, artifacts=CameraArtifacts.off())
    x, y, h = tr.pose_at(0.2)
    img = r.render(x, y, h, clean=True)
    assert img.shape == (180, 320, 3) and img.dtype == np.uint8
    # rows well above the horizon are backdrop, the bottom (beside the dashed centre line) is road
    road = np.array(tr.style.road[::-1])
    assert np.abs(img[170, 130].astype(int) - road).sum() < 60
    assert np.abs(img[20, 160].astype(int) - road).sum() > 100


def test_rendered_frame_is_perceived_correctly():
    """Sim camera and perception share the camera model -> known offset is recovered."""
    tr = oval()
    r = FpvRenderer(WorldMap(tr), CAM, 640, 360, artifacts=CameraArtifacts.off())
    det = ClassicalLaneDetector(CAM, DetectorParams(work_width=640))
    for d in (-0.04, 0.03):
        det.reset()
        x, y, h = tr.pose_at(0.05, d)   # rear axle offset d (right) on the bottom straight
        for _ in range(4):
            est = det.detect(r.render(x, y, h, clean=True))
        xz = est.center_xz
        x_at = float(np.interp(0.2, xz[:, 1], xz[:, 0]))
        assert est.valid and abs(x_at - (-d)) < 0.015   # centre appears at -d in the car frame


def test_env_latency_semantics():
    cfg = SimConfig(video_latency=0.1, camera_fps=20)
    env = SimEnv(oval(), CAM, config=cfg, artifacts=CameraArtifacts.off(), seed=0)
    assert env.reset() is None                 # first frame not delivered yet
    seen = []
    for _ in range(6):
        f = env.step(Command.stop())
        if f is not None:
            seen.append(round(env.t - f.pts, 3))
    assert seen and all(abs(a - 0.1) < 1e-6 for a in seen)


def test_env_without_camera_counts_laps():
    env = SimEnv(oval(), CAM, render=False)
    env.reset(lateral=0.0, heading=0.0)
    for _ in range(40):
        env.step(Command(0.0, 0.5))
    assert env.ground_truth().v > 0.2 and env.laps.progress > 0.5


def test_closed_loop_oval_lap_without_departure():
    env = SimEnv(oval(), CAM, seed=1)
    r = run_episode(env, max_time=25.0, target_laps=1)
    assert r.laps == 1 and r.departures == 0 and r.valid, r
    assert r.lap_times[0] < 60.0 and r.mean_abs_lateral < 0.03


def test_controllers_and_perception_never_import_privileged():
    """CLAUDE.md hard rule: controllers must not access simulator ground truth."""
    for pkg in ("controllers", "perception", "safety", "hardware", "core", "calibration"):
        for f in (ROOT / "src" / "racelab" / pkg).rglob("*.py"):
            tree = ast.parse(f.read_text(encoding="utf-8"))
            for node in ast.walk(tree):
                names = []
                if isinstance(node, ast.Import):
                    names = [a.name for a in node.names]
                elif isinstance(node, ast.ImportFrom):
                    names = [node.module or ""]
                for n in names:
                    assert "simulation" not in n, f"{f} imports {n}"


@pytest.mark.parametrize("seed", [0, 1])
def test_artifacts_are_deterministic_per_seed(seed):
    tr = oval()
    w = WorldMap(tr)
    a = FpvRenderer(w, CAM, 160, 90, seed=seed).render(*tr.pose_at(0.1))
    b = FpvRenderer(w, CAM, 160, 90, seed=seed).render(*tr.pose_at(0.1))
    assert np.array_equal(a, b)
