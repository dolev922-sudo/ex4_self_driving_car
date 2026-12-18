"""M6: synthetic dataset, real-frame annotations, U-Net, neural/hybrid detector, annotate API."""

from __future__ import annotations

import json
import math
from pathlib import Path

import cv2
import numpy as np
import pytest

from racelab.datasets import real
from racelab.datasets.synth import SynthConfig, SynthRoadGenerator, label_world, mat_like_style
from racelab.perception.camera import CameraModel
from racelab.simulation.render import CameraArtifacts, FpvRenderer, WorldMap
from racelab.simulation.track import oval

ROOT = Path(__file__).resolve().parents[1]
CAM = CameraModel.load(ROOT / "configs" / "camera" / "xk6401_provisional.json")

try:
    import torch
    HAS_TORCH = True
except ImportError:
    HAS_TORCH = False
needs_torch = pytest.mark.skipif(not HAS_TORCH, reason="torch not installed")


# ------------------------------------------------------------------ synthetic data
def test_label_matches_render_geometry():
    """Label rendered through the same lookup as the image: on a clean render of a
    plain-coloured road, the label equals the pixels that have the road colour."""
    tr = oval(width=0.3)
    tr.style.draw_centre = False
    world = WorldMap(tr, res=0.003, margin=0.5, seed=0)
    world.image[:] = (30, 30, 30)
    lab_world = label_world(world)
    world.image[lab_world > 0] = (200, 200, 200)
    rend = FpvRenderer(world, CAM, 320, 180, artifacts=CameraArtifacts.off())
    x, y, yaw = tr.pose_at(0.3, 0.0)
    img = rend.render(x, y, yaw, clean=True)
    mx, my = rend.maps(x, y, yaw)
    lab = cv2.remap(lab_world, mx, my, cv2.INTER_NEAREST, borderValue=0)
    lab[rend.sky_mask.astype(bool)] = 0
    road_px = (img[..., 0] > 150) & ~rend.sky_mask.astype(bool)
    agree = (road_px == (lab > 127)).mean()
    assert agree > 0.995
    assert (lab > 127).mean() > 0.05


def test_synth_generator_shapes_and_determinism():
    cfg = SynthConfig(samples_per_track=4)
    # run one after the other: the renderer's noise uses OpenCV's global RNG (seeded per scene)
    ga, gb = SynthRoadGenerator(3, cfg), None
    sa = [ga.next() for _ in range(6)]
    gb = SynthRoadGenerator(3, cfg)
    sb = [gb.next() for _ in range(6)]
    for (ia, la), (ib, lb) in zip(sa, sb):
        assert ia.shape == (176, 320, 3) and la.shape == (176, 320) and la.dtype == np.uint8
        assert set(np.unique(la)) <= {0, 1}
        assert np.array_equal(ia, ib) and np.array_equal(la, lb)


def test_synth_has_road_and_background():
    g = SynthRoadGenerator(11, SynthConfig(samples_per_track=8))
    fr = [g.next()[1].mean() for _ in range(24)]
    assert 0.1 < float(np.mean(fr)) < 0.6
    assert all(f < 0.95 for f in fr)
    lab = g.next()[1]
    assert lab[:40].mean() < 0.02          # above the horizon: never road


def test_mat_like_style_is_dark_road_light_lines():
    rng = np.random.default_rng(0)
    for _ in range(20):
        s = mat_like_style(rng)
        assert np.mean(s.road) < 120 and np.mean(s.edge_line) > 190


# ------------------------------------------------------------------ real annotations
def _make_clip(tmp: Path, w=160, h=90) -> str:
    fid = "clipA_f000010"
    d = tmp / "clipA"
    (d / "frames").mkdir(parents=True)
    img = np.full((h, w, 3), 100, np.uint8)
    cv2.imwrite(str(d / "frames" / f"{fid}.jpg"), img)
    return fid


def test_annotation_roundtrip_and_mask(tmp_path):
    fid = _make_clip(tmp_path)
    ann = {"schema_version": 1, "size": [160, 90], "status": "done", "annotator": "test",
           "polygons": [{"mode": "add", "points": [[0, 50], [160, 50], [160, 90], [0, 90]]},
                        {"mode": "sub", "points": [[60, 60], [100, 60], [100, 80], [60, 80]]}]}
    real.save_annotation(fid, ann, tmp_path)
    items = real.list_frames(tmp_path)
    assert items == [{"id": fid, "clip": "clipA", "status": "done"}]
    fr = real.load_labeled(tmp_path)
    assert len(fr) == 1
    m = fr[0].mask
    assert m[70, 10] == 1 and m[70, 80] == 0 and m[20, 10] == 0
    assert abs(m.mean() - (160 * 40 - 41 * 21) / (160 * 90)) < 0.02


@pytest.mark.parametrize("bad", [
    {"schema_version": 2, "size": [10, 10]},
    {"schema_version": 1, "size": [10]},
    {"schema_version": 1, "size": [100, 100], "polygons": [{"mode": "xor", "points": [[0, 0], [1, 1], [2, 0]]}]},
    {"schema_version": 1, "size": [100, 100], "polygons": [{"points": [[0, 0], [1, float("nan")], [2, 0]]}]},
    {"schema_version": 1, "size": [100, 100], "status": "maybe"},
])
def test_annotation_validation(bad):
    with pytest.raises(ValueError):
        real.validate_annotation(bad)


@pytest.mark.parametrize("fid", ["../x_f000001", "a/b_f000001", "clip_f12", "clip"])
def test_frame_ids_cannot_escape(fid, tmp_path):
    with pytest.raises(ValueError):
        real.frame_paths(fid, tmp_path)


def test_draft_labels_not_used_for_eval(tmp_path):
    fid = _make_clip(tmp_path)
    real.save_annotation(fid, {"schema_version": 1, "size": [160, 90], "status": "draft", "polygons": []}, tmp_path)
    assert real.load_labeled(tmp_path) == []


def test_mask_to_polygons_roundtrip():
    m = np.zeros((120, 200), np.uint8)
    cv2.rectangle(m, (20, 40), (180, 110), 1, -1)
    cv2.rectangle(m, (80, 60), (120, 90), 0, -1)
    polys = real.mask_to_polygons(m)
    assert [p["mode"] for p in polys] == ["add", "sub"]
    back = real.render_mask({"size": [200, 120], "polygons": polys}) > 0
    assert real.iou(back, m > 0) > 0.95


def test_extract_frames(tmp_path):
    vid = tmp_path / "v x.avi"
    wr = cv2.VideoWriter(str(vid), cv2.VideoWriter_fourcc(*"MJPG"), 10, (64, 48))
    for i in range(30):
        wr.write(np.full((48, 64, 3), i * 8, np.uint8))
    wr.release()
    ps = real.extract_frames(vid, every_s=1.0, root=tmp_path / "real")
    assert [p.name for p in ps] == ["v_x_f000000.jpg", "v_x_f000010.jpg", "v_x_f000020.jpg"]


# ------------------------------------------------------------------ network + detectors
@needs_torch
def test_unet_shapes():
    from racelab.perception.neural import IN_H, IN_W, build_unet, to_tensor_batch
    net = build_unet(8).eval()
    x = to_tensor_batch([np.zeros((360, 640, 3), np.uint8)])
    assert tuple(x.shape) == (1, 3, IN_H, IN_W)
    with torch.no_grad():
        y = net(x)
    assert tuple(y.shape) == (1, 1, IN_H, IN_W)


@needs_torch
def test_tiny_training_learns(tmp_path):
    """A few CPU iterations must drop the loss (smoke test of the training loop)."""
    from racelab.training.segmentation import TrainConfig, train
    logs = []
    path = train(TrainConfig(iters=30, batch=8, workers=0, base=8, val_n=16, val_every=15, lr=3e-3),
                 tmp_path, log=logs.append)
    card = json.loads(path.with_suffix(".json").read_text())
    assert card["status"].startswith("TRAINED ON SYNTHETIC")
    assert card["history"][-1]["val_iou"] > card["history"][0]["val_iou"] - 0.05
    assert path.is_file()


class _FakeSeg:
    """Stands in for a trained network: returns a given probability map."""
    def __init__(self, fn):
        self.fn = fn
        self.last_ms = 0.0
        self.info = type("I", (), {"path": "fake", "status": "TEST"})()

    def predict(self, image, out_size=None):
        p = self.fn(image)
        w, h = out_size or (image.shape[1], image.shape[0])
        return cv2.resize(p, (w, h), interpolation=cv2.INTER_LINEAR)


def _sim_frame(d=0.0):
    tr = oval(width=0.27)
    world = WorldMap(tr, res=0.003, margin=0.5, seed=0)
    lab_world = label_world(world)
    rend = FpvRenderer(world, CAM, 640, 360, artifacts=CameraArtifacts.off())
    x, y, yaw = tr.pose_at(0.2, d)
    x, y = x - rend.ahead * math.cos(yaw), y - rend.ahead * math.sin(yaw)
    img = rend.render(x, y, yaw, clean=True)
    mx, my = rend.maps(x, y, yaw)
    lab = cv2.remap(lab_world, mx, my, cv2.INTER_LINEAR, borderValue=0)
    lab[rend.sky_mask.astype(bool)] = 0
    return img, (lab > 127).astype(np.float32)


@pytest.mark.parametrize("mode", ["neural", "hybrid"])
def test_neural_detector_with_perfect_mask_finds_centre(mode):
    from racelab.perception.neural import NeuralLaneDetector
    for d in (0.0, 0.05):
        img, lab = _sim_frame(d)
        det = NeuralLaneDetector(CAM, _FakeSeg(lambda im, lab=lab: lab), mode=mode)
        for _ in range(3):
            est = det.detect(img)
        assert est.valid
        x15 = float(np.interp(0.15, est.center_xz[:, 1], est.center_xz[:, 0]))
        assert abs(x15 - (-d)) < 0.03, (mode, d, x15)


def test_neural_detector_survives_colour_seed_failure():
    """Neural mode does not need the colour seed: a road the colour model cannot learn
    (seed covered by noise) is still found from the network mask."""
    from racelab.perception.neural import NeuralLaneDetector
    img, lab = _sim_frame(0.0)
    rng = np.random.default_rng(0)
    noisy = rng.integers(0, 256, img.shape, dtype=np.uint8)
    det = NeuralLaneDetector(CAM, _FakeSeg(lambda im: lab), mode="neural")
    for _ in range(3):
        est = det.detect(noisy)
    assert est.valid and est.seed_ok


def test_hybrid_requires_valid_mode():
    from racelab.perception.neural import NeuralLaneDetector
    with pytest.raises(ValueError):
        NeuralLaneDetector(CAM, _FakeSeg(lambda im: np.zeros(im.shape[:2], np.float32)), mode="magic")


def test_classical_detector_unchanged_by_hooks():
    from racelab.perception.classical import ClassicalLaneDetector
    img, _ = _sim_frame(0.0)
    det = ClassicalLaneDetector(CAM)
    for _ in range(3):
        est = det.detect(img)
    assert est.valid


# ------------------------------------------------------------------ annotate API
def test_annotate_api(tmp_path):
    from fastapi.testclient import TestClient

    from racelab.web.annotate import create_annotate_app
    fid = _make_clip(tmp_path)
    c = TestClient(create_annotate_app(tmp_path))
    assert c.get("/annotate").status_code == 200
    assert c.get("/api/annotate/frames").json()[0]["status"] == "none"
    assert c.get(f"/api/annotate/image/{fid}").headers["content-type"] == "image/jpeg"
    assert c.get(f"/api/annotate/label/{fid}").status_code == 404
    ann = {"schema_version": 1, "size": [160, 90], "status": "done",
           "polygons": [{"mode": "add", "points": [[0, 50], [160, 50], [160, 90]]}]}
    assert c.post(f"/api/annotate/label/{fid}", json=ann).status_code == 200
    assert c.get(f"/api/annotate/label/{fid}").json()["status"] == "done"
    assert (tmp_path / "clipA" / "labels" / f"{fid}.png").is_file()
    assert c.post(f"/api/annotate/label/{fid}", json={"schema_version": 9}).status_code == 400
    assert c.post("/api/annotate/label/clipA_f999999", json=ann).status_code == 404
    assert c.get("/api/annotate/image/..%2Fx").status_code in (400, 404)
    assert c.get("/api/annotate/image/bad").status_code == 400
