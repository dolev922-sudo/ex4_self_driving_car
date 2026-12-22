

def test_along_road_accepts_dash_rejects_cross_line():
    from racelab.perception.classical import _along_road
    import numpy as np
    t = np.linspace(0, 1, 20)
    dash = list(zip(0.002 * np.sin(7 * t), 0.20 + 0.03 * t))           # elongated along z
    cross = list(zip(-0.02 + 0.04 * t, 0.20 + 0.002 * np.sin(7 * t)))  # elongated across the road
    blob = list(zip(0.01 * np.cos(6 * t), 0.2 + 0.01 * np.sin(6 * t)))  # round
    assert _along_road(dash, 0.0, 2.0, 35.0)
    assert not _along_road(cross, 0.0, 2.0, 35.0)
    assert not _along_road(blob, 0.0, 2.0, 35.0)
    assert _along_road(list(zip(0.03 * t, 0.2 + 0.03 * t)), 1.0, 2.0, 35.0)   # follows a 45 deg road


def _dash(x, z, h_deg, n=8, length=0.025):
    import numpy as np
    h = np.radians(h_deg)
    t = np.linspace(-length / 2, length / 2, n)
    cells = list(zip(x + t * np.sin(h), z + t * np.cos(h)))
    return (float(x), float(z), cells)


def test_dash_chain_detects_sharp_left_turn():
    from racelab.perception.camera import CameraModel
    from racelab.perception.classical import ClassicalLaneDetector, DetectorParams, _chain_turn
    det = ClassicalLaneDetector(CameraModel.load("configs/camera/xk6401_provisional.json"),
                                DetectorParams())
    # dashed line bending left (values from the hallway race 2026-12-22, frame 342)
    ds = [_dash(0.028, 0.07, -32), _dash(0.011, 0.09, -33), _dash(-0.006, 0.12, -37),
          _dash(-0.023, 0.14, -53), _dash(-0.048, 0.15, -56), _dash(0.20, 0.30, 0)]
    chain = det._dash_chain(ds, [ds[0]])
    assert len(chain) == 5                        # the far stray blob is not linked
    side, dist, kind = _chain_turn(chain, 60.0)
    assert side == -1 and kind == "chain" and 0.1 < dist < 0.2


def test_dash_chain_straight_gives_no_turn():
    from racelab.perception.camera import CameraModel
    from racelab.perception.classical import ClassicalLaneDetector, DetectorParams, _chain_turn
    det = ClassicalLaneDetector(CameraModel.load("configs/camera/xk6401_provisional.json"),
                                DetectorParams())
    ds = [_dash(0.0, z, 0) for z in (0.06, 0.10, 0.14, 0.18)]
    chain = det._dash_chain(ds, [ds[0]])
    assert len(chain) == 4 and _chain_turn(chain, 60.0) is None


def test_seed_component_turns_on_after_dashes_seen(monkeypatch):
    import numpy as np
    from racelab.perception import classical as C
    from racelab.perception.camera import CameraModel
    det = C.ClassicalLaneDetector(CameraModel.load("configs/camera/xk6401_provisional.json"),
                                  C.DetectorParams(seed_component_auto_frames=10))
    calls = []
    orig = C._seed_component
    monkeypatch.setattr(C, "_seed_component", lambda *a: calls.append(1) or orig(*a))
    img = np.full((360, 640, 3), (180, 120, 230), np.uint8)
    det.detect(img)
    assert not calls                                  # no dashed line seen yet: off
    det._dash_frames = det.p.seed_component_auto_frames
    det.detect(img)
    assert calls                                      # dashed mat: only road reachable from the car
