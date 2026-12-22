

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
