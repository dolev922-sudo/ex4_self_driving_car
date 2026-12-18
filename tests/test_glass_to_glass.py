import numpy as np

from racelab.video.glass_to_glass import LatencyMatcher, roi_brightness


def simulate(latency, toggle_times, fps=20.0, noise=5.0, t_end=None, seed=0):
    """Synthetic camera: sees the screen state `latency` s late, sampled at fps."""
    rng = np.random.default_rng(seed)
    m = LatencyMatcher(calibrate_frames=10)
    t_end = t_end or toggle_times[-1] + latency + 1.0
    events = sorted(toggle_times)
    for i, tt in enumerate(events):
        m.on_toggle(tt, is_white=(i % 2 == 0))
    t = 0.0
    while t < t_end:
        seen = [i for i, tt in enumerate(events) if tt <= t - latency]
        white = bool(seen) and (seen[-1] % 2 == 0)
        b = (230.0 if white else 20.0) + rng.normal(0, noise)
        m.on_frame(t, b)
        t += 1.0 / fps
    return m


def test_recovers_known_latency_within_one_frame():
    toggles = [2.0 + 2.5 * k for k in range(12)]
    m = simulate(0.4, toggles)
    s = m.summary()
    assert s["n"] >= 10
    assert 400 <= s["median_ms"] <= 400 + 50 + 1   # quantised by the 50 ms frame period


def test_recovers_long_latency_like_instructor_code():
    toggles = [2.0 + 2.6 * k for k in range(10)]
    m = simulate(1.06, toggles)
    assert m.summary()["n"] >= 8
    assert 1060 <= m.summary()["median_ms"] <= 1111


def test_no_pattern_no_samples():
    m = LatencyMatcher(calibrate_frames=10)
    for i in range(100):
        m.on_frame(i * 0.05, 120.0 + (i % 3))
    assert m.summary()["n"] == 0


def test_roi_brightness():
    img = np.zeros((100, 100, 3), np.uint8)
    img[40:60, 40:60] = 255
    assert roi_brightness(img, (40, 40, 20, 20)) == 255
    assert roi_brightness(img) == 255 * 400 / 10000


def test_auto_exposure_drift_is_not_paired_with_an_old_toggle():
    """Owner run 2026-12-17: every other sample was ~3.3 s. A steady white patch that the
    camera's auto-exposure darkens below the threshold must not be matched to the
    previous black toggle (that reports latency + one toggle period)."""
    m = LatencyMatcher(calibrate_frames=5)
    for k in range(5):  # calibrate on a real pattern
        m.on_frame(k * 0.05, 20.0 if k % 2 else 230.0)
    m._state = False
    m.on_toggle(1.0, is_white=False)     # black (already black on camera)
    m.on_toggle(3.0, is_white=True)      # white
    assert abs(m.on_frame(3.15, 230.0) - 0.15) < 1e-9   # genuine: 150 ms
    assert m.on_frame(4.0, 20.0) is None  # exposure drift, no new toggle -> rejected
    assert m.unmatched == 1
    assert m.on_frame(4.2, 230.0) is None  # drifts back: still no fresh white toggle
    m.on_toggle(5.5, is_white=False)
    m.on_frame(5.6, 230.0)
    assert abs(m.on_frame(5.65, 20.0) - 0.15) < 1e-9    # next genuine transition
    assert m.samples == [0.15, 0.15] or all(abs(s - 0.15) < 1e-9 for s in m.samples)
