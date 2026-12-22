"""Dry runs of the stand-test CLI against the in-process mock car (no hardware)."""

import importlib.util
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))


def load():
    spec = importlib.util.spec_from_file_location("stand_test", ROOT / "scripts" / "stand_test.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture
def st(tmp_path, monkeypatch):
    mod = load()
    monkeypatch.setattr(mod, "ROOT", tmp_path)  # logs go to tmp
    return mod


def test_diff_mock(st):
    out = st.main(["--mock", "--auto", "diff", "--case-seconds", "0.3"])
    assert [r["case"] for r in out["results"]][:4] == [
        "A_instructor_baseline", "B_no_rtsp", "C_burst_5_packets", "D_rate_50hz"]


def test_steer_sweep_mock(st):
    out = st.main(["--mock", "--auto", "steer-sweep", "--start", "60", "--end", "80",
                   "--step", "10", "--hold", "0.05"])
    assert [r["steer_raw"] for r in out["steps"]] == [60, 70, 80]


def test_throttle_steps_mock(st):
    out = st.main(["--mock", "--auto", "throttle-steps", "--max-raw", "131", "--hold", "0.05"])
    assert [r["throttle_raw"] for r in out["steps"]] == [129, 130, 131]


def test_failsafe_mock_worst_case_keeps_driving(st):
    out = st.main(["--mock", "--auto", "failsafe", "--drive-seconds", "0.3", "--silence", "0.4"])
    assert out["mock_throttle_during_silence"]
    assert all(thr == 138 for _, thr in out["mock_throttle_during_silence"])


def test_failsafe_mock_with_firmware_timeout(st):
    out = st.main(["--mock", "--mock-failsafe", "0.1", "--auto", "failsafe",
                   "--drive-seconds", "0.3", "--silence", "0.5"])
    assert out["mock_throttle_during_silence"][-1][1] == 128


def test_physical_requires_confirmation(st):
    with pytest.raises(SystemExit):
        st.main(["diff"])
    with pytest.raises(SystemExit):
        st.main(["--auto", "--i-confirm-wheels-off-ground", "diff"])


def test_circle_mock_runs_both_sides_and_stops(st):
    out = st.main(["--mock", "--auto", "circle", "--seconds", "0.2", "--pause", "0.1", "--countdown", "0.1"])
    dst = [str(tr["dst"]).lower() for tr in out["transitions"]]
    assert any("armed" in d and "dis" not in d for d in dst)     # it drove ...
    assert "estop" in dst[-1]                                     # ... and ended latched stopped


def test_circle_physical_needs_floor_confirmation(st):
    with pytest.raises(SystemExit):
        st.main(["circle"])                                   # no --i-confirm-safe-environment
    with pytest.raises(SystemExit):
        st.main(["--i-confirm-wheels-off-ground", "circle"])  # the stand flag is not enough


def test_speed_mock_sends_exact_raw_values_and_stops(st):
    out = st.main(["--mock", "--auto", "speed", "--raws", "134,150,160", "--seconds", "0.2",
                   "--countdown", "0.05"])
    assert [r["raw_sent"][1] for r in out["steps"]] == [134, 150, 160]
    assert "estop" in str(out["transitions"][-1]["dst"]).lower()


def test_speed_physical_needs_floor_confirmation_and_range(st):
    with pytest.raises(SystemExit):
        st.main(["speed"])
    with pytest.raises(SystemExit):
        st.main(["--mock", "--auto", "speed", "--raws", "201"])
