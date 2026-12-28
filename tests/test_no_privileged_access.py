"""Controllers, perception and the live path never touch simulator ground truth or the oracle."""

import re
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[1] / "src" / "racelab"
FORBIDDEN = re.compile(r"simulation\.privileged|simulation\.oracle|ground_truth\(|OracleDriver|GroundTruth")
GUARDED = ["controllers", "perception", "live", "web", "safety", "hardware", "video", "drawdrive", "overhead"]
# Evaluator-side uses (lap counter / display of the simulated plant; never passed to a controller).
ALLOWED = {("live/plants.py", "def info")}


@pytest.mark.parametrize("pkg", GUARDED)
def test_package_has_no_privileged_access(pkg):
    bad = []
    for f in (SRC / pkg).rglob("*.py"):
        rel = f.relative_to(SRC).as_posix()
        func = ""
        for i, line in enumerate(f.read_text(encoding="utf-8").splitlines(), 1):
            if line.lstrip().startswith("def "):
                func = line.strip().split("(")[0]
            if (rel, func) in ALLOWED:
                continue
            if FORBIDDEN.search(line) and not line.lstrip().startswith("#"):
                bad.append(f"{f.relative_to(SRC)}:{i}: {line.strip()}")
    assert not bad, "privileged access on the driving path:\n" + "\n".join(bad)


def test_oracle_completes_an_easy_oval():
    from racelab.perception.camera import CameraModel
    from racelab.simulation.env import SimConfig, SimEnv
    from racelab.simulation.oracle import OracleDriver, run_oracle
    from racelab.simulation.track import oval
    from racelab.simulation.vehicle import VehicleParams
    tr = oval()
    vp = VehicleParams()
    cam = CameraModel.load(SRC.parents[1] / "configs/camera/xk6401_provisional.json")
    env = SimEnv(tr, cam, vehicle=vp, config=SimConfig(), render=False)
    r = run_oracle(env, OracleDriver(tr, vp, speed_mps=0.3, lookahead_m=0.15), max_time=120)
    assert r["valid"] and r["laps"] == 1 and r["departures"] == 0
    assert "never scored" in r["label"]
