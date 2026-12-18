"""Live web page server (M4 minimal Live page).

Simulator (default, safe):
    python scripts/live_server.py --sim [--seed 3] [--oval] [--latency 0.1]
    -> open http://127.0.0.1:8000

Real car (ONLY with owner approval, per docs/HIL_STAND_PROCEDURE.md; stand first):
    python scripts/live_server.py --car --i-confirm-safe-environment [--bind-ip <laptop ip>]
        [--backend pyav|opencv] [--max-throttle 0.3]
The car starts DISARMED (stop packets only). Start in the page asks for confirmation.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import _bootstrap  # noqa: F401
import uvicorn

from racelab.core.latest import LatestValue
from racelab.live.plants import CarPlant, SimPlant
from racelab.live.session import LiveSession, SessionConfig
from racelab.web.app import create_app

ROOT = Path(__file__).resolve().parents[1]


def load_specs() -> dict:
    out = {}
    for f in (ROOT / "configs" / "controllers").glob("*.json"):
        d = json.loads(f.read_text())
        out[d["name"]] = d
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--sim", action="store_true", help="simulator plant (default)")
    g.add_argument("--car", action="store_true", help="real car plant (needs --i-confirm-safe-environment)")
    ap.add_argument("--i-confirm-safe-environment", action="store_true")
    ap.add_argument("--seed", type=int, default=3)
    ap.add_argument("--oval", action="store_true")
    ap.add_argument("--track-file", default=None, help="Track Studio JSON (e.g. tracks/class_mat.json)")
    ap.add_argument("--latency", type=float, default=0.15, help="sim video latency / car latency estimate (s)")
    ap.add_argument("--backend", default="pyav", choices=["pyav", "opencv"])
    ap.add_argument("--bind-ip", default=None)
    ap.add_argument("--max-throttle", type=float, default=None)
    ap.add_argument("--controller", default="pure_pursuit")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8000)
    a = ap.parse_args()

    if a.car:
        if not a.i_confirm_safe_environment:
            sys.exit("refusing: --car requires --i-confirm-safe-environment (owner approval, stand first)")
        if input("Type CAR to connect to the real car (it starts DISARMED): ").strip() != "CAR":
            sys.exit("aborted")
        slot = LatestValue()
        plant = CarPlant(slot, backend=a.backend, bind_ip=a.bind_ip)
        cfg = SessionConfig(max_throttle=a.max_throttle if a.max_throttle is not None else 0.3,
                            video_latency_estimate_s=a.latency)
        session = LiveSession(plant, cfg, command_slot=slot, controller=a.controller, controller_specs=load_specs())
    else:
        plant = SimPlant(seed=a.seed, video_latency=a.latency, oval_track=a.oval, track_file=a.track_file)
        cfg = SessionConfig(max_throttle=a.max_throttle if a.max_throttle is not None else 1.0,
                            video_latency_estimate_s=a.latency)
        session = LiveSession(plant, cfg, controller=a.controller, controller_specs=load_specs())
    print(f"Live page: http://{a.host}:{a.port}  ({plant.kind})")
    uvicorn.run(create_app(session), host=a.host, port=a.port, log_level="warning")


if __name__ == "__main__":
    main()
