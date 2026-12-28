"""Live web page server (M4 minimal Live page).

Simulator (default, safe):
    python scripts/live_server.py --sim [--seed 3] [--oval] [--latency 0.1]
    -> open http://127.0.0.1:8000

Draw & Drive (simulator only; stage E3 of docs/EXT_DRAW_AND_DRIVE.md):
    python scripts/live_server.py --sim --draw   -> http://127.0.0.1:8000/draw with Go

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


def with_gains(specs: dict, name: str, items: list[str]) -> dict:
    if items:
        spec = dict(specs.get(name, {"name": name}))
        spec["gains"] = {**spec.get("gains", {}), **parse_params(items, "--gain")}
        specs[name] = spec
        print(f"{name} gains: {spec['gains']}")
    return specs


def parse_params(items: list[str], flag: str = "--param") -> dict:
    out = {}
    for it in items:
        k, sep, v = it.partition("=")
        if not sep:
            sys.exit(f"{flag} expects NAME=VALUE, got {it!r}")
        out[k.strip()] = float(v)
    return out


def make_draw_session(a):
    from dataclasses import replace

    from racelab.drawdrive.limits import DEFAULT_PROFILE, CarLimits
    from racelab.live.draw_plants import DrawSimPlant
    from racelab.live.draw_session import DrawSession, DrawSessionConfig
    from racelab.perception.camera import CameraModel
    from racelab.simulation.overhead import OverheadConfig
    car = CarLimits.load(a.profile or DEFAULT_PROFILE)
    lat = car.params.overhead_latency_s if a.latency is None else a.latency
    car = replace(car, params=replace(car.params, overhead_latency_s=lat))      # the preview uses it too
    camera = CameraModel.load(ROOT / "configs/camera/xk6401_provisional.json")
    plant = DrawSimPlant(car, camera, OverheadConfig(latency_s=lat), seed=a.seed)
    return DrawSession(plant, car, DrawSessionConfig(latency_s=lat, record=not a.no_record))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--sim", action="store_true", help="simulator plant (default)")
    g.add_argument("--car", action="store_true", help="real car plant (needs --i-confirm-safe-environment)")
    ap.add_argument("--i-confirm-safe-environment", action="store_true")
    ap.add_argument("--draw", action="store_true",
                    help="Draw & Drive session instead of lane following (simulator only until stage E4)")
    ap.add_argument("--seed", type=int, default=3)
    ap.add_argument("--oval", action="store_true")
    ap.add_argument("--track-file", default=None, help="Track Studio JSON (e.g. tracks/class_mat.json)")
    ap.add_argument("--profile", default=None,
                    help="experiment profile (configs/profiles/*.json): car, vehicle, latency, cap, perception, "
                         "controller - the same file as sim_run --profile; flags below override single values. "
                         "Default with --car: configs/profiles/race.json")
    ap.add_argument("--turbo", action="store_true",
                    help="start in the Turbo drive mode (default profile then: configs/profiles/race.json); "
                         "it can also be chosen on the Live page")
    ap.add_argument("--smart-turbo", action="store_true",
                    help="start in Smart Turbo: as Turbo, and learns the track in two laps (D-078)")
    ap.add_argument("--latency", type=float, default=None, help="sim video latency / car latency estimate (s, default 0.15)")
    ap.add_argument("--backend", default="pyav", choices=["pyav", "opencv"])
    ap.add_argument("--bind-ip", default=None)
    ap.add_argument("--rtsp-url", default=None, help="car video URL (default live/ch00_1)")
    ap.add_argument("--rtsp-transport", choices=["udp", "tcp"], default=None, help="pyav only (default udp)")
    ap.add_argument("--decoder-threads", type=int, default=None, help="pyav only (default 1 = lowest delay)")
    ap.add_argument("--max-throttle", type=float, default=None)
    ap.add_argument("--throttle-raw-max", type=int, default=None,
                    help="car: raw throttle byte at normalized 1.0 (default profile: 138; >138 untested)")
    ap.add_argument("--steering-center-raw", type=int, default=None,
                    help="car: raw steering byte for straight wheels (profile: 100, PROVISIONAL; "
                         "owner 2026-12-22: steering 0 drifts left)")
    ap.add_argument("--steering-left-raw", type=int, default=None,
                    help="car: raw steering byte for full left (profile: 64; the servo may turn slightly further, UNKNOWN)")
    ap.add_argument("--param", action="append", default=[], metavar="NAME=VALUE",
                    help="override a ControllerParams field, e.g. corner_entry_mps=0.06 (repeatable)")
    ap.add_argument("--gain", action="append", default=[], metavar="NAME=VALUE",
                    help="override a gain of the selected controller (e.g. lookahead_m=0.12)")
    ap.add_argument("--det-param", action="append", default=[], metavar="NAME=VALUE",
                    help="override a DetectorParams field, e.g. seed_inlier_update=1 (office mat)")
    ap.add_argument("--auto-width", action="store_true",
                    help="measure the road width at each Start (place the car centred on a straight); "
                         "falls back to --road-width / the default if inconsistent")
    ap.add_argument("--road-width", type=float, default=None,
                    help="width (m) the detector tracks: class mat road 0.14 (default); white office mat lane ~0.09")
    ap.add_argument("--throttle-dead-zone", type=float, default=None,
                    help="controller model: normalized throttle where the car starts to move (KI-38)")
    ap.add_argument("--controller", default=None, choices=["pure_pursuit", "pid"],
                    help="pure_pursuit (primary) or pid (comparison); mpc / learned frozen (D-047)")
    ap.add_argument("--no-record", action="store_true", help="do not write recordings/races/<id> per race")
    ap.add_argument("--host", default="127.0.0.1",
                    help="0.0.0.0 = reachable from a phone on the LAN (a session token is then required)")
    ap.add_argument("--port", type=int, default=8000)
    a = ap.parse_args()
    if a.draw and a.car:
        sys.exit("refusing: --draw drives the simulated car only (real driving is stage E4, needs owner approval)")
    start_mode = "smart_turbo" if a.smart_turbo else "turbo" if a.turbo else None
    if start_mode and a.draw:
        sys.exit("--turbo / --smart-turbo are lane-following modes, not for --draw")
    if (start_mode or (a.car and not a.draw)) and not a.profile:      # the profile that drives the real mats
        a.profile = "configs/profiles/race.json"
    prof = vehicle = profile_eff = None
    modes: dict = {}
    if a.profile and not a.draw:
        from racelab.profile import Profile
        prof = Profile.load(a.profile)
        flags = {"param": list(a.param), "max_throttle": a.max_throttle}
        car, per = prof.car(), prof.perception()
        a.latency = prof.video_latency_s() if a.latency is None else a.latency
        a.max_throttle = prof.max_throttle() if a.max_throttle is None else a.max_throttle
        a.throttle_raw_max = car.get("throttle_raw_max") if a.throttle_raw_max is None else a.throttle_raw_max
        a.steering_center_raw = car.get("steering_center_raw") if a.steering_center_raw is None else a.steering_center_raw
        a.steering_left_raw = car.get("steering_left_raw") if a.steering_left_raw is None else a.steering_left_raw
        a.auto_width = a.auto_width or bool(per.get("auto_width"))
        a.road_width = per.get("road_width_m") if a.road_width is None else a.road_width
        a.det_param = [f"{k}={v}" for k, v in per.get("params", {}).items()] + a.det_param
        a.controller = a.controller or prof.controller_name()
        a.param = [f"{k}={v}" for k, v in prof.controller_params().items()] + a.param
        a.gain = [f"{k}={v}" for k, v in prof.controller_gains().items()] + a.gain
        vehicle = {k: v for k, v in prof.data["vehicle"].items()}
        cli = {k: v for k, v in vars(a).items() if k not in ("profile",)}
        profile_eff = prof.effective(cli=cli)
        for name, q in prof.drive_modes().items():         # flags on the command line hold for every mode
            params = [f"{k}={v}" for k, v in q.controller_params().items()] + flags["param"]
            cap = q.max_throttle() if flags["max_throttle"] is None else flags["max_throttle"]
            modes[name] = {"controller_overrides": parse_params(params), "max_throttle": cap,
                           "profile": q.effective(cli={**cli, "param": params, "max_throttle": cap})}
        if start_mode and start_mode not in modes:
            sys.exit(f"profile {a.profile} has no drive mode {start_mode}")
    if not a.draw:
        a.latency = 0.15 if a.latency is None else a.latency
    a.controller = a.controller or "pure_pursuit"

    if a.car:
        if not a.i_confirm_safe_environment:
            sys.exit("refusing: --car requires --i-confirm-safe-environment (owner approval, stand first)")
        if input("Type CAR to connect to the real car (it starts DISARMED): ").strip() != "CAR":
            sys.exit("aborted")
        slot = LatestValue()
        src_opts = {}
        if a.backend == "pyav":
            if a.rtsp_transport:
                src_opts["transport"] = a.rtsp_transport
            if a.decoder_threads is not None:
                src_opts["thread_count"] = a.decoder_threads
        plant = CarPlant(slot, backend=a.backend, bind_ip=a.bind_ip, throttle_raw_max=a.throttle_raw_max,
                         steering_center_raw=a.steering_center_raw, steering_left_raw=a.steering_left_raw,
                         camera_file=prof.data.get("camera") if prof else None,
                         url=a.rtsp_url, source_options=src_opts)
        print(f"steering raw: left {plant.profile.steering_raw(-1.0)}, centre "
              f"{plant.profile.steering_center_raw}, right {plant.profile.steering_raw(1.0)}")
        print(f"throttle: normalized 1.0 = raw {plant.profile.throttle(1.0)}, "
              f"max-throttle cap = raw {plant.profile.throttle_raw(a.max_throttle if a.max_throttle is not None else 0.3)}")
        cfg = SessionConfig(max_throttle=a.max_throttle if a.max_throttle is not None else 0.3,
                            video_latency_estimate_s=a.latency, record=not a.no_record,
                            throttle_dead_zone=a.throttle_dead_zone, road_width_m=a.road_width, auto_width=a.auto_width,
                            controller_overrides=parse_params(a.param),
                            detector_overrides=parse_params(a.det_param, "--det-param"),
                            surface_stop_s=prof.surface_stop_s() if prof else 0.0,
                            surface_light_min=prof.surface_light_min() if prof else 0.0,
                            blind_corner_stop_s=prof.blind_corner_stop_s() if prof else 0.0,
                            blind_turning_stop_s=prof.blind_turning_stop_s() if prof else 0.0,
                            vehicle=vehicle, profile=profile_eff)
        session = LiveSession(plant, cfg, command_slot=slot, controller=a.controller,
                              controller_specs=with_gains(load_specs(), a.controller, a.gain))
    elif a.draw:
        session = make_draw_session(a)
        plant = session.plant
    else:
        plant = SimPlant(seed=a.seed, video_latency=a.latency, oval_track=a.oval, track_file=a.track_file,
                         vehicle=vehicle, camera_file=prof.data.get("camera") if prof else None)
        cfg = SessionConfig(max_throttle=a.max_throttle if a.max_throttle is not None else 1.0,
                            video_latency_estimate_s=a.latency, record=not a.no_record,
                            throttle_dead_zone=a.throttle_dead_zone, road_width_m=a.road_width, auto_width=a.auto_width,
                            controller_overrides=parse_params(a.param),
                            detector_overrides=parse_params(a.det_param, "--det-param"),
                            surface_stop_s=prof.surface_stop_s() if prof else 0.0,
                            surface_light_min=prof.surface_light_min() if prof else 0.0,
                            blind_corner_stop_s=prof.blind_corner_stop_s() if prof else 0.0,
                            blind_turning_stop_s=prof.blind_turning_stop_s() if prof else 0.0,
                            vehicle=vehicle, profile=profile_eff)
        session = LiveSession(plant, cfg, controller=a.controller,
                              controller_specs=with_gains(load_specs(), a.controller, a.gain))
    if modes:
        session.add_drive_modes(modes)
        if start_mode:
            session.set_drive_mode(start_mode)
        print(f"drive modes: {', '.join(session.drive_modes())} (now: {session.cfg.drive_mode})")
    token = None
    if a.host not in ("127.0.0.1", "localhost", "::1"):
        import secrets
        token = secrets.token_urlsafe(12)
        print(f"LAN mode: open http://<laptop-ip>:{a.port}/?token={token} on the phone "
              "(actions need this token; E-STOP does not)")
    print(f"Live page: http://{a.host}:{a.port}  ({plant.kind})")
    uvicorn.run(create_app(session, token=token), host=a.host, port=a.port, log_level="warning")


if __name__ == "__main__":
    main()
