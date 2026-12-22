"""Stand tests for the physical car (HIL ladder step 1) — and their mock dry runs.

!!! PHYSICAL USE ONLY WITH THE CAR ON A STAND (WHEELS OFF THE GROUND) AND OWNER
!!! APPROVAL. Without --mock the script refuses to run unless
!!! --i-confirm-wheels-off-ground is given AND you type STAND at the prompt.

Sub-commands
------------
diff            Differential UDP test (HARDWARE_FACTS §4.1): baseline = instructor
                behaviour, then vary exactly one factor per case. You answer y/n.
steer-sweep     Raw steering sweep (throttle = stop); press Enter to advance, add notes.
throttle-steps  Raw throttle steps from stop upward (steering = profile centre) to find
                the dead-zone. Stops at the first 'q'.
failsafe        Drive wheels at a low raw throttle, then STOP TRANSMITTING (no stop
                packet) for --silence seconds to observe the firmware failsafe (SR-10).
drive           Keyboard drive through the safety supervisor (Windows console):
                W/S throttle, A/D steer, SPACE = E-stop (latched), Q = quit.
                Dead-man: keys must keep coming (auto-repeat) or throttle -> 0.
circle          FLOOR test (not a stand test): full lock left, pause, full lock right, at a
                low throttle, for filming the turning circle from above. Needs
                --i-confirm-safe-environment and typing FLOOR. SPACE = E-stop (latched),
                +/- = throttle step, Ctrl+C = stop. Steering ends come from the profile.
speed           FLOOR test: straight runs at fixed RAW throttle values (one per step, the
                operator places the car and presses Enter before each). After each run
                type the distance travelled in cm (ruler) -> speed table for the controller
                model (KI-38). Same confirmation and keys as circle (SPACE = E-stop).

Every run writes a JSON log to recordings/stand_tests/ (git-ignored).

Dry run without a car:
    python scripts/stand_test.py --mock --auto diff
"""

from __future__ import annotations

import argparse
import ipaddress
import json
import sys
import threading
import time
from pathlib import Path

import _bootstrap  # noqa: F401

from racelab.calibration.profile import ActuatorProfile
from racelab.core.clock import now
from racelab.core.latest import LatestValue
from racelab.core.types import ApprovedCommand, Command
from racelab.hardware import protocol as proto
from racelab.hardware.mock_car import MockCar, summarize
from racelab.hardware.udp_link import (
    DEFAULT_CAR_ADDR,
    HeartbeatSender,
    PacketEncoder,
    RawOverrideEncoder,
    route_source_ip,
)
from racelab.safety.supervisor import SafetyLimits, SafetyState, SafetySupervisor
from racelab.video.sources import DEFAULT_RTSP_URL, make_source

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PROFILE = ROOT / "configs" / "vehicles" / "xk6401_provisional.json"


# --------------------------------------------------------------------------- helpers
class Session:
    def __init__(self, a: argparse.Namespace) -> None:
        self.a = a
        self.profile = ActuatorProfile.load(a.profile)
        self.events: list[dict] = []
        self.mock: MockCar | None = None
        self.t0 = now()
        if a.mock:
            self.mock = MockCar(failsafe_timeout_s=a.mock_failsafe).start()
            self.target = self.mock.address
        else:
            self.target = (a.host, a.port)

    def log(self, kind: str, **kw) -> None:
        e = {"t": round(now() - self.t0, 4), "kind": kind, **kw}
        self.events.append(e)
        print(f"[{e['t']:8.3f}] {kind} {kw if kw else ''}")

    def ask(self, prompt: str, auto: str = "y") -> str:
        if self.a.auto:
            return auto
        return input(prompt).strip()

    def keepalive(self, slot: LatestValue[ApprovedCommand], stop: threading.Event,
                  period: float = 0.05) -> threading.Thread:
        """Publish fresh approvals so the heartbeat keeps sending the raw override."""
        def run() -> None:
            seq = 0
            while not stop.is_set():
                seq += 1
                slot.publish(ApprovedCommand(Command.stop(), now(), seq, "stand-keepalive"))
                stop.wait(period)
        th = threading.Thread(target=run, name="keepalive", daemon=True)
        th.start()
        return th

    def save(self, name: str, extra: dict) -> Path:
        out = ROOT / "recordings" / "stand_tests"
        out.mkdir(parents=True, exist_ok=True)
        p = out / f"{time.strftime('%Y%m%d_%H%M%S')}_{name}{'_mock' if self.a.mock else ''}.json"
        data = {"test": name, "mock": self.a.mock, "target": list(self.target),
                "profile": self.profile.name, "profile_status": self.profile.status,
                "args": {k: v for k, v in vars(self.a).items() if k != "func"},
                "events": self.events, **extra}
        if self.mock:
            data["mock_summary"] = summarize(self.mock.snapshot())
        p.write_text(json.dumps(data, indent=2, default=str), encoding="utf-8")
        print("log saved:", p)
        return p

    def close(self) -> None:
        if self.mock:
            print("mock car:", summarize(self.mock.snapshot()))
            self.mock.close()


FLOOR_TESTS = ("circle", "speed")
SPEED_RAW_CEILING = 200          # same software ceiling as live_server --throttle-raw-max


def confirm_physical(a: argparse.Namespace) -> None:
    if a.mock:
        return
    if ipaddress.ip_address(a.host).is_loopback:
        return
    if a.cmd in FLOOR_TESTS:
        if not a.i_confirm_safe_environment:
            sys.exit(f"Refusing: the {a.cmd} test drives on the floor; needs --i-confirm-safe-environment.")
        what = "in circles" if a.cmd == "circle" else "straight ahead, faster at each step"
        print(f"\n=== PHYSICAL FLOOR TEST: the car WILL drive {what} ===")
        print(" * Clear floor, at least 1 m free around the car, no people/pets/cables in the way.")
        print(" * Phone app disconnected from the car; laptop on the car's Wi-Fi.")
        print(" * SPACE = E-stop. Hand ready to pick up / switch off the car.")
        if input("Type FLOOR to continue: ").strip() != "FLOOR":
            sys.exit("Not confirmed.")
        return
    if not a.i_confirm_wheels_off_ground:
        sys.exit("Refusing: physical target without --i-confirm-wheels-off-ground.")
    if a.auto:
        sys.exit("Refusing: --auto is only allowed with --mock.")
    print("\n=== PHYSICAL STAND TEST ===")
    print(" * Car on a stand, ALL wheels off the ground, nothing touching them.")
    print(" * Phone app disconnected from the car; laptop on the car's Wi-Fi.")
    print(" * Hand ready to switch the car off. Ctrl+C sends a stop burst.")
    if input("Type STAND to continue: ").strip() != "STAND":
        sys.exit("Not confirmed.")


def make_sender(s: Session, slot: LatestValue[ApprovedCommand], enc: PacketEncoder,
                rate_hz: float | None = None) -> HeartbeatSender:
    return HeartbeatSender(slot, enc, s.target, rate_hz=rate_hz or s.a.rate,
                           stale_timeout_s=s.a.stale_timeout, bind_ip=s.a.bind_ip)


# --------------------------------------------------------------------------- tests
def cmd_diff(s: Session) -> dict:
    a = s.a
    base = {"rtsp": True, "rate": 20.0, "burst": None, "bind": None}
    cases = [
        ("A_instructor_baseline", {}),
        ("B_no_rtsp", {"rtsp": False}),
        ("C_burst_5_packets", {"burst": 5}),
        ("D_rate_50hz", {"rate": 50.0}),
    ]
    if a.bind_ip:
        cases.append(("E_bind_interface", {"bind": a.bind_ip}))
    results = []
    raw = proto.RawControl(a.steer_raw, a.throttle_raw)
    for name, delta in cases:
        cfg = {**base, **delta}
        s.log("case_start", case=name, cfg=cfg, steer_raw=raw.steering, throttle_raw=raw.throttle)
        src = None
        if cfg["rtsp"] and not a.mock:
            src = make_source("opencv", a.rtsp_url).start()
            t_wait = now() + 5
            while src.latest() is None and now() < t_wait:
                time.sleep(0.05)
            s.log("rtsp", frames=src.stats.frames, error=src.stats.last_error)
        slot: LatestValue[ApprovedCommand] = LatestValue()
        enc = RawOverrideEncoder(s.profile)
        enc.raw = raw
        if cfg["burst"]:
            # bypass the heartbeat on purpose: hypothesis H1 (non-continuous stream)
            import socket
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            pkt = proto.encode(raw)
            for _ in range(cfg["burst"]):
                sock.sendto(pkt, s.target)
                time.sleep(0.05)
            for _ in range(10):
                sock.sendto(enc.stop_packet(), s.target)
                time.sleep(0.05)
            sock.close()
        else:
            stop = threading.Event()
            hb = HeartbeatSender(slot, enc, s.target, rate_hz=cfg["rate"],
                                 stale_timeout_s=a.stale_timeout, bind_ip=cfg["bind"])
            s.keepalive(slot, stop)
            hb.start()
            time.sleep(0.1)  # first packet fixes the source address (hypothesis H3 evidence)
            s.log("sending", local=hb.local_address, route_source_ip=route_source_ip(s.target))
            time.sleep(a.case_seconds)
            stop.set()
            hb.close()
            s.log("stopped", stats=vars(hb.stats))
        if src:
            src.close()
        ans = s.ask(f"[{name}] Did the wheels/steering react? [y/n/?]: ", auto="?")
        results.append({"case": name, "cfg": cfg, "reacted": ans})
        s.log("case_result", case=name, reacted=ans)
        time.sleep(0.5)
    return {"results": results}


STEER_PROMPT = ("  steer={steer:3d}  Did the front wheels MOVE when this value was sent?\n"
                "     y = moved, n = did not move  (+ optional where they point now: l / s / r)\n"
                "     e.g. 'y l', 'n', 'y s';  q = quit  > ")
THROTTLE_PROMPT = ("  throttle={thr:3d}  Are the wheels SPINNING now?\n"
                   "     y = spinning, n = still;  q = quit  > ")


def _parse_answer(text: str, kind: str) -> dict:
    """Structured observation: {'moved'|'spinning': bool|None, 'points': 'l'|'s'|'r'|None}."""
    parts = text.lower().split()
    yn = {"y": True, "n": False}.get(parts[0][:1]) if parts else None
    out = {"moved" if kind == "steer" else "spinning": yn}
    if kind == "steer":
        # accept 'y l' and 'yl' (owner typed the compact form in the 2026-12-17 run)
        rest = "".join(parts)[1:]
        out["points"] = next((c for c in rest if c in "lsr"), None)
    return out


def _stepper(s: Session, steps: list[proto.RawControl], label: str) -> dict:
    slot: LatestValue[ApprovedCommand] = LatestValue()
    enc = RawOverrideEncoder(s.profile)
    stop = threading.Event()
    hb = make_sender(s, slot, enc)
    s.keepalive(slot, stop)
    hb.start()
    rows = []
    try:
        for raw in steps:
            enc.raw = raw
            s.log(label, steer_raw=raw.steering, throttle_raw=raw.throttle)
            if s.a.auto:
                time.sleep(s.a.hold)
                note = ""
            else:
                kind = "steer" if label == "steer_step" else "throttle"
                prompt = (STEER_PROMPT.format(steer=raw.steering) if kind == "steer"
                          else THROTTLE_PROMPT.format(thr=raw.throttle))
                while True:
                    note = input(prompt).strip()
                    if note.lower() == "q" or (note and note.lower()[0] in "yn"):
                        break
                    print("     please answer y or n (or q)")
            row = {"steer_raw": raw.steering, "throttle_raw": raw.throttle,
                   "t": round(now() - s.t0, 4), "note": note}
            if note and note.lower() != "q":
                row.update(_parse_answer(note, "steer" if label == "steer_step" else "throttle"))
            rows.append(row)
            s.log("observation", **row)
            if note.lower() == "q":
                break
    finally:
        enc.raw = None
        stop.set()
        hb.close()
        s.log("stopped", stats=vars(hb.stats))
    return {"steps": rows}


def cmd_steer_sweep(s: Session) -> dict:
    a = s.a
    stop_raw = s.profile.throttle_stop_raw
    steps = [proto.RawControl(v, stop_raw) for v in range(a.start, a.end + 1, a.step)]
    return _stepper(s, steps, "steer_step")


def cmd_throttle_steps(s: Session) -> dict:
    a = s.a
    c = s.profile.steering_center_raw
    stop_raw = s.profile.throttle_stop_raw
    if a.max_raw <= stop_raw or a.max_raw > 160:
        sys.exit("--max-raw must be in (stop, 160] for a stand test")
    steps = [proto.RawControl(c, v) for v in range(stop_raw + 1, a.max_raw + 1, a.step)]
    return _stepper(s, steps, "throttle_step")


def cmd_failsafe(s: Session) -> dict:
    a = s.a
    slot: LatestValue[ApprovedCommand] = LatestValue()
    enc = RawOverrideEncoder(s.profile)
    enc.raw = proto.RawControl(s.profile.steering_center_raw, a.throttle_raw)
    stop = threading.Event()
    hb = make_sender(s, slot, enc)
    s.keepalive(slot, stop)
    hb.start()
    mock_states = []
    try:
        s.log("driving", throttle_raw=a.throttle_raw, seconds=a.drive_seconds)
        time.sleep(a.drive_seconds)
        hb.suspend(True)
        s.log("SILENCE_START", note="no packets at all from now; watch the wheels")
        print("\n>>> TRANSMISSION STOPPED — note when (if) the wheels stop <<<\n")
        t_end = now() + a.silence
        while now() < t_end:
            if s.mock:
                mock_states.append((round(now() - s.t0, 3), s.mock.state()[1]))
            time.sleep(0.1)
        s.log("SILENCE_END")
    finally:
        enc.raw = None
        stop.set()
        hb.suspend(False)
        hb.close()  # sends the stop burst
        s.log("stop_burst_sent", stats=vars(hb.stats))
    ans = s.ask("Did the wheels stop during the silence? After about how many seconds? ", auto="mock")
    return {"observation": ans, "mock_throttle_during_silence": mock_states}


def cmd_drive(s: Session) -> dict:
    try:
        import msvcrt
    except ImportError:
        sys.exit("drive mode needs a Windows console (msvcrt).")
    a = s.a
    slot: LatestValue[ApprovedCommand] = LatestValue()
    sup = SafetySupervisor(slot, SafetyLimits(max_abs_steering=1.0, max_throttle=a.max_throttle,
                                              max_frame_age_s=None))
    hb = make_sender(s, slot, PacketEncoder(s.profile))
    hb.start()
    sup.arm(authorized=True, reason="stand drive (operator confirmed)")
    s.log("armed", max_throttle=a.max_throttle)
    steer, thr, last_key = 0.0, 0.0, now()
    print("W/S throttle, A/D steer, X centre, SPACE E-stop, Q quit")
    try:
        while True:
            while msvcrt.kbhit():
                k = msvcrt.getwch().lower()
                last_key = now()
                if k == "q":
                    raise KeyboardInterrupt
                if k == " ":
                    sup.estop("keyboard")
                    s.log("ESTOP")
                elif k == "w":
                    thr = min(1.0, thr + 0.05)
                elif k == "s":
                    thr = max(0.0, thr - 0.05)
                elif k == "a":
                    steer = max(-1.0, steer - 0.1)
                elif k == "d":
                    steer = min(1.0, steer + 0.1)
                elif k == "x":
                    steer = 0.0
            if now() - last_key > a.deadman and thr > 0:
                thr = 0.0
                s.log("deadman_throttle_zero")
            ac = sup.process(Command(steer, thr))
            raw = s.profile.to_raw(ac.command)
            print(f"\r{sup.state.value:8s} steer={ac.command.steering:+.2f} thr={ac.command.throttle:.2f} raw={raw}   ", end="")
            if sup.state == SafetyState.ESTOP and a.auto:
                break
            time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        sup.estop("quit")
        hb.close()
        print()
        s.log("stopped", stats=vars(hb.stats))
    return {"transitions": [vars(t) for t in sup.transitions]}


def cmd_circle(s: Session) -> dict:
    """Full lock left, pause, full lock right at a low throttle (turning circle on film)."""
    try:
        import msvcrt
        def key():
            return msvcrt.getwch() if msvcrt.kbhit() else None
    except ImportError:  # non-Windows: no live keys (Ctrl+C still stops)
        def key():
            return None
    a = s.a
    slot: LatestValue[ApprovedCommand] = LatestValue()
    sup = SafetySupervisor(slot, SafetyLimits(max_abs_steering=1.0, max_throttle=a.max_throttle,
                                              max_frame_age_s=None))
    hb = make_sender(s, slot, PacketEncoder(s.profile))
    hb.start()
    thr = a.throttle
    phases = [("left", -1.0, a.seconds), ("pause", 0.0, a.pause), ("right", 1.0, a.seconds)]
    if a.side != "both":
        phases = [ph for ph in phases if ph[0] == a.side]
    print(f"Start filming now. Driving starts in {a.countdown:.0f} s. SPACE = E-stop, +/- = throttle.")
    t_end = now() + a.countdown
    while now() < t_end:
        sup.process(Command.stop())
        time.sleep(0.02)
    sup.arm(authorized=True, reason="circle test (operator confirmed FLOOR)")
    s.log("armed", throttle=thr, max_throttle=a.max_throttle)
    try:
        for name, steer, dur in phases:
            s.log("phase", name=name, steering=steer, throttle=thr if name != "pause" else 0.0,
                  raw=s.profile.to_raw(Command(steer, thr if name != "pause" else 0.0)))
            t_end = now() + dur
            while now() < t_end:
                k = key()
                if k == " ":
                    sup.estop("keyboard")
                    s.log("ESTOP")
                elif k in ("+", "="):
                    thr = min(a.max_throttle, thr + 0.05)
                    s.log("throttle", value=round(thr, 2))
                elif k in ("-", "_"):
                    thr = max(0.0, thr - 0.05)
                    s.log("throttle", value=round(thr, 2))
                cmd = Command(steer, thr if name != "pause" else 0.0)
                ac = sup.process(cmd)
                print(f"\r{name:5s} {sup.state.value:8s} steer={ac.command.steering:+.2f} "
                      f"thr={ac.command.throttle:.2f} left={t_end - now():4.1f}s   ", end="")
                if sup.state == SafetyState.ESTOP:
                    raise KeyboardInterrupt
                time.sleep(0.02)
            print()
    except KeyboardInterrupt:
        pass
    finally:
        sup.estop("end")
        hb.close()
        print()
        s.log("stopped", stats=vars(hb.stats))
    ans = s.ask("Notes (did it circle? which side was tighter? throttle that moved it?): ", auto="mock")
    return {"observation": ans, "final_throttle": thr,
            "transitions": [vars(t) for t in sup.transitions]}


def _live_key():
    try:
        import msvcrt
        return lambda: msvcrt.getwch() if msvcrt.kbhit() else None
    except ImportError:  # non-Windows: no live keys (Ctrl+C still stops)
        return lambda: None


def cmd_speed(s: Session) -> dict:
    """Straight runs at fixed raw throttle values; the operator types the distance travelled."""
    import dataclasses
    from racelab.calibration.profile import PiecewiseMap
    a = s.a
    raws = [int(r) for r in a.raws.split(",") if r.strip()]
    stop_raw = s.profile.throttle_stop_raw
    if not raws or any(not stop_raw < r <= SPEED_RAW_CEILING for r in raws):
        sys.exit(f"--raws must be in ({stop_raw}, {SPEED_RAW_CEILING}]")
    # normalized throttle t maps linearly onto stop..ceiling, so every raw value is reachable
    prof = dataclasses.replace(s.profile, throttle=PiecewiseMap(((0.0, stop_raw), (1.0, SPEED_RAW_CEILING))))
    span = SPEED_RAW_CEILING - stop_raw
    key = _live_key()
    slot: LatestValue[ApprovedCommand] = LatestValue()
    sup = SafetySupervisor(slot, SafetyLimits(max_abs_steering=1.0, max_throttle=1.0, max_frame_age_s=None))
    hb = make_sender(s, slot, PacketEncoder(prof))
    hb.start()
    rows = []
    try:
        for k, raw in enumerate(raws, 1):
            thr = (raw - stop_raw) / span
            cmd = Command(a.steering, thr)
            sent = prof.to_raw(cmd)
            if a.auto:
                ans = ""
            else:
                ans = input(f"\nStep {k}/{len(raws)}: raw throttle {raw}. Put the car at the start mark, "
                            "pointing straight; Enter = go, q = quit: ").strip().lower()
            if ans == "q":
                break
            t_end = now() + a.countdown
            while now() < t_end:
                sup.process(Command.stop())
                time.sleep(0.02)
            sup.arm(authorized=True, reason=f"speed test raw {raw} (operator confirmed FLOOR)")
            t_start = now()
            s.log("run", raw_throttle=raw, raw_sent=sent, steering=a.steering, seconds=a.seconds)
            estop = False
            while now() - t_start < a.seconds:
                if key() == " ":
                    sup.estop("keyboard")
                    estop = True
                ac = sup.process(cmd)
                print(f"\r raw {raw}: {sup.state.value:8s} thr={ac.command.throttle:.3f} "
                      f"left={a.seconds - (now() - t_start):4.1f}s   ", end="")
                if sup.state == SafetyState.ESTOP:
                    break
                time.sleep(0.02)
            ran = now() - t_start
            if sup.state == SafetyState.ESTOP:
                sup.acknowledge()
            else:
                sup.disarm("run end")
            for _ in range(10):                       # stop for a moment before the next prompt
                sup.process(Command.stop())
                time.sleep(0.02)
            print()
            dist = s.ask(f"  distance travelled in cm (Enter = skip, e.g. 23): ", auto="")
            row = {"raw_throttle": raw, "raw_sent": list(sent), "seconds": round(ran, 3),
                   "estop": estop, "distance_cm": None, "speed_mps": None}
            try:
                d = float(dist.replace(",", "."))
                row["distance_cm"] = d
                row["speed_mps"] = round(d / 100 / ran, 4) if ran > 0 else None
            except ValueError:
                row["note"] = dist
            rows.append(row)
            s.log("observation", **row)
            if estop:
                print("  E-STOP: ending the test.")
                break
    except KeyboardInterrupt:
        pass
    finally:
        sup.estop("end")
        hb.close()
        s.log("stopped", stats=vars(hb.stats))
    ans = s.ask("Notes (did it drive straight? wheel spin? anything odd?): ", auto="mock")
    return {"steps": rows, "observation": ans, "transitions": [vars(t) for t in sup.transitions]}


# --------------------------------------------------------------------------- main
def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mock", action="store_true", help="use an in-process mock car (no hardware)")
    ap.add_argument("--mock-failsafe", type=float, default=None,
                    help="mock firmware timeout in s (default: none = worst case)")
    ap.add_argument("--auto", action="store_true", help="answer prompts automatically (mock only)")
    ap.add_argument("--host", default=DEFAULT_CAR_ADDR[0])
    ap.add_argument("--port", type=int, default=DEFAULT_CAR_ADDR[1])
    ap.add_argument("--bind-ip", default=None, help="local IP on the car's Wi-Fi (hypothesis H3)")
    ap.add_argument("--rate", type=float, default=20.0, help="heartbeat Hz")
    ap.add_argument("--stale-timeout", type=float, default=0.25)
    ap.add_argument("--profile", default=str(DEFAULT_PROFILE))
    ap.add_argument("--i-confirm-wheels-off-ground", action="store_true")
    ap.add_argument("--i-confirm-safe-environment", action="store_true",
                    help="floor tests only (circle): clear floor, owner present")
    sub = ap.add_subparsers(dest="cmd", required=True)

    d = sub.add_parser("diff")
    d.add_argument("--steer-raw", type=int, default=128, help="instructor CENTER constant")
    d.add_argument("--throttle-raw", type=int, default=138, help="instructor forward 0x8A")
    d.add_argument("--case-seconds", type=float, default=3.0)
    d.add_argument("--rtsp-url", default=DEFAULT_RTSP_URL)
    d.set_defaults(func=cmd_diff)

    w = sub.add_parser("steer-sweep")
    w.add_argument("--start", type=int, default=0)
    w.add_argument("--end", type=int, default=255)
    w.add_argument("--step", type=int, default=8)
    w.add_argument("--hold", type=float, default=0.3, help="seconds per step in --auto")
    w.set_defaults(func=cmd_steer_sweep)

    t = sub.add_parser("throttle-steps")
    t.add_argument("--max-raw", type=int, default=145)
    t.add_argument("--step", type=int, default=1)
    t.add_argument("--hold", type=float, default=0.3)
    t.set_defaults(func=cmd_throttle_steps)

    f = sub.add_parser("failsafe")
    f.add_argument("--throttle-raw", type=int, default=138)
    f.add_argument("--drive-seconds", type=float, default=2.0)
    f.add_argument("--silence", type=float, default=5.0)
    f.set_defaults(func=cmd_failsafe)

    v = sub.add_parser("drive")
    v.add_argument("--max-throttle", type=float, default=0.3, help="normalized limit")
    v.add_argument("--deadman", type=float, default=0.6, help="s without a key -> throttle 0")
    v.set_defaults(func=cmd_drive)

    c = sub.add_parser("circle")
    c.add_argument("--side", choices=["left", "right", "both"], default="both")
    c.add_argument("--throttle", type=float, default=0.4, help="normalized (profile: 0 = raw 128, 1 = raw 138)")
    c.add_argument("--max-throttle", type=float, default=0.6, help="cap for +/- steps")
    c.add_argument("--seconds", type=float, default=10.0, help="per side")
    c.add_argument("--pause", type=float, default=3.0)
    c.add_argument("--countdown", type=float, default=5.0)
    c.set_defaults(func=cmd_circle)

    p = sub.add_parser("speed")
    p.add_argument("--raws", default="134,136,138,140,145,150,160",
                   help=f"raw throttle bytes, one straight run each (max {SPEED_RAW_CEILING})")
    p.add_argument("--seconds", type=float, default=2.0, help="drive time per run")
    p.add_argument("--steering", type=float, default=0.0, help="normalized (0 = profile centre)")
    p.add_argument("--countdown", type=float, default=1.0)
    p.set_defaults(func=cmd_speed)
    return ap


def main(argv: list[str] | None = None) -> dict:
    a = build_parser().parse_args(argv)
    if a.auto and not a.mock:
        sys.exit("--auto is only allowed with --mock")
    confirm_physical(a)
    s = Session(a)
    try:
        extra = a.func(s)
        s.save(a.cmd.replace("-", "_"), extra)
        return extra
    finally:
        s.close()


if __name__ == "__main__":
    main()
