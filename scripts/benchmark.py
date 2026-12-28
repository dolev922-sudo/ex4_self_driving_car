"""Benchmark v1: tune classical controllers on the tuning suite, rank them on the held-out suite.

    python scripts/benchmark.py --tune-budget 24 --tuning-n 16 --heldout-n 50
    python scripts/benchmark.py --no-tune --heldout-n 50          # use configs/controllers/*.json
    python scripts/benchmark.py --video pure_pursuit:10003        # render one held-out race to MP4
    python scripts/benchmark.py --no-tune --track-file tracks/class_mat.json --heldout-n 20

Outputs: recordings/benchmark/<timestamp>/ (per-race JSON, tuning history, report.md);
tuned configurations: configs/controllers/<name>.json (small, committed).
"""

from __future__ import annotations

import argparse
import json
import os
import time
from dataclasses import asdict
from pathlib import Path

import _bootstrap  # noqa: F401

from racelab.benchmark.run import ControllerSpec, evaluate, run_one, scores_table, tune
from racelab.benchmark.suite import make_suite, rank

ROOT = Path(__file__).resolve().parents[1]
CFG = ROOT / "configs" / "controllers"


def load_spec(name: str) -> ControllerSpec:
    f = CFG / f"{name}.json"
    if f.exists():
        d = json.loads(f.read_text())
        return ControllerSpec(d["name"], d.get("params", {}), d.get("gains", {}))
    return ControllerSpec(name)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--controllers", default="pure_pursuit,pid",
                    help="mpc is frozen (D-047) but can still be listed explicitly for comparison")
    ap.add_argument("--tune-budget", type=int, default=24)
    ap.add_argument("--tuning-n", type=int, default=16)
    ap.add_argument("--heldout-n", type=int, default=50)
    ap.add_argument("--no-tune", action="store_true")
    ap.add_argument("--learned", default=None,
                    help="M7: also evaluate a learned controller (models/driving/*.npz); never tuned here")
    ap.add_argument("--video", default=None, help="controller:seed - render one race and exit")
    ap.add_argument("--track-file", default=None,
                    help="evaluate on this Track Studio track (randomised car/latency/colours/start)")
    ap.add_argument("--det-param", action="append", default=[], metavar="NAME=VALUE",
                    help="override a DetectorParams field for every race (as sim_run --det-param)")
    ap.add_argument("--controller-param", action="append", default=[], metavar="NAME=VALUE",
                    help="override a ControllerParams field for every race (evaluation of opt-in modes)")
    a = ap.parse_args()
    if a.controller_param:
        os.environ["RACELAB_CTRL_PARAMS"] = ",".join(a.controller_param)
    if a.det_param:
        os.environ["RACELAB_DET_PARAMS"] = ",".join(a.det_param)   # inherited by the workers
    out = ROOT / "recordings" / "benchmark" / time.strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    names = [n for n in a.controllers.split(",") if n]

    if a.video:
        name, seed = a.video.split(":")
        seed = int(seed)
        suite = "heldout" if seed >= 10_000 else "tuning"
        sc = make_suite(suite, seed - (10_000 if suite == "heldout" else 0) + 1)[-1]
        r = run_one(load_spec(name), sc, video=str(out / f"{name}_{seed}.mp4"))
        print(json.dumps({k: r[k] for k in ("laps", "lap_times", "departures", "stop_reason")}))
        print("saved", out)
        return

    specs = {}
    t0 = time.time()
    if not a.no_tune:
        tuning = make_suite("tuning", a.tuning_n)
        CFG.mkdir(parents=True, exist_ok=True)
        for name in names:
            t = time.time()
            best, hist = tune(name, tuning, a.tune_budget, log=out / f"tuning_{name}.json")
            specs[name] = best
            hb = max(hist, key=lambda h: h["objective"])
            print(f"tuned {name}: objective {hist[0]['objective']:.1f} (default) -> {hb['objective']:.1f} "
                  f"in {time.time() - t:.0f} s; {best}")
            (CFG / f"{name}.json").write_text(json.dumps(
                {**asdict(best), "status": "TUNED IN SIM (benchmark v1, tuning suite only)",
                 "tuning": {"suite": "tuning", "n": a.tuning_n, "budget": a.tune_budget,
                            "race_s": 30.0, "date": time.strftime("%Y-%m-%d")}}, indent=2))
    else:
        specs = {n: load_spec(n) for n in names}
    if a.learned:
        meta = json.loads(Path(a.learned).with_suffix(".json").read_text()) if Path(a.learned).with_suffix(".json").exists() else {}
        exp = load_spec(meta.get("expert", "mpc"))
        specs["learned"] = ControllerSpec("learned", dict(exp.params), {"weights": str(Path(a.learned).resolve())})
        names = [*names, "learned"]

    heldout = make_suite("heldout", a.heldout_n, track_file=a.track_file)
    scores, all_results = [], {}
    for name in names:
        t = time.time()
        s, res = evaluate(specs[name], heldout)
        scores.append(s)
        all_results[name] = res
        print(f"held-out {name}: clean {100 * s.clean_rate:.1f} %  ({time.time() - t:.0f} s)")
    (out / "heldout_results.json").write_text(json.dumps(all_results, indent=1, default=str))
    table = scores_table(scores)
    best = rank(scores)[0]
    fails = {n: [(r["scenario"]["seed"], r["stop_reason"], r["laps"]) for r in res
                 if not (r["laps"] >= 1 and r["departures"] == 0 and r["extra"]["safety_faults"] == 0)]
             for n, res in all_results.items()}
    report = (f"# Benchmark v1 report ({time.strftime('%Y-%m-%d %H:%M')})\n\n"
              f"Held-out suite: {a.heldout_n} scenarios (seeds 10000..{10000 + a.heldout_n - 1}); "
              f"tuning: {'none (configs)' if a.no_tune else f'{a.tune_budget} candidates x {a.tuning_n} tuning scenarios'}.\n\n"
              f"{table}\n\nBest (ranking policy): **{best.controller}**\n\n"
              f"Failed races (seed, stop reason, laps): `{json.dumps(fails)}`\n\n"
              f"Specs: `{json.dumps({n: asdict(s) for n, s in specs.items()})}`\n\n"
              f"Total wall time: {time.time() - t0:.0f} s\n")
    (out / "report.md").write_text(report, encoding="utf-8")
    print(report)
    print("saved", out)


if __name__ == "__main__":
    main()
