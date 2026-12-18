"""Dashboards API + page (M8): races, benchmarks, models, system.

    GET /dashboard                           page (tabs)
    GET /api/races                           per-race directories (recordings/races)
    GET /api/races/{id}                      meta + telemetry series (downsampled) + files
    GET /api/races/{id}/files/{name}         race.csv | telemetry.csv | meta.json | original.mp4 | overlay.mp4
    GET /api/benchmarks                      benchmark runs (recordings/benchmark) with the ranking table
    GET /api/benchmarks/{id}                 one report (markdown + table)
    GET /api/models                          model cards (models/road_unet, models/driving)
    GET /api/system                          environment, GPU, profile statuses

Read-only. Ids are restricted to ``[A-Za-z0-9_-]`` and files to a fixed list, so no
request can reach outside the recordings / models folders.
"""

from __future__ import annotations

import csv
import json
import platform
import re
import sys
from pathlib import Path

from fastapi import APIRouter, HTTPException
from fastapi.responses import FileResponse

from racelab.live.recorder import RACES_DIR, list_races

ROOT = Path(__file__).resolve().parents[3]
STATIC = Path(__file__).resolve().parent / "static"
BENCH_DIR = ROOT / "recordings" / "benchmark"
MODELS_DIR = ROOT / "models"
ID_RE = re.compile(r"^[A-Za-z0-9_\-]{1,80}$")
RACE_FILES = {"race.csv": "text/csv", "telemetry.csv": "text/csv", "meta.json": "application/json",
              "original.mp4": "video/mp4", "overlay.mp4": "video/mp4"}


def parse_report(md: str) -> dict:
    """Ranking table + headline facts from a benchmark ``report.md``."""
    rows = []
    header = None
    for line in md.splitlines():
        if line.startswith("| rank |"):
            header = [c.strip() for c in line.strip("|").split("|")]
        elif header and re.match(r"^\| \d+ \|", line):
            cells = [c.strip() for c in line.strip("|").split("|")]
            rows.append(dict(zip(header, cells)))
    best = re.search(r"Best \(ranking policy\): \*\*(\w+)\*\*", md)
    suite = re.search(r"Held-out suite: ([^\n]+)", md)
    when = re.search(r"# Benchmark v1 report \(([^)]+)\)", md)
    return {"table": rows, "best": best.group(1) if best else None,
            "suite": suite.group(1).strip() if suite else None, "date": when.group(1) if when else None}


def _scenario_track(bench_dir: Path) -> str | None:
    f = bench_dir / "heldout_results.json"
    if not f.is_file():
        return None
    try:
        with open(f, encoding="utf-8") as fh:
            head = fh.read(4000)
        m = re.search(r'"track_file": ("[^"]*"|null)', head)
        if m and m.group(1) != "null":
            return Path(json.loads(m.group(1))).stem
        return "procedural"
    except Exception:
        return None


def _model_cards() -> list[dict]:
    out = []
    for kind in ("road_unet", "driving"):
        d = MODELS_DIR / kind
        if not d.is_dir():
            continue
        for f in sorted(d.glob("*.json"), reverse=True):
            try:
                m = json.loads(f.read_text(encoding="utf-8"))
            except Exception:
                continue
            card = {"kind": kind, "file": f.stem, "status": m.get("status"), "date": m.get("date"),
                    "wall_s": m.get("wall_s"), "git": m.get("git")}
            if kind == "road_unet":
                card["metric"] = {"val_iou_sim": m.get("final_val_iou_sim"), "params": m.get("params")}
            else:
                ev = m.get("eval_pathenv_full", {})
                card["metric"] = {"student": ev.get("student"), "expert": ev.get("expert"), "expert_name": m.get("expert")}
            out.append(card)
    return out


def _system() -> dict:
    info = {"python": sys.version.split()[0], "platform": platform.platform(), "executable": sys.executable}
    try:
        import torch
        info["torch"] = torch.__version__
        info["cuda"] = bool(torch.cuda.is_available())
        if info["cuda"]:
            info["gpu"] = torch.cuda.get_device_name(0)
    except Exception:
        info["torch"] = None
        info["cuda"] = False
    profiles = {}
    for name, path in (("camera", ROOT / "configs" / "camera" / "xk6401_provisional.json"),
                       ("vehicle", ROOT / "configs" / "vehicles" / "xk6401_provisional.json")):
        try:
            d = json.loads(path.read_text(encoding="utf-8"))
            profiles[name] = {k: v for k, v in d.items() if k.endswith("status") or k in ("name", "status")}
        except Exception:
            profiles[name] = None
    info["profiles"] = profiles
    info["controllers"] = sorted(p.stem for p in (ROOT / "configs" / "controllers").glob("*.json"))
    info["tracks"] = sorted(p.stem for p in (ROOT / "tracks").glob("*.json"))
    return info


def create_dashboards_router(races_dir: Path | None = None, bench_dir: Path | None = None) -> APIRouter:
    races_dir = Path(races_dir) if races_dir else RACES_DIR
    bench_dir = Path(bench_dir) if bench_dir else BENCH_DIR
    r = APIRouter()

    def check_id(i: str) -> str:
        if not ID_RE.match(i):
            raise HTTPException(400, "bad id")
        return i

    @r.get("/dashboard")
    def page():
        return FileResponse(STATIC / "dashboard.html")

    @r.get("/api/races")
    def races():
        return list_races(races_dir)

    @r.get("/api/races/{rid}")
    def race(rid: str):
        d = races_dir / check_id(rid)
        if not (d / "meta.json").is_file():
            raise HTTPException(404, "no such race")
        meta = json.loads((d / "meta.json").read_text(encoding="utf-8"))
        series: dict[str, list] = {k: [] for k in ("time", "wheel", "speed", "confidence", "valid")}
        tf = d / "telemetry.csv"
        if tf.is_file():
            with open(tf, newline="", encoding="utf-8") as fh:
                rows = list(csv.DictReader(fh))
            step = max(1, len(rows) // 1500)
            for row in rows[::step]:
                for k in series:
                    try:
                        series[k].append(float(row[k]))
                    except (KeyError, ValueError):
                        series[k].append(None)
        files = [f for f in RACE_FILES if (d / f).is_file()]
        return {"meta": meta, "series": series, "files": files}

    @r.get("/api/races/{rid}/files/{name}")
    def race_file(rid: str, name: str):
        if name not in RACE_FILES:
            raise HTTPException(400, "unknown file")
        f = races_dir / check_id(rid) / name
        if not f.is_file():
            raise HTTPException(404, "no such file")
        return FileResponse(f, media_type=RACE_FILES[name], filename=f"{rid}_{name}")

    @r.get("/api/benchmarks")
    def benchmarks():
        out = []
        if bench_dir.is_dir():
            for d in sorted(bench_dir.iterdir(), reverse=True):
                rep = d / "report.md"
                if ID_RE.match(d.name) and rep.is_file():
                    out.append({"id": d.name, "track": _scenario_track(d),
                                **parse_report(rep.read_text(encoding="utf-8"))})
        return out

    @r.get("/api/benchmarks/{bid}")
    def benchmark(bid: str):
        rep = bench_dir / check_id(bid) / "report.md"
        if not rep.is_file():
            raise HTTPException(404, "no such benchmark")
        md = rep.read_text(encoding="utf-8")
        return {"id": bid, "markdown": md, **parse_report(md)}

    @r.get("/api/models")
    def models():
        return _model_cards()

    @r.get("/api/system")
    def system():
        return _system()

    return r
