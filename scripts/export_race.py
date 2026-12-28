"""Copy recorded races into a hand-in folder, with videos that play in real time.

    python scripts/export_race.py <race id> [<race id> ...] [--out submission/races]

Races recorded before 2026-12-28 have videos written at a nominal 20 frames/s although the camera
delivered 22-25, so 60 s of driving played for ~71 s. The frame times are in race.csv; this script puts
them into the MP4s without re-encoding (same pictures). The files in recordings/ are not changed.
"""

from __future__ import annotations

import argparse
import csv
import shutil
import sys
from fractions import Fraction
from pathlib import Path

import av

ROOT = Path(__file__).resolve().parents[1]


def retime(src: Path, dst: Path, times: list[float]) -> float:
    """Remux ``src`` with the given frame times (s); returns the duration. Raises if the counts differ."""
    with av.open(str(src)) as i, av.open(str(dst), "w", options={"movflags": "+faststart"}) as o:
        s = i.streams.video[0]
        out = o.add_stream_from_template(s)
        pkts = [p for p in i.demux(s) if p.size]
        if len(pkts) != len(times):
            raise ValueError(f"{src}: {len(pkts)} video frames but {len(times)} CSV rows")
        if any(p.pts != p.dts for p in pkts):
            raise ValueError(f"{src}: reordered frames (B-frames), cannot re-time by copying")
        tb, last = Fraction(1, 1000), -1
        for k, p in enumerate(pkts):
            last = max(last + 1, round(times[k] * 1000))
            p.stream, p.time_base, p.pts, p.dts = out, tb, last, last
            nxt = times[k + 1] if k + 1 < len(times) else times[k] + 0.04
            p.duration = max(1, round(nxt * 1000) - last)
            o.mux(p)
    return times[-1]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("races", nargs="+")
    ap.add_argument("--src", default=str(ROOT / "recordings" / "races"))
    ap.add_argument("--out", default=str(ROOT / "submission" / "races"))
    a = ap.parse_args()
    for r in a.races:
        src, dst = Path(a.src) / r, Path(a.out) / r
        if not (src / "race.csv").is_file():
            sys.exit(f"no race {src}")
        dst.mkdir(parents=True, exist_ok=True)
        for n in ("race.csv", "telemetry.csv", "meta.json"):
            shutil.copy2(src / n, dst / n)
        with open(src / "race.csv", newline="", encoding="utf-8") as f:
            times = [float(x["time"]) for x in csv.DictReader(f)]
        for n in ("original.mp4", "overlay.mp4"):
            print(f"{r}/{n}: {len(times)} frames, {retime(src / n, dst / n, times):.1f} s")


if __name__ == "__main__":
    main()
