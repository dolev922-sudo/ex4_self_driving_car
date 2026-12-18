"""Track Studio web app (M5): generate, edit, import and check tracks - no car involved.

    python scripts/track_studio.py            -> http://127.0.0.1:8001/studio
    python scripts/track_studio.py --tracks-dir my_tracks --port 8002

Saved tracks (JSON, schema v2) drive the simulator directly:
    python scripts/sim_run.py --track-file tracks/<name>.json --controller pid
    python scripts/live_server.py --sim --track-file tracks/<name>.json
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))


def main() -> None:
    import uvicorn

    from racelab.web.studio import TRACKS_DIR, create_studio_app
    ap = argparse.ArgumentParser(description="racelab Track Studio")
    ap.add_argument("--tracks-dir", default=str(TRACKS_DIR))
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8001)
    a = ap.parse_args()
    print(f"Track Studio: http://{a.host}:{a.port}/studio  (tracks in {a.tracks_dir})")
    uvicorn.run(create_studio_app(Path(a.tracks_dir)), host=a.host, port=a.port, log_level="warning")


if __name__ == "__main__":
    main()
