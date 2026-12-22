"""Editable track description (Track Studio, M5).

A ``TrackSpec`` is what the editor manipulates: a closed loop of *control points* that a
centripetal Catmull-Rom spline passes through, a road width, an appearance style and
provenance. ``to_track()`` samples it into the simulator's :class:`Track`.

File format (``schema_version`` 2, JSON) is a superset of the simulator's v1 track file:
it also stores the sampled ``centre``, so ``Track.load`` reads studio files unchanged.

Conventions (same as ``simulation.track``): metres, X right, Y up; the driving direction
follows the control-point order; control point 0 is the start/finish line.
"""

from __future__ import annotations

import json
import re
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

from racelab.simulation.track import Track, TrackStyle

SCHEMA_VERSION = 2
NAME_RE = re.compile(r"^[A-Za-z0-9_\-]{1,64}$")


class TrackSpecError(ValueError):
    pass


def catmull_rom_closed(points: np.ndarray, samples_per_seg: int = 40, alpha: float = 0.5) -> np.ndarray:
    """Closed centripetal Catmull-Rom spline through ``points`` (N,2) -> (N*samples,2).

    Centripetal parametrisation (alpha=0.5) has no cusps or self-loops inside a segment,
    which keeps dragged control points well behaved in the editor.
    """
    p = np.asarray(points, dtype=np.float64)
    n = len(p)
    if n < 3:
        raise TrackSpecError("a closed track needs at least 3 control points")
    out = []
    u = np.linspace(0.0, 1.0, samples_per_seg, endpoint=False)
    for i in range(n):
        p0, p1, p2, p3 = p[(i - 1) % n], p[i], p[(i + 1) % n], p[(i + 2) % n]
        t0 = 0.0
        t1 = t0 + max(np.linalg.norm(p1 - p0), 1e-9) ** alpha
        t2 = t1 + max(np.linalg.norm(p2 - p1), 1e-9) ** alpha
        t3 = t2 + max(np.linalg.norm(p3 - p2), 1e-9) ** alpha
        t = (t1 + u * (t2 - t1))[:, None]
        a1 = (t1 - t) / (t1 - t0) * p0 + (t - t0) / (t1 - t0) * p1
        a2 = (t2 - t) / (t2 - t1) * p1 + (t - t1) / (t2 - t1) * p2
        a3 = (t3 - t) / (t3 - t2) * p2 + (t - t2) / (t3 - t2) * p3
        b1 = (t2 - t) / (t2 - t0) * a1 + (t - t0) / (t2 - t0) * a2
        b2 = (t3 - t) / (t3 - t1) * a2 + (t - t1) / (t3 - t1) * a3
        out.append((t2 - t) / (t2 - t1) * b1 + (t - t1) / (t2 - t1) * b2)
    return np.vstack(out)


def signed_area(points: np.ndarray) -> float:
    """Shoelace area: > 0 for a counter-clockwise loop."""
    x, y = np.asarray(points, dtype=np.float64).T
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(np.roll(x, -1), y))


def _style_from_dict(d: dict) -> TrackStyle:
    known = TrackStyle.__dataclass_fields__
    return TrackStyle(**{k: tuple(v) if isinstance(v, list) else v for k, v in d.items() if k in known})


@dataclass
class TrackSpec:
    control_points: np.ndarray                    # (N,2), closed loop, order = driving direction
    width: float = 0.14                           # VERIFIED-USER class-mat road width (m)
    name: str = "track"
    style: TrackStyle = field(default_factory=TrackStyle)
    source: dict = field(default_factory=lambda: {"kind": "editor"})
    notes: str = ""

    def __post_init__(self) -> None:
        cp = np.asarray(self.control_points, dtype=np.float64).reshape(-1, 2)
        if len(cp) < 3:
            raise TrackSpecError("a closed track needs at least 3 control points")
        if not np.all(np.isfinite(cp)):
            raise TrackSpecError("control points must be finite numbers")
        if len(cp) > 3 and np.allclose(cp[0], cp[-1]):
            cp = cp[:-1]                            # drop an explicit closing duplicate
        seg = np.hypot(*(np.roll(cp, -1, axis=0) - cp).T)
        if seg.min() < 1e-4:
            raise TrackSpecError("two consecutive control points coincide")
        if not (0.02 <= float(self.width) <= 2.0):
            raise TrackSpecError(f"road width {self.width} m out of range [0.02, 2]")
        if not NAME_RE.match(self.name):
            raise TrackSpecError("name may only contain letters, digits, '_' and '-' (max 64)")
        self.control_points = cp
        self.width = float(self.width)

    # ------------------------------------------------------------------ geometry
    def centreline(self, samples_per_seg: int = 40) -> np.ndarray:
        return catmull_rom_closed(self.control_points, samples_per_seg)

    def to_track(self) -> Track:
        tex = self.source.get("texture") if isinstance(self.source, dict) else None
        return Track(self.centreline(), self.width, self.style, self.name,
                     texture=tex if tex and tex.get("path") else None)

    @property
    def is_ccw(self) -> bool:
        return signed_area(self.control_points) > 0

    # ------------------------------------------------------------------ editing ops
    def reversed(self) -> "TrackSpec":
        """Same loop driven the other way; the start point stays control point 0."""
        cp = np.vstack([self.control_points[:1], self.control_points[1:][::-1]])
        return self._replace(control_points=cp)

    def with_start(self, index: int) -> "TrackSpec":
        return self._replace(control_points=np.roll(self.control_points, -int(index), axis=0))

    def translated_to_origin(self) -> "TrackSpec":
        c = self.control_points
        mid = (c.min(axis=0) + c.max(axis=0)) / 2
        return self._replace(control_points=c - mid)

    def _replace(self, **kw) -> "TrackSpec":
        d = dict(control_points=self.control_points.copy(), width=self.width, name=self.name,
                 style=self.style, source=dict(self.source), notes=self.notes)
        d.update(kw)
        return TrackSpec(**d)

    @classmethod
    def from_track(cls, track: Track, spacing: float = 0.12, source: dict | None = None) -> "TrackSpec":
        """Approximate a sampled track by control points ~``spacing`` m apart."""
        n = max(6, int(round(track.length / spacing)))
        idx = np.linspace(0, len(track.centre), n, endpoint=False).astype(int)
        return cls(track.centre[idx], track.width, track.name, track.style,
                   source or {"kind": "track", "name": track.name})

    # ------------------------------------------------------------------ io
    def to_dict(self, include_centre: bool = True) -> dict:
        d = {"schema_version": SCHEMA_VERSION, "name": self.name, "width": self.width,
             "control_points": np.round(self.control_points, 5).tolist(),
             "style": asdict(self.style), "source": self.source, "notes": self.notes}
        if include_centre:   # lets simulation.track.Track.load read the file directly
            tr = self.to_track()
            d["centre"] = tr.centre[:: max(1, int(0.02 / tr.ds))].round(5).tolist()
        return d

    @classmethod
    def from_dict(cls, d: dict) -> "TrackSpec":
        ver = d.get("schema_version")
        if ver not in (1, SCHEMA_VERSION):
            raise TrackSpecError(f"unsupported schema_version {ver!r}")
        try:
            style = _style_from_dict(d.get("style", {}))
            name = str(d.get("name", "track"))
            if "control_points" in d:
                return cls(np.asarray(d["control_points"], dtype=np.float64), float(d["width"]), name,
                           style, dict(d.get("source", {"kind": "editor"})), str(d.get("notes", "")))
            # v1 simulator file: only a sampled centreline
            tr = Track(np.asarray(d["centre"], dtype=np.float64), float(d["width"]), style, name)
            return cls.from_track(tr, source={"kind": "track-v1", "name": name})
        except KeyError as e:
            raise TrackSpecError(f"missing key {e}") from e
        except (TypeError, ValueError) as e:
            if isinstance(e, TrackSpecError):
                raise
            raise TrackSpecError(f"malformed track file: {e}") from e

    def save(self, path: str | Path) -> Path:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(self.to_dict(), indent=1), encoding="utf-8")
        return path

    @classmethod
    def load(cls, path: str | Path) -> "TrackSpec":
        spec = cls.from_dict(json.loads(Path(path).read_text(encoding="utf-8")))
        tex = spec.source.get("texture")
        if isinstance(tex, dict) and tex.get("file"):     # photo texture next to the track file
            f = Path(path).parent / tex["file"]
            if f.exists():
                tex["path"] = str(f.resolve())
        return spec
