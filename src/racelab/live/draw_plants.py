"""Plant for the Draw & Drive session: the simulated floor with both cameras.

Same idea as ``live.plants``: ``tick(cmd)`` advances one camera period and returns the newest
delivered pictures. The session never sees the simulated car's true position.
"""

from __future__ import annotations

from dataclasses import replace

from racelab.core.types import Command
from racelab.drawdrive.limits import CarLimits
from racelab.overhead.floor import FloorMap, calibrate
from racelab.simulation.overhead import DrawObservation, DrawWorld, OverheadConfig


class DrawSimPlant:
    kind = "sim"

    def __init__(self, car: CarLimits, camera, config: OverheadConfig | None = None, vehicle=None, seed: int = 0) -> None:
        """``vehicle``: the simulated car when it differs from the model the planner uses."""
        self.world = DrawWorld(vehicle or car.vehicle, car.params.area_m, camera, config, seed=seed)
        self.camera, self.area = camera, car.params.area_m
        self.period = 1.0 / self.world.cfg.fps
        s = car.start_pose(self.area)
        self.place(s.x, s.y, s.yaw)

    def start(self) -> "DrawSimPlant":
        return self

    def close(self) -> None:
        pass

    def calibrate(self) -> FloorMap:
        return calibrate(self.world.empty_views(), self.area, self.world.layout)

    def tick(self, cmd: Command) -> DrawObservation:
        self.world.advance(cmd, self.period)
        self.world.capture()
        return self.world.observe()

    def now(self) -> float:
        return self.world.t

    def info(self) -> dict:
        return {}

    # ------------------------------------------------------------------ simulator only
    def place(self, x: float, y: float, yaw: float) -> None:
        self.world.place(x, y, yaw)

    FAULTS = {"none": {}, "cover": {"cover_marker": True}, "freeze": {"freeze_overhead": True},
              "camera_off": {"stop_overhead": True}, "bump": {"bump_camera": True}, "hold": {"hold_car": True},
              "fpv_off": {"fpv_lost": True}, "obstacle": {}}

    def set_fault(self, name: str, at: tuple[float, float] | None = None) -> None:
        kw = dict(self.FAULTS[name])
        if name == "obstacle":
            kw["obstacle"] = at
        self.world.faults = replace(type(self.world.faults)(), **kw)
