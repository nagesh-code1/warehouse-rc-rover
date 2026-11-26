"""Kinematic model of the fleet protocol, used by test_traffic.py (no ROS, no physics).

Robots are discs that follow the routes of warehouse_common.routes at a fixed speed and obey the same reservation
rules as robot_agent.py.  It checks the traffic *logic* (separation, deadlock, relative throughput).  It says nothing
about Nav2 tracking, wheel slip or grasping, so its orders/minute are an upper bound and not a Gazebo result.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from typing import Generator, List, Optional, Tuple

from warehouse_common import layout as L
from warehouse_common import reservation as R
from warehouse_common import routes as RT

ROBOT_RADIUS = 0.34
SPEED = 0.33
PICK_TIME = 22.0
PLACE_TIME = 16.0
DT = 0.1
DIRECT_WAIT = 8.0


@dataclass
class SimRobot:
    name: str
    x: float
    y: float
    delivered: int = 0
    last_progress: float = 0.0
    transit_x: Optional[float] = None
    entered: bool = False
    exiting: bool = False


@dataclass
class Result:
    delivered: int
    minutes: float
    min_separation: float
    max_stall: float
    per_robot: List[int] = field(default_factory=list)
    violations: List[str] = field(default_factory=list)

    @property
    def per_minute(self) -> float:
        return self.delivered / self.minutes


class FleetSim:
    def __init__(self, seed: int = 1, bay_detours: bool = False, flexible_station: bool = False) -> None:
        self.rng = random.Random(seed)
        self.bay_detours = bay_detours       # the behaviour before the corridor: via the bay on every trip
        self.flexible_station = flexible_station   # deliver to the nearest free station instead of the drawn one
        self.rm = R.ReservationManager(list(L.ZONES) + list(L.CROSS_CELLS) + list(L.STATIONS),
                                       hold_timeout=1e9, request_timeout=1e9, transit=L.CROSS_CELLS)
        self.now = 0.0
        self.robots = [SimRobot(r, *L.bay_pose(r)[:2]) for r in L.ROBOT_IDS]
        self.busy_items: set = set()
        self.violations: List[str] = []

    # ------------------------------------------------------------------ protocol steps (generators = one tick each)
    def wait(self, secs: float) -> Generator:
        end = self.now + secs
        while self.now < end:
            yield

    def acquire(self, r: SimRobot, res: List[str], prio: float) -> Generator:
        while self.rm.request(r.name, res, prio, "o", self.now)[0] != R.GRANTED:
            yield

    def drive_to(self, r: SimRobot, x: float, y: float) -> Generator:
        while True:
            d = math.hypot(x - r.x, y - r.y)
            if d < 1e-6:
                return
            step = min(d, SPEED * DT)
            r.x += (x - r.x) / d * step
            r.y += (y - r.y) / d * step
            r.last_progress = self.now
            self.release_behind(r)
            yield

    def release_held(self, r: SimRobot, kind) -> None:
        """Release what the robot holds of one kind.  An empty list would mean "everything" to the manager."""
        held = [h for h in self.rm.held_by(r.name) if h in kind]
        if held:
            self.rm.release(r.name, held, self.now)

    def release_behind(self, r: SimRobot) -> None:
        held = self.rm.held_by(r.name)
        if r.exiting:
            done = [h for h in held if h in L.ZONES and r.y < L.ZONES[h].y0 - 0.42]
            if done:
                self.rm.release(r.name, done, self.now)
        if r.transit_x is None:
            return
        r.entered = r.entered or not RT.clear_of_corridor(r.y)
        cells = [h for h in self.rm.held_by(r.name) if h in L.CROSS_CELLS]
        if r.entered and cells:
            keep = [] if RT.clear_of_corridor(r.y) else RT.cells_for_span(r.x, r.transit_x)
            rel = [c for c in cells if c not in keep]
            if rel:
                self.rm.release(r.name, rel, self.now)

    def route(self, r: SimRobot, goal: Tuple[float, float, float]) -> Generator:
        r.transit_x, r.entered = RT.column_x(goal[0], goal[1]), False
        for wx, wy, _ in RT.waypoints((r.x, r.y), goal):
            yield from self.drive_to(r, wx, wy)
        r.transit_x, r.entered = None, False
        cells = [h for h in self.rm.held_by(r.name) if h in L.CROSS_CELLS]
        if cells:
            self.rm.release(r.name, cells, self.now)

    def retreat(self, r: SimRobot) -> Generator:
        bay = L.bay_pose(r.name)
        r.exiting = True
        yield from self.acquire(r, RT.route_cells((r.x, r.y), bay[:2]), 1e9)
        yield from self.route(r, bay)
        r.exiting = False

    def order(self, r: SimRobot) -> Generator:
        item = self.rng.choice([i for i in L.ITEMS if i not in self.busy_items])
        station = self.rng.choice(list(L.STATIONS))
        self.busy_items.add(item)
        pick, drop = L.item_pick_pose(item), L.station_drop_pose(station)
        prio = self.now + 200.0
        if self.bay_detours:
            yield from self.retreat(r)
        held = self.rm.held_by(r.name)
        res = L.zones_for_item(item) + RT.route_cells((r.x, r.y), pick[:2])
        if held:
            direct = self.rm.request(r.name, res, prio, "o", self.now, try_only=True)[0] == R.GRANTED
            if not direct:
                yield from self.retreat(r)
                self.rm.release(r.name, None, self.now)
                res = L.zones_for_item(item) + RT.route_cells((r.x, r.y), pick[:2])
                yield from self.acquire(r, res, prio)
        else:
            yield from self.acquire(r, res, prio)
        yield from self.route(r, pick)
        self.release_held(r, L.STATIONS)
        yield from self.wait(PICK_TIME)
        r.last_progress = self.now
        r.exiting = True
        got = False
        if not self.bay_detours:
            options = RT.stations_by_distance((r.x, r.y)) if self.flexible_station else [station]
            end = self.now + DIRECT_WAIT
            while self.now < end and not got:
                for option in options:
                    res = [option] + RT.route_cells((r.x, r.y), L.station_drop_pose(option)[:2])
                    if self.rm.request(r.name, res, prio, "o", self.now, try_only=True)[0] == R.GRANTED:
                        station, drop, got = option, L.station_drop_pose(option), True
                        break
                if not got:
                    yield
        if not got:
            yield from self.retreat(r)
            self.rm.release(r.name, None, self.now)
            yield from self.acquire(r, [station] + RT.route_cells((r.x, r.y), drop[:2]), prio)
        yield from self.route(r, drop)
        self.release_held(r, L.ZONES)
        r.exiting = False
        yield from self.wait(PLACE_TIME)
        r.last_progress = self.now
        r.delivered += 1
        self.busy_items.discard(item)

    def worker(self, r: SimRobot) -> Generator:
        while True:
            yield from self.order(r)

    # ------------------------------------------------------------------ run
    def run(self, minutes: float) -> Result:
        workers = [self.worker(r) for r in self.robots]
        min_sep, max_stall = float("inf"), 0.0
        while self.now < minutes * 60.0:
            for w in workers:
                next(w)
            self.now += DT
            for i, a in enumerate(self.robots):
                max_stall = max(max_stall, self.now - a.last_progress)
                for b in self.robots[i + 1:]:
                    min_sep = min(min_sep, math.hypot(a.x - b.x, a.y - b.y))
            if self.rm.find_cycle():
                self.violations.append(f"wait-for cycle at t={self.now:.1f}")
        return Result(sum(r.delivered for r in self.robots), minutes, min_sep, max_stall,
                      [r.delivered for r in self.robots], self.violations)
