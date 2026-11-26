"""Task allocation algorithms (pure python, no ROS).

The allocator node only talks to the ``Scheduler`` interface, so a different algorithm can be dropped
in by subclassing ``Scheduler`` and registering it in ``SCHEDULERS``.

DeadlineAwareScheduler (default)
  * orders are considered in order of increasing *slack*  (deadline - now - best possible service time), and urgent
    orders count as if they had less slack
  * every eligible robot is scored with a weighted cost (see ``CostWeights``):
        est_finish = max(now, robot's queue finished) + service time + aisle congestion delay
        cost = est_finish + late penalty + workload + recent failures + pickup and delivery distance
               + low-battery penalty + obstacle congestion around the robot
  * a robot is not eligible when it is faulted, e-stopped, charging, needs to charge, has a full queue, already failed
    this order, or can not cover the order + the trip to a charger + the safety reserve with its remaining energy
  * the chosen robot's projected state (time, position, queue, energy) is updated, so the following orders of the same
    planning round see the new workload; if nobody is eligible the order stays queued.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set, Tuple

from . import battery as B
from . import layout as L

NOMINAL_SPEED = B.NOMINAL_SPEED   # m/s average including turns and slow-downs
PICK_TIME = 22.0              # s: stop, arm sequence, confirm
PLACE_TIME = 16.0
AISLE_OVERHEAD = 6.0          # s per order: entering/leaving an aisle, reservation latency
PRIORITY_SLACK_BONUS = 45.0   # s of slack an order gives up per priority step when orders are ranked


@dataclass
class RobotView:
    robot_id: str
    x: float
    y: float
    healthy: bool = True
    accepting: bool = True            # not e-stopped / not faulted
    queue: List[str] = field(default_factory=list)       # order ids (active first)
    busy_until: float = 0.0           # projected sim time when the current queue is finished
    end_xy: Optional[Tuple[float, float]] = None          # projected position after the queue
    max_queue: int = 2
    recent_failures: int = 0
    battery_wh: Optional[float] = None   # None: the robot reports no battery data, energy is not checked
    charging: bool = False
    needs_charge: bool = False
    obstacle_congestion: float = 0.0     # 0..1: moving obstacles currently slowing this robot


@dataclass
class OrderView:
    order_id: str
    item_id: str
    station_id: str
    arrival: float
    deadline: float
    attempts: int = 0
    excluded: Set[str] = field(default_factory=set)       # robots that already failed this order
    priority: int = 0


@dataclass
class Assignment:
    order_id: str
    robot_id: str
    est_finish: float
    cost: float


@dataclass(frozen=True)
class CostWeights:
    late: float = 3.0                 # per second past the deadline
    load: float = 8.0                 # per queued order
    congestion: float = 1.0           # per second of expected aisle delay
    failure: float = 15.0             # per recent failure of the robot
    pickup_distance: float = 1.5      # per metre to the shelf
    delivery_distance: float = 0.5    # per metre from the shelf to the station
    low_battery: float = 40.0         # at an empty battery, falling linearly to 0 at a full one
    obstacles: float = 30.0           # when moving obstacles are holding the robot up


def order_distance(start_xy: Tuple[float, float], item_id: str, station_id: str) -> Tuple[float, float]:
    """(to the shelf, shelf to station) in metres."""
    return L.travel_distance_to_item(start_xy, item_id), L.travel_distance_item_to_station(item_id, station_id)


def service_time(start_xy: Tuple[float, float], item_id: str, station_id: str) -> float:
    d1, d2 = order_distance(start_xy, item_id, station_id)
    return (d1 + d2) / NOMINAL_SPEED + PICK_TIME + PLACE_TIME + AISLE_OVERHEAD


def distance_to_charger(xy: Tuple[float, float]) -> float:
    """Distance from a point to the closest charger's approach pose."""
    return min((math.dist(xy, c.approach[:2]) for c in L.CHARGERS.values()), default=0.0)


class Scheduler:
    name = "base"

    def plan(self, orders: List[OrderView], robots: List[RobotView], now: float,
             congestion: Optional[Dict[str, float]] = None) -> List[Assignment]:
        raise NotImplementedError


class NearestIdleScheduler(Scheduler):
    """Baseline: FIFO orders, nearest robot that has an empty queue."""
    name = "nearest_idle"

    def plan(self, orders, robots, now, congestion=None):
        out: List[Assignment] = []
        taken: Set[str] = set()
        for o in sorted(orders, key=lambda x: x.arrival):
            best = None
            for r in robots:
                if r.robot_id in taken or not r.healthy or not r.accepting or r.queue or r.robot_id in o.excluded:
                    continue
                d = L.travel_distance_to_item((r.x, r.y), o.item_id)
                if best is None or d < best[0]:
                    best = (d, r)
            if best:
                taken.add(best[1].robot_id)
                out.append(Assignment(o.order_id, best[1].robot_id, now + best[0] / NOMINAL_SPEED, best[0]))
        return out


@dataclass(frozen=True)
class _Projection:
    view: RobotView
    busy_until: float
    end_xy: Tuple[float, float]
    queue: int
    energy_wh: Optional[float]


@dataclass(frozen=True)
class _Scored:
    cost: float
    est_finish: float
    energy_wh: float


class DeadlineAwareScheduler(Scheduler):
    name = "deadline_aware"

    def __init__(self, weights: CostWeights = CostWeights(), battery: B.BatteryParams = B.BatteryParams()) -> None:
        self.weights = weights
        self.battery = battery

    def _eligible(self, p: _Projection, o: OrderView) -> bool:
        v = p.view
        return (v.healthy and v.accepting and not v.charging and not v.needs_charge and p.queue < v.max_queue
                and v.robot_id not in o.excluded)

    def _has_energy(self, p: _Projection, o: OrderView) -> bool:
        if p.energy_wh is None:
            return True
        d1, d2 = order_distance(p.end_xy, o.item_id, o.station_id)
        to_charger = distance_to_charger(L.station_drop_pose(o.station_id)[:2])
        return p.energy_wh >= B.required_energy_wh(self.battery, d1 + d2, to_charger)

    def _score(self, p: _Projection, o: OrderView, now: float, congestion: Dict[str, float]) -> _Scored:
        w, v = self.weights, p.view
        d1, d2 = order_distance(p.end_xy, o.item_id, o.station_id)
        delay = w.congestion * congestion.get(L.ITEMS[o.item_id].aisle, 0.0)
        est_finish = p.busy_until + service_time(p.end_xy, o.item_id, o.station_id) + delay
        charge = 1.0 if p.energy_wh is None else max(0.0, min(1.0, p.energy_wh / self.battery.capacity_wh))
        cost = (est_finish + w.late * max(0.0, est_finish - o.deadline) + w.load * p.queue
                + w.failure * v.recent_failures + w.pickup_distance * d1 + w.delivery_distance * d2
                + w.low_battery * (1.0 - charge) + w.obstacles * v.obstacle_congestion)
        used = B.energy_for_task(self.battery, d1 + d2)
        return _Scored(cost, est_finish, used)

    def plan(self, orders, robots, now, congestion=None):
        congestion = congestion or {}
        proj: Dict[str, _Projection] = {
            r.robot_id: _Projection(r, max(now, r.busy_until), r.end_xy or (r.x, r.y), len(r.queue), r.battery_wh)
            for r in robots}

        def rank(o: OrderView) -> Tuple[float, float]:
            best = min((service_time(p.end_xy, o.item_id, o.station_id) for p in proj.values()), default=0.0)
            return (o.deadline - now - best - PRIORITY_SLACK_BONUS * o.priority, o.arrival)

        assignments: List[Assignment] = []
        for o in sorted(orders, key=rank):
            options = [(self._score(p, o, now, congestion), rid) for rid, p in proj.items()
                       if self._eligible(p, o) and self._has_energy(p, o)]
            if not options:
                continue                         # nobody suitable: keep the order queued
            scored, rid = min(options, key=lambda item: item[0].cost)
            p = proj[rid]
            energy = None if p.energy_wh is None else p.energy_wh - scored.energy_wh
            proj[rid] = _Projection(p.view, scored.est_finish, L.station_drop_pose(o.station_id)[:2], p.queue + 1, energy)
            assignments.append(Assignment(o.order_id, rid, scored.est_finish, scored.cost))
        return assignments


SCHEDULERS = {s.name: s for s in (DeadlineAwareScheduler, NearestIdleScheduler)}


def make_scheduler(name: str) -> Scheduler:
    cls = SCHEDULERS.get(name, DeadlineAwareScheduler)
    return cls()
