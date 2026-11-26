"""Hackathon demo: the scripted timeline and the checklist of what was really observed (pure python, no ROS).

The timeline only contains requests a warehouse operator could make: submit orders, change the arrival rate and ask
a worker or forklift to walk a route.  The checklist starts empty and a step is ticked only by evidence from the
running system (WarehouseEvent, RobotStatus, MetricsSnapshot).  Nothing here can mark a step as passed on its own.
"""
from __future__ import annotations

import re
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

ORDERS, RATE, ACTOR = "orders", "rate", "actor"
LOW_BATTERY_PERCENT = 30.0
MIN_CHARGE_RISE_PERCENT = 1.0


@dataclass(frozen=True)
class DemoAction:
    at: float                   # simulation seconds after the warehouse started running
    kind: str                   # ORDERS | RATE | ACTOR
    payload: Tuple              # ORDERS: (item ids, station) | RATE: (orders/min,) | ACTOR: (json-able dict,)
    label: str


TIMELINE: Tuple[DemoAction, ...] = (
    DemoAction(0.0, ORDERS, (("item_01",), "PK1"), "order for aisle A0 to PK1"),
    DemoAction(1.0, ORDERS, (("item_07",), "PK2"), "order for aisle A2 to PK2"),
    DemoAction(2.0, ORDERS, (("item_11",), "PK3"), "order for aisle A3 to PK3"),
    DemoAction(25.0, ACTOR, ({"actor": "worker_1", "action": "cross", "from": [1.25, -3.9], "to": [1.25, -5.9]},),
               "worker_1 walks across the corridor at x=1.25"),
    DemoAction(50.0, ACTOR, ({"actor": "forklift_1", "action": "block", "at": [0.0, -5.25], "duration": 20.0},),
               "forklift_1 stops in the corridor at x=0 for 20 s"),
    DemoAction(70.0, ORDERS, (("item_03",), "PK1"), "second wave: aisle A1 to PK1"),
    DemoAction(71.0, ORDERS, (("item_09",), "PK2"), "second wave: aisle A2 to PK2"),
    DemoAction(90.0, RATE, (2.0,), "random orders continue at 2 per minute"),
)

STEP_TITLES: Dict[int, str] = {
    1: "multiple orders arrive",
    2: "3 robots receive different tasks",
    3: "robots enter different aisles",
    4: "traffic coordination occurs",
    5: "worker crosses a robot's path",
    6: "robot slows or stops",
    7: "robot resumes",
    8: "forklift blocks another path",
    9: "robot replans",
    10: "one robot reaches low battery",
    11: "robot requests charging",
    12: "robot docks",
    13: "battery increases",
    14: "robot returns to the fleet",
    15: "orders continue",
    16: "dashboard KPIs are published",
}

# step -> (pattern on "<category> <detail>", step that must already have been observed)
_EVENT_RULES: Dict[int, Tuple[str, Optional[int]]] = {
    4: (r"^(wait|deadlock_prevented)\b", None),
    5: (r"(worker|human).*(detect|cross|yield)|(detect|cross|yield).*(worker|human)", None),
    6: (r"^obstacle_yield\b|reduced speed|slow|caution|stop zone|yield|stopped for|safety stop", 5),
    7: (r"resum|path clear|cleared path|obstacle.clear", 6),
    8: (r"forklift.*(block|detect|yield)|(block|detect|yield).*forklift", None),
    9: (r"^dynamic_replan\b|replan|alternative route", 8),
    10: (r"^battery_(low|urgent|critical)\b|low.?battery|battery.*\blow\b", None),
    11: (r"request\w*\s+(a\s+)?charg|charg\w*[ _].*(request|reserv)", 10),
    12: (r"^dock_succeeded\b|dock\w*\s+success|\bdocked\b|docking (ok|complete)", 11),
}
_ALERT_ZONES = ("WARNING", "CAUTION", "STOP")
_SLOW_ZONES = ("CAUTION", "STOP")


@dataclass
class Observation:
    t: float
    evidence: str


@dataclass
class DemoChecklist:
    robot_count: int = 3
    observed: Dict[int, Observation] = field(default_factory=dict)
    orders_seen: int = 0
    _tasks: Dict[str, str] = field(default_factory=dict)
    _aisles: Dict[str, str] = field(default_factory=dict)
    _slowed: set = field(default_factory=set)
    _charging_robot: str = ""
    _dock_battery: Optional[float] = None

    def _mark(self, step: int, t: float, evidence: str) -> None:
        if step not in self.observed:
            self.observed[step] = Observation(t, evidence)

    def on_event(self, t: float, category: str, robot: str, detail: str) -> None:
        text = f"{category} {detail}".lower()
        if category == "order_created":
            self.orders_seen += 1
            if self.orders_seen >= 2:
                self._mark(1, t, f"{self.orders_seen} order_created events")
        if category == "order_completed" and 12 in self.observed:
            self._mark(15, t, f"{detail} (after docking)")
        if "fail" in text:
            return
        for step, (pattern, needs) in _EVENT_RULES.items():
            if re.search(pattern, text) and (needs is None or needs in self.observed):
                self._mark(step, t, f"[{category}] {robot} {detail}".strip())
                if step == 12:
                    self._charging_robot = robot

    def _track_safety(self, t: float, robot: str, zone: str, nearest: str) -> None:
        """The robot's own sensor verdict in RobotStatus is direct evidence for the human and forklift steps."""
        if nearest == "worker" and zone in _ALERT_ZONES:
            self._mark(5, t, f"{robot} sensors: worker in {zone} zone")
        if nearest == "forklift" and zone in _SLOW_ZONES:
            self._mark(8, t, f"{robot} sensors: forklift in {zone} zone")
        if 5 in self.observed and zone in _SLOW_ZONES:
            self._mark(6, t, f"{robot} slowed down in {zone} zone")
            self._slowed.add(robot)
        if zone == "CLEAR" and robot in self._slowed:
            self._mark(7, t, f"{robot} is clear of the obstacle again")

    def on_status(self, t: float, robot: str, state: str, order_id: str, battery: float, aisle: str,
                  safety_zone: str = "", nearest_obstacle: str = "", charging: bool = False) -> None:
        self._track_safety(t, robot, safety_zone, nearest_obstacle)
        if charging:
            self._mark(11, t, f"{robot} was granted a charger")
            self._mark(12, t, f"{robot} is docked and charging")
            self._charging_robot = self._charging_robot or robot
        self._tasks[robot] = order_id
        self._aisles[robot] = aisle
        active = {o for o in self._tasks.values() if o}
        if len(active) >= min(3, self.robot_count):
            self._mark(2, t, f"robots working on {sorted(active)}")
        aisles = {a for a in self._aisles.values() if a}
        if len(aisles) >= 2:
            self._mark(3, t, f"robots inside aisles {sorted(aisles)}")
        if battery < LOW_BATTERY_PERCENT:
            self._mark(10, t, f"{robot} battery {battery:.1f}%")
        if robot == self._charging_robot and 12 in self.observed:
            self._track_recharge(t, robot, state, order_id, battery)

    def _track_recharge(self, t: float, robot: str, state: str, order_id: str, battery: float) -> None:
        if self._dock_battery is None:
            self._dock_battery = battery
        self._dock_battery = min(self._dock_battery, battery) if 13 not in self.observed else self._dock_battery
        if battery >= self._dock_battery + MIN_CHARGE_RISE_PERCENT:
            self._mark(13, t, f"{robot} battery rose from {self._dock_battery:.1f}% to {battery:.1f}%")
        if 13 in self.observed and order_id and "CHARG" not in state and "DOCK" not in state:
            self._mark(14, t, f"{robot} is working on {order_id} again")

    def on_metrics(self, t: float, completed: int) -> None:
        if completed >= 1:
            self._mark(16, t, f"/warehouse/metrics reports {completed} completed orders")

    @property
    def complete(self) -> bool:
        return len(self.observed) == len(STEP_TITLES)

    def missing(self) -> List[int]:
        return [s for s in STEP_TITLES if s not in self.observed]

    def report_lines(self) -> List[str]:
        lines = []
        for step, title in STEP_TITLES.items():
            ob = self.observed.get(step)
            if ob:
                lines.append(f"[PASS] {step:2d}. {title}  (t={ob.t:.0f}s: {ob.evidence})")
            else:
                lines.append(f"[ -- ] {step:2d}. {title}  (not observed)")
        lines.append(f"{len(self.observed)}/{len(STEP_TITLES)} demo steps observed in the running system")
        return lines

    def as_dict(self) -> dict:
        return {"observed": len(self.observed), "total": len(STEP_TITLES),
                "steps": [{"step": s, "title": title, "observed": s in self.observed,
                           "t": self.observed[s].t if s in self.observed else None,
                           "evidence": self.observed[s].evidence if s in self.observed else ""}
                          for s, title in STEP_TITLES.items()]}
