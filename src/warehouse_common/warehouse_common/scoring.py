"""Hackathon score aggregation (pure python, no ROS).

Turns the recorded WarehouseEvents, RobotStatus messages and the evaluation distances into the fields of
MetricsSnapshot.  Nothing is estimated here: a value that has not been measured yet stays ``UNMEASURED`` (-1) and the
dashboard shows it as a dash.
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

UNMEASURED = -1.0

_COUNTERS = {
    "dock_started": "docking_attempts", "dock_succeeded": "docking_successes", "dock_failed": "docking_failures",
    "battery_depleted": "battery_depletions", "task_interrupted": "tasks_interrupted",
    "human_violation": "human_violations", "forklift_violation": "forklift_violations",
    "near_miss_human": "human_near_misses", "near_miss_forklift": "forklift_near_misses",
    "obstacle_wait": "obstacle_waits", "dynamic_replan": "dynamic_replans",
    "intersection_wait": "intersection_waits", "emergency_stop": "emergency_stops",
}
_DOCK_FIELD = re.compile(r"\b(pos_cm|yaw_deg|time_s)=(\S+)")
_ALTERNATIVE_ROUTE_MARKS = ("switching to free station", "swapped")
_SAFETY_KEYS = {"min_human": "min_human_distance", "min_forklift": "min_forklift_distance",
                "min_robot": "min_robot_distance"}


@dataclass(frozen=True)
class DockSample:
    position_cm: float
    angle_deg: float
    time_s: float


def _valid_measure(value) -> bool:
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value) and value >= 0.0)


def parse_dock_detail(detail: str) -> Optional[DockSample]:
    """Read "pos_cm=.. yaw_deg=.. time_s=.." from a dock_succeeded event; None if any value is missing or invalid."""
    found: Dict[str, float] = {}
    for key, text in _DOCK_FIELD.findall(detail or ""):
        try:
            found[key] = float(text)
        except ValueError:
            return None
    values = [found.get(k) for k in ("pos_cm", "yaw_deg", "time_s")]
    if not all(_valid_measure(v) for v in values):
        return None
    return DockSample(*values)


def on_time_percent(completed: int, late: int) -> float:
    return UNMEASURED if completed <= 0 else 100.0 * (completed - late) / completed


def _mean(values: List[float]) -> float:
    return sum(values) / len(values) if values else UNMEASURED


def is_charging_idle(state: str, charging: bool, waiting_for: str) -> bool:
    """Time lost to charging: on the charger, or queued for one."""
    return charging or state in ("CHARGING", "WAITING_FOR_CHARGER") or "charger" in (waiting_for or "").lower()


class ScoreAggregator:
    def __init__(self) -> None:
        self.counts: Dict[str, int] = {name: 0 for name in _COUNTERS.values()}
        self.reservation_conflicts = 0
        self.alternative_routes = 0
        self.safe_task_events = 0
        self.docks: List[DockSample] = []
        self.energy: Dict[str, Tuple[float, float, int]] = {}      # robot -> used, recovered, battery-safe tasks
        self.charging_idle_s = 0.0
        self.status_seen = False
        self.min_distance: Dict[str, float] = {}

    def add_event(self, category: str, detail: str = "") -> None:
        if category in _COUNTERS:
            self.counts[_COUNTERS[category]] += 1
        if category == "dock_succeeded":
            sample = parse_dock_detail(detail)
            if sample is not None:
                self.docks.append(sample)
        elif category == "battery_safe_task":
            self.safe_task_events += 1
        elif category == "wait" and "expired" not in detail:
            self.reservation_conflicts += 1
        elif category == "recovery" and any(mark in detail for mark in _ALTERNATIVE_ROUTE_MARKS):
            self.alternative_routes += 1
        elif category == "sim" and "EMERGENCY STOP engaged" in detail:
            self.counts["emergency_stops"] += 1

    def observe_status(self, robot: str, state: str = "", charging: bool = False, waiting_for: str = "",
                       energy_used_wh: float = 0.0, energy_recovered_wh: float = 0.0,
                       battery_safe_tasks: int = 0, dt: float = 0.0) -> None:
        self.status_seen = True
        self.energy[robot] = (energy_used_wh, energy_recovered_wh, battery_safe_tasks)
        if is_charging_idle(state, charging, waiting_for):
            self.charging_idle_s += max(0.0, dt)

    def observe_safety(self, distances: dict) -> None:
        for key, field in _SAFETY_KEYS.items():
            value = distances.get(key)
            if _valid_measure(value):
                self.min_distance[field] = min(value, self.min_distance.get(field, math.inf))

    def fields(self) -> Dict[str, float]:
        """Values for the MetricsSnapshot fields owned by this class."""
        out: Dict[str, float] = dict(self.counts)
        out["reservation_conflicts"] = self.reservation_conflicts
        out["alternative_routes"] = self.alternative_routes
        out["on_time_percent"] = UNMEASURED
        out["docking_position_error_cm"] = _mean([d.position_cm for d in self.docks])
        out["docking_angle_error_deg"] = _mean([d.angle_deg for d in self.docks])
        out["docking_time_s"] = _mean([d.time_s for d in self.docks])
        # the robots' own counters survive a lost event; the events cover robots that have not reported yet
        out["battery_safe_tasks"] = max(self.safe_task_events, sum(e[2] for e in self.energy.values()))
        out["charging_idle_time_s"] = self.charging_idle_s if self.status_seen else UNMEASURED
        out["energy_used_wh"] = sum(e[0] for e in self.energy.values()) if self.energy else UNMEASURED
        out["energy_recovered_wh"] = sum(e[1] for e in self.energy.values()) if self.energy else UNMEASURED
        for field in _SAFETY_KEYS.values():
            out[field] = self.min_distance.get(field, UNMEASURED)
        return out


def _shown(value: float, digits: int) -> str:
    return "-" if value is None or value < 0 else f"{value:.{digits}f}"


def total_near_misses(fields: Dict[str, float]) -> int:
    return int(fields.get("near_misses", 0) + fields.get("human_near_misses", 0) +
               fields.get("forklift_near_misses", 0))


def scoreboard_rows(fields: Dict[str, float]) -> List[Tuple[str, str]]:
    """The official scoring values in display order."""
    return [
        ("Orders/min", _shown(fields.get("orders_per_minute", UNMEASURED), 2)),
        ("Completed orders", _shown(fields.get("orders_completed", UNMEASURED), 0)),
        ("Late orders", _shown(fields.get("orders_late", UNMEASURED), 0)),
        ("Collisions", _shown(fields.get("collisions", UNMEASURED), 0)),
        ("Docking accuracy (cm)", _shown(fields.get("docking_position_error_cm", UNMEASURED), 1)),
        ("Battery-safe tasks", _shown(fields.get("battery_safe_tasks", UNMEASURED), 0)),
        ("Charging idle time (s)", _shown(fields.get("charging_idle_time_s", UNMEASURED), 0)),
        ("Human violations", _shown(fields.get("human_violations", UNMEASURED), 0)),
        ("Near misses", str(total_near_misses(fields))),
        ("Minimum human distance (m)", _shown(fields.get("min_human_distance", UNMEASURED), 2)),
    ]
