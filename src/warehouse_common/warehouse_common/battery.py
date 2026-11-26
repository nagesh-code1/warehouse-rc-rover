"""Simulated robot battery (pure python, no ROS).

``BatteryModel`` is immutable: ``step`` returns the state after ``dt`` seconds of an activity.  The power figures are
chosen so that a working robot reaches the URGENT level after roughly 12-15 simulated minutes.  Charging is much
faster than a real pack on purpose, so that a charge cycle fits into a demonstration.
"""
from __future__ import annotations

from dataclasses import dataclass, replace

IDLE, WAITING, MOVING, MANIPULATING, CHARGING = "IDLE", "WAITING", "MOVING", "MANIPULATING", "CHARGING"
_ACTIVITIES = (IDLE, WAITING, MOVING, MANIPULATING, CHARGING)

NORMAL, LOW, URGENT, CRITICAL, DEPLETED = "NORMAL", "LOW", "URGENT", "CRITICAL", "DEPLETED"
LOW_PCT, URGENT_PCT, CRITICAL_PCT = 30.0, 20.0, 10.0

CONTINUE, INTERRUPT = "CONTINUE", "INTERRUPT"

NOMINAL_SPEED = 0.33            # m/s average including turns and slow-downs
ORDER_MANIPULATION_S = 38.0     # pick + place
TIGHT_DEADLINE_RESERVE_SHARE = 0.5   # a tight deadline may use this share of the reserve
SECONDS_PER_HOUR = 3600.0


@dataclass(frozen=True)
class BatteryParams:
    capacity_wh: float = 13.0
    idle_w: float = 12.0
    waiting_w: float = 18.0
    moving_base_w: float = 30.0
    moving_w_per_mps: float = 60.0
    manipulating_w: float = 45.0
    charge_w: float = 180.0
    reserve_fraction: float = 0.10

    def __post_init__(self) -> None:
        positive = (self.capacity_wh, self.charge_w)
        non_negative = (self.idle_w, self.waiting_w, self.moving_base_w, self.moving_w_per_mps, self.manipulating_w)
        if min(positive) <= 0.0 or min(non_negative) < 0.0:
            raise ValueError("battery capacity, charge rate and power figures must be positive")
        if not 0.0 <= self.reserve_fraction < 1.0:
            raise ValueError("reserve_fraction must be within 0..1")


def power_for(params: BatteryParams, activity: str, speed: float = 0.0) -> float:
    """Electrical draw in watts; negative while charging."""
    table = {IDLE: params.idle_w, WAITING: params.waiting_w, MANIPULATING: params.manipulating_w,
             MOVING: params.moving_base_w + params.moving_w_per_mps * abs(speed), CHARGING: -params.charge_w}
    if activity not in table:
        raise ValueError(f"unknown battery activity '{activity}'")
    return table[activity]


def level_of(percent: float) -> str:
    if percent <= 0.0:
        return DEPLETED
    if percent <= CRITICAL_PCT:
        return CRITICAL
    if percent <= URGENT_PCT:
        return URGENT
    return LOW if percent <= LOW_PCT else NORMAL


@dataclass(frozen=True)
class BatteryModel:
    params: BatteryParams
    energy_wh: float
    energy_used_wh: float = 0.0
    energy_recovered_wh: float = 0.0
    power_w: float = 0.0

    @classmethod
    def full(cls, params: BatteryParams = BatteryParams()) -> "BatteryModel":
        return cls(params, params.capacity_wh)

    @classmethod
    def at_percent(cls, params: BatteryParams, percent: float) -> "BatteryModel":
        return cls(params, params.capacity_wh * max(0.0, min(100.0, percent)) / 100.0)

    @property
    def percent(self) -> float:
        return 100.0 * self.energy_wh / self.params.capacity_wh

    @property
    def level(self) -> str:
        return level_of(self.percent)

    @property
    def time_to_empty_s(self) -> float:
        return self.energy_wh / self.power_w * SECONDS_PER_HOUR if self.power_w > 0.0 else 0.0

    @property
    def time_to_full_s(self) -> float:
        return (self.params.capacity_wh - self.energy_wh) / self.params.charge_w * SECONDS_PER_HOUR

    def step(self, dt: float, activity: str, speed: float = 0.0) -> "BatteryModel":
        power = power_for(self.params, activity, speed)
        delta = power * max(0.0, dt) / SECONDS_PER_HOUR
        energy = max(0.0, min(self.params.capacity_wh, self.energy_wh - delta))
        moved = self.energy_wh - energy
        return replace(self, energy_wh=energy, power_w=power,
                       energy_used_wh=self.energy_used_wh + max(0.0, moved),
                       energy_recovered_wh=self.energy_recovered_wh + max(0.0, -moved))


def energy_for_task(params: BatteryParams, distance_m: float, manipulation_s: float = ORDER_MANIPULATION_S) -> float:
    """Energy in Wh to drive ``distance_m`` and run the arm for ``manipulation_s`` seconds."""
    travel_s = max(0.0, distance_m) / NOMINAL_SPEED
    joules = travel_s * power_for(params, MOVING, NOMINAL_SPEED) + manipulation_s * params.manipulating_w
    return joules / SECONDS_PER_HOUR


def reserve_wh(params: BatteryParams) -> float:
    return params.reserve_fraction * params.capacity_wh


def required_energy_wh(params: BatteryParams, distance_m: float, to_charger_m: float = 0.0,
                       manipulation_s: float = ORDER_MANIPULATION_S) -> float:
    """Order + the trip to a charger afterwards + the safety reserve."""
    return energy_for_task(params, distance_m + to_charger_m, manipulation_s) + reserve_wh(params)


def can_complete(model: BatteryModel, distance_m: float, to_charger_m: float = 0.0,
                 manipulation_s: float = ORDER_MANIPULATION_S) -> bool:
    return model.energy_wh >= required_energy_wh(model.params, distance_m, to_charger_m, manipulation_s)


def needs_charge(model: BatteryModel, idle: bool) -> bool:
    """URGENT or worse always goes to charge; a LOW robot uses a quiet moment."""
    return model.level in (URGENT, CRITICAL, DEPLETED) or (idle and model.level == LOW)


@dataclass(frozen=True)
class Decision:
    action: str
    reason: str


def decide_continuation(model: BatteryModel, remaining_wh: float, to_charger_wh: float, slack_s: float,
                        has_item: bool) -> Decision:
    """Finish the current order first, or stop it safely and charge?"""
    if has_item:
        return Decision(CONTINUE, "item in hand: delivering is the shortest safe way to free the robot")
    left = model.energy_wh - remaining_wh - to_charger_wh
    reserve = reserve_wh(model.params)
    if left >= reserve:
        return Decision(CONTINUE, f"{left:.1f} Wh left after the order, reserve {reserve:.1f} Wh")
    charge_s = (model.params.capacity_wh * 0.9 - model.energy_wh) / model.params.charge_w * SECONDS_PER_HOUR
    if left >= reserve * TIGHT_DEADLINE_RESERVE_SHARE and slack_s < charge_s:
        return Decision(CONTINUE, f"deadline in {slack_s:.0f} s is shorter than a {charge_s:.0f} s charge")
    return Decision(INTERRUPT, f"only {left:.1f} Wh would remain, reserve is {reserve:.1f} Wh")
