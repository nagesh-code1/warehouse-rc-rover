"""States, transitions and exceptions of the robot agent."""
import math

IDLE, ASSIGNED = "IDLE", "ASSIGNED"
NAV_SHELF, WAIT_AISLE = "NAVIGATING_TO_SHELF", "WAITING_FOR_AISLE"
POSITIONING, PICKING = "POSITIONING_FOR_PICKUP", "PICKING"
NAV_PACK, WAIT_PACK, DROPPING = "NAVIGATING_TO_PACKING", "WAITING_FOR_PACKING", "DROPPING"
COMPLETED, RECOVERING, FAULTED = "COMPLETED", "RECOVERING", "FAULTED"
WAIT_CHARGER, NAV_CHARGER = "WAITING_FOR_CHARGER", "NAVIGATING_TO_CHARGER"
DOCKING, CHARGING, UNDOCKING = "DOCKING", "CHARGING", "UNDOCKING"

ALLOWED = {
    IDLE: {ASSIGNED, WAIT_CHARGER, NAV_CHARGER, FAULTED},
    ASSIGNED: {WAIT_AISLE, NAV_SHELF, IDLE, RECOVERING, FAULTED},
    WAIT_AISLE: {NAV_SHELF, ASSIGNED, RECOVERING, IDLE, FAULTED},
    NAV_SHELF: {POSITIONING, WAIT_AISLE, RECOVERING, IDLE, FAULTED},
    POSITIONING: {PICKING, NAV_SHELF, RECOVERING, IDLE, FAULTED},
    PICKING: {NAV_PACK, RECOVERING, IDLE, FAULTED},
    NAV_PACK: {WAIT_PACK, DROPPING, RECOVERING, IDLE, FAULTED},
    WAIT_PACK: {NAV_PACK, DROPPING, RECOVERING, IDLE, FAULTED},
    DROPPING: {COMPLETED, RECOVERING, IDLE, FAULTED},
    COMPLETED: {IDLE, ASSIGNED, RECOVERING, FAULTED},
    WAIT_CHARGER: {NAV_CHARGER, RECOVERING, IDLE, FAULTED},
    NAV_CHARGER: {WAIT_CHARGER, DOCKING, RECOVERING, IDLE, FAULTED},
    DOCKING: {CHARGING, UNDOCKING, RECOVERING, IDLE, FAULTED},
    CHARGING: {UNDOCKING, RECOVERING, IDLE, FAULTED},
    UNDOCKING: {RECOVERING, IDLE, FAULTED},
    RECOVERING: {IDLE, ASSIGNED, NAV_SHELF, NAV_PACK, WAIT_AISLE, WAIT_PACK, POSITIONING, PICKING, DROPPING,
                 COMPLETED, WAIT_CHARGER, NAV_CHARGER, UNDOCKING, FAULTED},
    FAULTED: {IDLE},
}


class OrderAbort(Exception):
    """The current order must be dropped (reset, revoked reservation ...)."""


class TaskFailed(Exception):
    def __init__(self, kind: str, detail: str) -> None:
        super().__init__(detail)
        self.kind, self.detail = kind, detail


class BatteryInterrupt(Exception):
    """The order is handed back before the item was picked, because the robot has to charge first."""

    def __init__(self, reason: str) -> None:
        super().__init__(reason)
        self.reason = reason


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
