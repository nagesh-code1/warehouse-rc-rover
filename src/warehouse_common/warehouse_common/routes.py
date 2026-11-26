"""Routes through the managed south cross-aisle (pure python, no ROS).

A robot travels from pocket to pocket: aisle -> corridor -> station, station -> corridor -> bay, and so on.
Before it enters the corridor it owns every cell between the two pockets and its destination, so a robot in the
corridor never has to stop for anybody.  ``waypoints`` keeps it on the lane centre, away from robots standing in
other pockets; ``cells_for_span`` pads the route so that two robots on disjoint cells can not touch.
"""
from __future__ import annotations

import math
from typing import List, Tuple

from . import layout as L

CELL_PAD = 0.45              # robot half-length + margin: a robot centred on a column stays inside that cell
WAYPOINT_SKIP = 0.30         # a corridor waypoint closer than this to the robot is not worth driving to
POCKET_Y = -6.05             # south of this line the robot body is clear of the corridor lane
AISLE_CLEAR_Y = L.SHELF_Y0 + 0.40   # north of this line the robot body is inside the aisle

Point = Tuple[float, float]
Pose = Tuple[float, float, float]


def in_aisle(y: float) -> bool:
    return y > L.SHELF_Y0 - 0.1


def column_x(x: float, y: float) -> float:
    """x at which a robot at (x, y) crosses the corridor: aisles are entered and left on their centre line."""
    if in_aisle(y):
        return min(L.AISLE_X.values(), key=lambda ax: abs(ax - x))
    return x


def cells_for_span(x_a: float, x_b: float) -> List[str]:
    lo, hi = min(x_a, x_b) - CELL_PAD, max(x_a, x_b) + CELL_PAD
    return [cid for cid, c in L.CROSS_CELLS.items() if c.x1 > lo and c.x0 < hi]


def route_cells(start: Point, goal: Point) -> List[str]:
    """Every corridor cell a robot needs to drive from ``start`` to ``goal``."""
    return cells_for_span(column_x(*start), column_x(*goal))


def waypoints(start: Point, goal: Pose) -> List[Pose]:
    """Poses to drive through, ending with ``goal``.  Intermediate poses lie on the corridor lane."""
    x0, x1 = column_x(*start), column_x(goal[0], goal[1])
    lane = [(x0, L.CORRIDOR_Y), (x1, L.CORRIDOR_Y)]
    out: List[Pose] = []
    prev = start
    for i, wp in enumerate(lane):
        if math.dist(prev, wp) < WAYPOINT_SKIP:
            continue
        nxt = lane[i + 1] if i + 1 < len(lane) and math.dist(wp, lane[i + 1]) >= WAYPOINT_SKIP else goal[:2]
        out.append((wp[0], wp[1], math.atan2(nxt[1] - wp[1], nxt[0] - wp[0])))
        prev = wp
    out.append(goal)
    return out


def stations_by_distance(start: Point) -> List[str]:
    """Packing stations ordered by the corridor distance from ``start``, nearest first."""
    x = column_x(*start)
    return sorted(L.STATIONS, key=lambda sid: abs(L.STATIONS[sid].drop_x - x))


def clear_of_corridor(y: float) -> bool:
    return y <= POCKET_Y or y >= AISLE_CLEAR_Y
