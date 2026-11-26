"""Forward / inverse kinematics of the 4-DOF warehouse arm (pure python, no ROS).

Joint conventions (match mobile_manipulator.urdf.xacro):
    q1  turret yaw about +z (positive = counter-clockwise seen from above)
    q2  shoulder pitch about +y (positive = tilt the upper arm *forward*, 0 = straight up)
    q3  elbow pitch about +y     (positive = fold the forearm further forward/down)
    q4  wrist pitch about +y     (positive = tilt the hand further forward/down)

All links extend along their local +z axis.  Measured from the vertical, link angles are
    phi1 = q2,  phi2 = q2 + q3,  phi3 = q2 + q3 + q4
and the planar position of the hand reference point in the arm plane is
    r = L1 sin(phi1) + L2 sin(phi2) + L3 sin(phi3)
    z = L1 cos(phi1) + L2 cos(phi2) + L3 cos(phi3)
A hand pointing horizontally forward has phi3 = pi/2.

Frame: "arm frame" has its origin at the shoulder axis (centre of arm_joint2) and x forward.
"""
from __future__ import annotations

import math
from typing import Optional, Tuple

# Geometry (metres) -- keep in sync with the xacro
DECK_Z = 0.20                                       # top of the RC rover deck
MAST_H = 0.10                                       # the arm sits on a 10 cm mast above the deck
BASE_TO_SHOULDER = (0.08, 0.0, DECK_Z + MAST_H + 0.04 + 0.06)   # mast + arm_base_link + joint1 + link1 offset
L1 = 0.26
L2 = 0.26
L3 = 0.05 + 0.03 + 0.035 + 0.0   # wrist->gripper origin (0.05) + finger origin (0.03) + half finger (0.035)
GRIP_REACH = L3                                   # distance wrist axis -> grasp centre

Q_LIMITS = {
    "q1": (-3.2, 3.2),       # the turret turns all the way round: shelf in front, basket behind
    "q2": (-1.5, 1.8),
    "q3": (-0.5, 2.9),
    "q4": (-2.5, 2.5),
}

# Named configurations (q1, q2, q3, q4)
STOW = (0.0, -1.3, 2.85, -0.30)     # empty hand folded over the deck, inside the chassis footprint
READY = (0.0, 0.55, 1.50, -0.45)    # raised in front of the robot, gripper roughly level

ITEM_HALF_HEIGHT = 0.04

# Rear cargo basket (see the xacro): the item stands in a pocket on the basket floor; the hand comes down over it
# pointing backwards (turret at +pi) with the fingers either side of the item.
BASKET_X = -0.18                    # basket floor centre in base_link (release point)
BASKET_FLOOR_Z = 0.21               # top of the basket floor
BASKET_WALL_TOP_Z = BASKET_FLOOR_Z + 0.07
BASKET_GAP = 0.003                  # release height of the item bottom above the floor
BASKET_POINT = (BASKET_X, 0.0, BASKET_FLOOR_Z + ITEM_HALF_HEIGHT + BASKET_GAP)
BASKET_ABOVE_POINT = (BASKET_X, 0.0, BASKET_WALL_TOP_Z + ITEM_HALF_HEIGHT + 0.015)   # item clears the walls
BASKET_YAW = math.pi                # turret angle for the basket
BASKET_ITEM_X_RANGE = (-0.21, -0.15)     # where a loose item can be in the basket (back wall .. front lip)
BASKET_CLEAR_POINT = (BASKET_X, 0.0, 0.45)    # hand fully above the basket: safe to start the turret swing

# Turret swing between the shelf side and the basket side is done in this tucked pose: grasp point 16 cm in front
# of the turret axis, 30 cm above the shoulder (arm nearly upright).  Only q1 changes during the swing, so the arm
# and a held item move on a circle of < 0.27 m radius, inside the 0.34 m robot radius.
TUCK_POINT = (BASE_TO_SHOULDER[0] + 0.16, 0.0, BASE_TO_SHOULDER[2] + 0.30)

MAX_SAG_CORRECTION = 0.03           # m; a larger difference means a fault, not gravity sag


def forward(q: Tuple[float, float, float, float]) -> Tuple[float, float, float]:
    """Grasp-centre position in the *base_link* frame."""
    q1, q2, q3, q4 = q
    p1 = q2
    p2 = q2 + q3
    p3 = q2 + q3 + q4
    r = L1 * math.sin(p1) + L2 * math.sin(p2) + L3 * math.sin(p3)
    z = L1 * math.cos(p1) + L2 * math.cos(p2) + L3 * math.cos(p3)
    x = BASE_TO_SHOULDER[0] + r * math.cos(q1)
    y = BASE_TO_SHOULDER[1] + r * math.sin(q1)
    return (x, y, BASE_TO_SHOULDER[2] + z)


def link_points(q: Tuple[float, float, float, float]):
    """Elbow, wrist and grasp points in base_link (for clearance checks / debugging)."""
    q1, q2, q3, q4 = q
    p1, p2, p3 = q2, q2 + q3, q2 + q3 + q4
    pts = []
    r = z = 0.0
    for L, p in ((L1, p1), (L2, p2), (L3, p3)):
        r += L * math.sin(p)
        z += L * math.cos(p)
        pts.append((BASE_TO_SHOULDER[0] + r * math.cos(q1),
                    BASE_TO_SHOULDER[1] + r * math.sin(q1),
                    BASE_TO_SHOULDER[2] + z))
    return pts


def inverse(target_xyz: Tuple[float, float, float], pitch: float = math.pi / 2.0, q1_hint: float = 0.0
            ) -> Optional[Tuple[float, float, float, float]]:
    """Solve (q1..q4) so that the grasp centre is at ``target_xyz`` (base_link frame) with the
    hand direction ``pitch`` from vertical (pi/2 = horizontal, pointing away from the turret).  Elbow-up solution.
    The turret turns more than a full half circle, so q1 is taken from the 2*pi branch closest to ``q1_hint``
    (use BASKET_YAW for targets behind the turret).  Returns None when the point is unreachable or violates a
    joint limit."""
    tx = target_xyz[0] - BASE_TO_SHOULDER[0]
    ty = target_xyz[1] - BASE_TO_SHOULDER[1]
    tz = target_xyz[2] - BASE_TO_SHOULDER[2]
    r = math.hypot(tx, ty)
    q1 = math.atan2(ty, tx) if r > 1e-6 else q1_hint
    q1 += 2.0 * math.pi * round((q1_hint - q1) / (2.0 * math.pi))
    # back off along the hand direction to get the wrist point
    wr = r - L3 * math.sin(pitch)
    wz = tz - L3 * math.cos(pitch)
    d2 = wr * wr + wz * wz
    d = math.sqrt(d2)
    if d > (L1 + L2) - 1e-4 or d < abs(L1 - L2) + 1e-4:
        return None
    cos_beta = (L1 * L1 + L2 * L2 - d2) / (2.0 * L1 * L2)      # interior elbow angle
    cos_beta = max(-1.0, min(1.0, cos_beta))
    beta = math.acos(cos_beta)
    q3 = math.pi - beta                                          # forearm folds forward
    alpha = math.atan2(wr, wz)                                   # shoulder->wrist, from vertical
    delta = math.atan2(L2 * math.sin(q3), L1 + L2 * math.cos(q3))
    q2 = alpha - delta
    q4 = pitch - q2 - q3
    q = (q1, q2, q3, q4)
    for val, key in zip(q, ("q1", "q2", "q3", "q4")):
        lo, hi = Q_LIMITS[key]
        if val < lo - 1e-6 or val > hi + 1e-6:
            return None
    return q


def sag_corrected(target, commanded, measured):
    """Shift ``target`` by the error between where the hand was sent and where the joint encoders say it is.
    The joint controllers have no integral term, so the extended arm hangs a little below its command."""
    return tuple(t + max(-MAX_SAG_CORRECTION, min(MAX_SAG_CORRECTION, c - m))
                 for t, c, m in zip(target, commanded, measured))


def tuck(q1: float) -> Tuple[float, float, float, float]:
    """The tucked swing pose with the turret at ``q1`` (0 = shelf side, BASKET_YAW = basket side)."""
    q = inverse(TUCK_POINT)
    assert q is not None, "tuck pose unreachable"
    return (q1, q[1], q[2], q[3])


def interpolate(q_a, q_b, n: int):
    """n+1 joint-space waypoints from q_a to q_b (inclusive)."""
    return [tuple(a + (b - a) * i / n for a, b in zip(q_a, q_b)) for i in range(n + 1)]
