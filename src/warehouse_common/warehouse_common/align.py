"""Fine alignment of the base on a pick / drop pose (pure python, no ROS), written for the 4WD skid-steer rover.

The old rotate-drive-rotate loop turned the robot to FACE the target point even for a 2 cm offset, then crept, overshot
and turned again; at the slow turn rates it used (0.10-0.12 rad/s) a skid-steer base barely moves (tyre scrub), so it
never converged (Gazebo, 2026-11-26: heading errors up to 2.8 rad after 45 s).

Strategy here, in the frame of the TARGET pose:
  * lateral error (sideways along the shelf) up to ``lateral_tol`` is left to the arm: the turret reaches sideways
  * otherwise: turn on the spot to the target heading, then drive straight forward / back to fix the depth error
  * a larger lateral error falls back to a coarse "face the point, drive, turn back" correction
  * every turn command is at least ``min_turn`` rad/s, which a skid-steer base can actually execute
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Tuple


def wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class AlignConfig:
    lateral_tol: float = 0.05      # m left to the arm (it tolerates more, see arm_controller.LATERAL_TOLERANCE)
    depth_tol: float = 0.012       # m along the target heading (arm reach tolerance is 0.04)
    yaw_tol: float = 0.03          # rad
    coarse_pos_tol: float = 0.03   # m, when fixing a large lateral error by driving to the point
    min_turn: float = 0.25         # rad/s; slower turns stall a skid-steer base
    max_turn: float = 0.5
    max_speed: float = 0.10
    min_speed: float = 0.03
    max_reverse: float = 0.30      # m; closer targets behind the robot are reached by backing up


@dataclass(frozen=True)
class AlignCommand:
    v: float
    w: float
    done: bool
    phase: str


def errors(pose: Tuple[float, float, float], target: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """(depth, lateral, yaw) error of the robot in the target pose's frame: what must still be driven / turned."""
    x, y, yaw = pose
    tx, ty, tyaw = target
    ex, ey = tx - x, ty - y
    c, s = math.cos(tyaw), math.sin(tyaw)
    return (ex * c + ey * s, -ex * s + ey * c, wrap(tyaw - yaw))


def _turn(err: float, cfg: AlignConfig, gain: float = 1.6) -> float:
    w = max(-cfg.max_turn, min(cfg.max_turn, gain * err))
    return math.copysign(max(cfg.min_turn, abs(w)), err)


def command(pose: Tuple[float, float, float], target: Tuple[float, float, float],
            cfg: AlignConfig = AlignConfig()) -> AlignCommand:
    depth, lateral, yerr = errors(pose, target)
    if abs(lateral) > cfg.lateral_tol:
        # coarse: face the target point (or its opposite, to back up a short way), drive there
        x, y, yaw = pose
        dist = math.hypot(target[0] - x, target[1] - y)
        if dist > cfg.coarse_pos_tol:
            herr = wrap(math.atan2(target[1] - y, target[0] - x) - yaw)
            direction = 1.0
            if abs(herr) > math.pi / 2 and dist < cfg.max_reverse:
                herr, direction = wrap(herr - math.pi), -1.0
            if abs(herr) > 0.10:
                return AlignCommand(0.0, _turn(herr, cfg), False, "coarse_turn")
            v = direction * max(cfg.min_speed, min(cfg.max_speed, 0.8 * dist))
            return AlignCommand(v, max(-0.3, min(0.3, 1.5 * herr)), False, "coarse_drive")
    if abs(yerr) > cfg.yaw_tol:
        return AlignCommand(0.0, _turn(yerr, cfg), False, "heading")
    if abs(depth) > cfg.depth_tol:
        v = math.copysign(max(cfg.min_speed, min(cfg.max_speed, 0.8 * abs(depth))), depth)
        return AlignCommand(v, max(-0.2, min(0.2, 1.5 * yerr)), False, "depth")
    return AlignCommand(0.0, 0.0, True, "done")
