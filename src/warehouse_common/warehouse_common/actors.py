"""Workers and forklifts: routes and behaviour of the moving people and vehicles (pure python, no ROS).

Actors are physical Gazebo models.  ``ActorBehaviour`` only ever produces a velocity command, the physics engine
moves the model.  Nothing here feeds the robots: they have to detect actors with their LiDAR.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass
from typing import Dict, Optional, Sequence, Tuple

from . import layout as L

WORKER, FORKLIFT = "worker", "forklift"
MOVING, PAUSED, YIELDING = "MOVING", "PAUSED", "YIELDING"
ROBOT_RADIUS = 0.34
ARRIVAL_TOLERANCE = 0.08
SLOWDOWN_DISTANCE = 0.40
MIN_APPROACH_SPEED = 0.10
TURN_GAIN = 2.0
MAX_TURN_RATE = 1.5
AHEAD_COSINE = 0.3            # an obstacle counts as "in front" within about 70 degrees of the walking direction

Waypoint = Tuple[float, float]
Point = Tuple[float, float]


@dataclass(frozen=True)
class ActorSpec:
    name: str
    kind: str
    route: Tuple[Waypoint, ...]
    speed_min: float
    speed_max: float
    pause_min: float
    pause_max: float
    pause_chance: float           # chance of a break at a waypoint
    turn_back_chance: float       # chance of turning around at a waypoint
    yield_distance: float         # stops when a robot is this close (centre to centre) in front
    yield_timeout: float          # then turns back after this long, so nobody waits for ever
    radius: float = 0.25
    half_length: float = 0.25
    half_width: float = 0.25
    rotates: bool = True          # people turn to face where they walk; the forklift shuttles along its axis
    loading_stops: bool = False   # always stops at every waypoint

    @property
    def start(self) -> Tuple[float, float, float]:
        return (self.route[0][0], self.route[0][1], 0.0)


ACTORS: Dict[str, ActorSpec] = {
    "worker_1": ActorSpec(
        "worker_1", WORKER, ((-0.6, -3.95), (-0.6, -5.7), (1.75, -5.7), (1.75, -3.95)),
        speed_min=0.45, speed_max=0.95, pause_min=1.5, pause_max=6.0, pause_chance=0.45, turn_back_chance=0.20,
        yield_distance=0.95, yield_timeout=8.0),
    "worker_2": ActorSpec(
        "worker_2", WORKER, ((1.0, 3.95), (2.4, 3.95), (4.2, 3.95), (4.2, -3.9), (3.3, -4.0), (3.3, -5.7)),
        speed_min=0.45, speed_max=0.90, pause_min=1.5, pause_max=5.0, pause_chance=0.35, turn_back_chance=0.15,
        yield_distance=0.95, yield_timeout=8.0),
    "forklift_1": ActorSpec(
        "forklift_1", FORKLIFT, ((-3.4, -5.45), (0.0, -5.45), (3.4, -5.45)),
        speed_min=0.35, speed_max=0.70, pause_min=4.0, pause_max=10.0, pause_chance=1.0, turn_back_chance=0.10,
        yield_distance=1.6, yield_timeout=6.0, radius=1.03, half_length=0.9, half_width=0.5, rotates=False,
        loading_stops=True),
}


@dataclass(frozen=True)
class ScriptedHold:
    """Demo mode: wait at waypoint ``waypoint`` until simulation time ``release_time``, once."""
    waypoint: int
    release_time: float


# Demo timing: each actor reaches a robot's route at a known moment of the judging run.
DEMO_SCRIPT: Dict[str, Tuple[ScriptedHold, ...]] = {
    "worker_1": (ScriptedHold(0, 45.0),),
    "worker_2": (ScriptedHold(0, 30.0),),
    "forklift_1": (ScriptedHold(0, 70.0),),
}


@dataclass(frozen=True)
class ActorCommand:
    vx: float                     # body frame, m/s
    vy: float
    wz: float
    status: str


def world_to_body(vx: float, vy: float, yaw: float) -> Tuple[float, float]:
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * vx + s * vy, -s * vx + c * vy)


def body_to_world(vx: float, vy: float, yaw: float) -> Tuple[float, float]:
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * vx - s * vy, s * vx + c * vy)


class ActorBehaviour:
    """Walks a route back and forth with random speed, breaks and changes of direction."""

    def __init__(self, spec: ActorSpec, seed: int = 0, randomness: float = 1.0,
                 script: Sequence[ScriptedHold] = ()) -> None:
        self.spec = spec
        self.rng = random.Random(f"{spec.name}:{seed}")
        self.randomness = max(0.0, min(1.0, randomness))
        self.script = list(script)
        self.index = 0
        self.direction = 1
        self.pause_until: Optional[float] = None
        self.yield_since: Optional[float] = None
        self.speed = self._new_speed()

    def _new_speed(self) -> float:
        middle = (self.spec.speed_min + self.spec.speed_max) / 2.0
        spread = (self.spec.speed_max - self.spec.speed_min) / 2.0 * self.randomness
        return self.rng.uniform(middle - spread, middle + spread)

    def _chance(self, probability: float) -> bool:
        return self.rng.random() < probability * self.randomness

    def _pause_length(self) -> float:
        middle = (self.spec.pause_min + self.spec.pause_max) / 2.0
        spread = (self.spec.pause_max - self.spec.pause_min) / 2.0 * self.randomness
        return self.rng.uniform(middle - spread, middle + spread)

    def _advance(self) -> None:
        last = len(self.spec.route) - 1
        if self._chance(self.spec.turn_back_chance):
            self.direction = -self.direction
        if not 0 <= self.index + self.direction <= last:
            self.direction = -self.direction
        self.index += self.direction
        self.speed = self._new_speed()

    def _arrive(self, now: float) -> None:
        held = next((h for h in self.script if h.waypoint == self.index), None)
        if held is not None:
            self.script.remove(held)
            if now < held.release_time:
                self.pause_until = held.release_time
                return
        pause_due = self.spec.loading_stops or self._chance(self.spec.pause_chance)
        if pause_due:
            self.pause_until = now + self._pause_length()
        else:
            self._advance()

    def _robot_in_front(self, x: float, y: float, ux: float, uy: float, robots: Sequence[Point]) -> bool:
        for rx, ry in robots:
            dist = math.hypot(rx - x, ry - y)
            if dist < 1e-6:
                return True
            reach = self.spec.yield_distance
            if dist <= reach and ((rx - x) * ux + (ry - y) * uy) / dist >= AHEAD_COSINE:
                return True
        return False

    def _turn_rate(self, yaw: float, heading: float) -> float:
        if not self.spec.rotates:
            return 0.0
        return max(-MAX_TURN_RATE, min(MAX_TURN_RATE, TURN_GAIN * L.wrap_angle(heading - yaw)))

    def step(self, now: float, x: float, y: float, yaw: float, robots: Sequence[Point]) -> ActorCommand:
        if self.pause_until is not None:
            if now < self.pause_until:
                return ActorCommand(0.0, 0.0, 0.0, PAUSED)
            self.pause_until = None
            self._advance()
        tx, ty = self.spec.route[self.index]
        dist = math.hypot(tx - x, ty - y)
        if dist <= ARRIVAL_TOLERANCE:
            self._arrive(now)
            return ActorCommand(0.0, 0.0, 0.0, PAUSED if self.pause_until is not None else MOVING)
        ux, uy = (tx - x) / dist, (ty - y) / dist
        heading = math.atan2(uy, ux)
        if self._robot_in_front(x, y, ux, uy, robots):
            if self.yield_since is None:
                self.yield_since = now
            if now - self.yield_since < self.spec.yield_timeout:
                return ActorCommand(0.0, 0.0, self._turn_rate(yaw, heading), YIELDING)
            self.yield_since = None
            self.direction = -self.direction
            self.index = max(0, min(len(self.spec.route) - 1, self.index + self.direction))
            return ActorCommand(0.0, 0.0, 0.0, MOVING)
        self.yield_since = None
        speed = self.speed if dist >= SLOWDOWN_DISTANCE else max(MIN_APPROACH_SPEED, self.speed * dist / SLOWDOWN_DISTANCE)
        vx, vy = world_to_body(ux * speed, uy * speed, yaw)
        return ActorCommand(vx, vy, self._turn_rate(yaw, heading), MOVING)


def footprint_gap(robot_xy: Point, spec: ActorSpec, actor_pose: Tuple[float, float, float]) -> float:
    """Free space between the robot's body and the actor's body, in metres (evaluation only)."""
    ax, ay, yaw = actor_pose
    dx, dy = robot_xy[0] - ax, robot_xy[1] - ay
    if spec.rotates:
        return max(0.0, math.hypot(dx, dy) - spec.radius - ROBOT_RADIUS)
    local_x, local_y = world_to_body(dx, dy, yaw)
    out_x = max(abs(local_x) - spec.half_length, 0.0)
    out_y = max(abs(local_y) - spec.half_width, 0.0)
    return max(0.0, math.hypot(out_x, out_y) - ROBOT_RADIUS)
