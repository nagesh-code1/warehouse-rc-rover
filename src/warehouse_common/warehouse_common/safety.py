"""Human-aware safety logic (pure python): zones, collision prediction, yielding and the replanning trigger.

All inputs are tracks estimated from the robot's own LiDAR.  Distances are measured from the robot centre to the
tracked object.  Every threshold is a field of ``SafetyConfig`` and can be set as a ROS parameter of obstacle_tracker.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from . import layout as L
from . import tracking as T

CLEAR, WARNING, CAUTION, STOP = "CLEAR", "WARNING", "CAUTION", "STOP"
ZONE_ORDER = (CLEAR, WARNING, CAUTION, STOP)
ROBOT_RADIUS = 0.34
INTERSECTION_RADIUS = 1.0
CLOSING_SPEED = 0.05          # m/s, slower relative motion does not count as approaching
AHEAD_LIMIT = math.radians(100.0)
MOVING_SPEED = 0.10           # m/s, a track slower than this is treated as standing still


@dataclass(frozen=True)
class ZoneDistances:
    warning: float
    caution: float
    stop: float


@dataclass(frozen=True)
class SafetyConfig:
    worker: ZoneDistances = ZoneDistances(2.5, 1.6, 0.95)
    forklift: ZoneDistances = ZoneDistances(3.5, 2.4, 1.5)
    unknown: ZoneDistances = ZoneDistances(1.6, 1.0, 0.75)
    static_unknown_stop: float = 0.45         # a parked unknown object is the costmap's job until it is this close
    hysteresis: float = 0.15
    ttc_stop: float = 1.5
    ttc_caution: float = 3.5
    ttc_horizon: float = 6.0
    speed_scales: Dict[str, float] = field(default_factory=lambda: {CLEAR: 1.0, WARNING: 0.7, CAUTION: 0.35, STOP: 0.0})
    angular_scales: Dict[str, float] = field(default_factory=lambda: {CLEAR: 1.0, WARNING: 0.8, CAUTION: 0.6, STOP: 0.4})
    path_half_width: float = 0.60
    path_lookahead: float = 3.0
    path_prediction: float = 2.0
    worker_radius: float = 0.25
    forklift_radius: float = 0.55
    unknown_radius: float = 0.34
    yield_distance: float = 2.5


@dataclass(frozen=True)
class RobotMotion:
    x: float
    y: float
    yaw: float
    speed: float = 0.0            # signed speed along the heading

    @property
    def velocity(self) -> Tuple[float, float]:
        return (self.speed * math.cos(self.yaw), self.speed * math.sin(self.yaw))

    @property
    def travel_yaw(self) -> float:
        return self.yaw + math.pi if self.speed < 0.0 else self.yaw


@dataclass(frozen=True)
class SafetyDecision:
    zone: str = CLEAR
    speed_scale: float = 1.0
    angular_scale: float = 1.0
    nearest_id: int = 0
    nearest_type: str = ""
    nearest_distance: float = -1.0
    time_to_collision: float = -1.0


def zone_rank(zone: str) -> int:
    return ZONE_ORDER.index(zone)


def _distances(kind: str, cfg: SafetyConfig) -> ZoneDistances:
    return {T.WORKER: cfg.worker, T.FORKLIFT: cfg.forklift}.get(kind, cfg.unknown)


def collision_radius(kind: str, cfg: SafetyConfig) -> float:
    radius = {T.WORKER: cfg.worker_radius, T.FORKLIFT: cfg.forklift_radius}.get(kind, cfg.unknown_radius)
    return ROBOT_RADIUS + radius


def time_to_collision(track: T.Track, robot: RobotMotion, cfg: SafetyConfig) -> Optional[float]:
    """Seconds until the two bodies touch if both keep their velocity; None when they will not."""
    px, py = track.x - robot.x, track.y - robot.y
    rvx, rvy = robot.velocity
    wx, wy = track.vx - rvx, track.vy - rvy
    radius = collision_radius(track.obstacle_type, cfg)
    a = wx * wx + wy * wy
    b = 2.0 * (px * wx + py * wy)
    c = px * px + py * py - radius * radius
    if c <= 0.0:
        return 0.0
    if a < 1e-9 or b >= 0.0:
        return None
    disc = b * b - 4.0 * a * c
    if disc < 0.0:
        return None
    ttc = (-b - math.sqrt(disc)) / (2.0 * a)
    return ttc if 0.0 <= ttc <= cfg.ttc_horizon else None


def _relevant(track: T.Track, robot: RobotMotion) -> bool:
    """Is the object in the way, or coming closer?  Something behind a departing robot is neither."""
    px, py = track.x - robot.x, track.y - robot.y
    bearing = L.wrap_angle(math.atan2(py, px) - robot.travel_yaw)
    if abs(bearing) <= AHEAD_LIMIT:
        return True
    dist = math.hypot(px, py)
    if dist < 1e-6:
        return True
    rvx, rvy = robot.velocity
    return ((track.vx - rvx) * px + (track.vy - rvy) * py) / dist < -CLOSING_SPEED and track.speed > MOVING_SPEED


def _distance_zone(dist: float, limits: ZoneDistances, hysteresis: float, current: str) -> str:
    """The zone for a distance.  Leaving a zone the robot is already in takes ``hysteresis`` more distance."""
    for zone, limit in ((STOP, limits.stop), (CAUTION, limits.caution), (WARNING, limits.warning)):
        margin = hysteresis if zone_rank(current) >= zone_rank(zone) else 0.0
        if dist <= limit + margin:
            return zone
    return CLEAR


def _track_zone(track: T.Track, robot: RobotMotion, cfg: SafetyConfig, current: str) -> Tuple[str, Optional[float]]:
    dist = math.hypot(track.x - robot.x, track.y - robot.y)
    zone = _distance_zone(dist, _distances(track.obstacle_type, cfg), cfg.hysteresis, current)
    relevant = _relevant(track, robot)
    if not relevant and zone_rank(zone) > zone_rank(WARNING):
        zone = WARNING
    parked_unknown = track.obstacle_type == T.UNKNOWN and track.speed < MOVING_SPEED
    if parked_unknown and zone == STOP and dist > cfg.static_unknown_stop:
        zone = CAUTION
    ttc = time_to_collision(track, robot, cfg)
    if ttc is not None and relevant and not parked_unknown:
        if ttc <= cfg.ttc_stop:
            zone = STOP
        elif ttc <= cfg.ttc_caution and zone_rank(zone) < zone_rank(CAUTION):
            zone = CAUTION
    return zone, ttc


def evaluate(tracks: Iterable[T.Track], robot: RobotMotion, cfg: SafetyConfig, current: str = CLEAR) -> SafetyDecision:
    zone, nearest, nearest_dist, soonest = CLEAR, None, float("inf"), None
    for track in tracks:
        track_zone, ttc = _track_zone(track, robot, cfg, current)
        if zone_rank(track_zone) > zone_rank(zone):
            zone = track_zone
        dist = math.hypot(track.x - robot.x, track.y - robot.y)
        if dist < nearest_dist:
            nearest, nearest_dist = track, dist
        if ttc is not None and (soonest is None or ttc < soonest):
            soonest = ttc
    if nearest is None:
        return SafetyDecision()
    return SafetyDecision(zone, cfg.speed_scales[zone], cfg.angular_scales[zone], nearest.track_id,
                          nearest.obstacle_type, nearest_dist, -1.0 if soonest is None else soonest)


class ZoneFilter:
    """Escalates at once; relaxes only after the lower zone was seen for ``hold`` seconds, so speed does not flicker."""

    def __init__(self, hold: float = 1.0) -> None:
        self.hold = hold
        self.zone = CLEAR
        self._lower_since: Optional[float] = None

    def update(self, raw_zone: str, now: float) -> str:
        if zone_rank(raw_zone) >= zone_rank(self.zone):
            self.zone = raw_zone
            self._lower_since = None
            return self.zone
        if self._lower_since is None:
            self._lower_since = now
        if now - self._lower_since >= self.hold:
            self.zone = raw_zone
            self._lower_since = None
        return self.zone


def _distance_to_path(point: Tuple[float, float], path: Sequence[Tuple[float, float]]) -> float:
    return min(math.dist(point, p) for p in path)


def path_blocked(tracks: Iterable[T.Track], robot: RobotMotion, path: Sequence[Tuple[float, float]],
                 cfg: SafetyConfig) -> Optional[int]:
    """Track id of the first object standing on the next metres of the path, or predicted to step onto them."""
    ahead: List[Tuple[float, float]] = []
    travelled, previous = 0.0, (robot.x, robot.y)
    for point in path:
        travelled += math.dist(previous, point)
        previous = point
        if travelled > cfg.path_lookahead:
            break
        ahead.append(point)
    if not ahead:
        return None
    for track in tracks:
        samples = (0.0, cfg.path_prediction / 2.0, cfg.path_prediction)
        if any(_distance_to_path(track.predict(h), ahead) <= cfg.path_half_width for h in samples):
            return track.track_id
    return None


class ReplanMonitor:
    """A temporary obstacle is waited for; only a block that persists asks for a new route."""

    def __init__(self, wait_before_replan: float = 6.0, cooldown: float = 10.0) -> None:
        self.wait_before_replan = wait_before_replan
        self.cooldown = cooldown
        self._blocked_since: Optional[float] = None
        self._last_replan = -math.inf

    def update(self, blocked: bool, now: float) -> bool:
        if not blocked:
            self._blocked_since = None
            return False
        if self._blocked_since is None:
            self._blocked_since = now
        waited = now - self._blocked_since >= self.wait_before_replan
        if waited and now - self._last_replan >= self.cooldown:
            self._last_replan = now
            return True
        return False


def at_intersection(x: float, y: float) -> bool:
    """Aisle mouths are the blind junctions of the warehouse."""
    return any(math.hypot(x - ax, y - my) <= INTERSECTION_RADIUS
               for ax in L.AISLE_X.values() for my in (L.SHELF_Y0, L.SHELF_Y1))


def must_yield_at_intersection(tracks: Iterable[T.Track], robot: RobotMotion, cfg: SafetyConfig) -> bool:
    """People and forklifts have right of way at a junction when they are near it or heading for it."""
    if not at_intersection(robot.x, robot.y):
        return False
    for track in tracks:
        if track.obstacle_type not in (T.WORKER, T.FORKLIFT) or not _relevant(track, robot):
            continue
        dist = math.hypot(track.x - robot.x, track.y - robot.y)
        if dist > cfg.yield_distance:
            continue
        toward = ((robot.x - track.x) * track.vx + (robot.y - track.y) * track.vy) / max(dist, 1e-6)
        if toward > CLOSING_SPEED or dist <= _distances(track.obstacle_type, cfg).caution:
            return True
    return False


HOLD_NEAR_DYNAMIC = 3.5       # m: a worker / forklift this close may be what made Nav2 give up


def hold_for_obstacle(zone: str, path_blocked: bool, nearest_type: str, nearest_distance: float) -> bool:
    """Should the robot pause its navigation goal and wait, instead of letting Nav2 time out or fail?

    True while the safety supervisor makes the robot stop or crawl for an obstacle, while a tracked obstacle blocks
    the planned path, or while a worker / forklift is close enough to fill a single-lane corridor. Waiting for a
    person or a forklift to move on is normal AMR behaviour, not a navigation failure.
    """
    if zone in (STOP, CAUTION) or path_blocked:
        return True
    return (nearest_type in (T.WORKER, T.FORKLIFT) and math.isfinite(nearest_distance)
            and 0.0 <= nearest_distance < HOLD_NEAR_DYNAMIC)      # -1 = nothing tracked
