"""Dynamic obstacle perception from the robot's own LiDAR (pure python, no ROS, no simulator ground truth).

    scan -> map-frame points -> remove the known static map -> cluster -> classify by width -> track

Classes come from the width the LiDAR measures at its mounting height (14 cm): a worker's legs are narrow, a
forklift is wide, and anything in between (for example another robot) stays ``unknown``.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

Point = Tuple[float, float]

WORKER, FORKLIFT, UNKNOWN = "worker", "forklift", "unknown"

MAX_SCAN_RANGE = 5.0          # m, returns further away do not influence the robot yet
STATIC_MARGIN = 0.20          # m, covers localisation error around mapped objects
GRID_RESOLUTION = 0.05
CLUSTER_GAP = 0.25            # m, points closer than this belong to one object
MIN_CLUSTER_POINTS = 2
MIN_OBJECT_WIDTH = 0.06       # m, narrower clusters are sensor noise
SELF_RADIUS = 0.36            # m, returns inside the robot's own body are ignored
WORKER_MAX_WIDTH = 0.38       # m, wider than a person's legs seen from any side, narrower than a robot chassis
FORKLIFT_MIN_WIDTH = 0.85     # m, wider than a robot seen diagonally
GATE = 0.80                   # m, largest jump between a prediction and its detection
ALPHA, BETA = 0.5, 0.2        # alpha-beta filter gains
MAX_SPEED = 2.5               # m/s, physical limit for velocity estimates
CONFIRM_HITS = 3
MAX_COAST = 1.5               # s, a track without detections is dropped after this time
HEADING_MIN_SPEED = 0.05      # m/s, below this the heading estimate is noise
CONFIDENCE_STEP = 0.2


def scan_to_points(ranges: Sequence[float], angle_min: float, angle_increment: float, range_min: float,
                   range_max: float, sensor_pose: Tuple[float, float, float],
                   max_range: float = MAX_SCAN_RANGE, step: int = 1) -> List[Point]:
    """Valid returns in the map frame, in scan order."""
    sx, sy, syaw = sensor_pose
    limit = min(range_max, max_range)
    points: List[Point] = []
    for i in range(0, len(ranges), max(1, step)):
        r = ranges[i]
        if not math.isfinite(r) or r < range_min or r > limit:
            continue
        angle = syaw + angle_min + i * angle_increment
        points.append((sx + r * math.cos(angle), sy + r * math.sin(angle)))
    return points


class StaticMap:
    """Occupancy lookup of the known warehouse: walls, shelves, tables, chargers and fixed obstacles."""

    def __init__(self, rects: Iterable[Tuple[float, float, float, float]], margin: float = STATIC_MARGIN,
                 resolution: float = GRID_RESOLUTION) -> None:
        rect_list = list(rects)
        self.resolution = resolution
        self.x0 = min(r[0] for r in rect_list) - margin
        self.y0 = min(r[1] for r in rect_list) - margin
        x1 = max(r[2] for r in rect_list) + margin
        y1 = max(r[3] for r in rect_list) + margin
        self.width = int(math.ceil((x1 - self.x0) / resolution)) + 1
        self.height = int(math.ceil((y1 - self.y0) / resolution)) + 1
        self.cells = bytearray(self.width * self.height)
        for (rx0, ry0, rx1, ry1) in rect_list:
            i0, j0 = self._index(rx0 - margin, ry0 - margin)
            i1, j1 = self._index(rx1 + margin, ry1 + margin)
            for j in range(max(0, j0), min(self.height - 1, j1) + 1):
                start = j * self.width + max(0, i0)
                count = min(self.width - 1, i1) - max(0, i0) + 1
                if count > 0:
                    self.cells[start:start + count] = b"\x01" * count

    def _index(self, x: float, y: float) -> Tuple[int, int]:
        return int((x - self.x0) / self.resolution), int((y - self.y0) / self.resolution)

    def is_static(self, x: float, y: float) -> bool:
        i, j = self._index(x, y)
        if x < self.x0 or y < self.y0 or i >= self.width or j >= self.height:
            return True                                 # outside the building: reflections, never an obstacle
        return bool(self.cells[j * self.width + i])


@dataclass(frozen=True)
class Cluster:
    x: float
    y: float
    width: float
    points: int


def _make_cluster(points: List[Point]) -> Cluster:
    cx = sum(p[0] for p in points) / len(points)
    cy = sum(p[1] for p in points) / len(points)
    width = max(math.dist(a, b) for i, a in enumerate(points) for b in points[i + 1:])
    return Cluster(cx, cy, width, len(points))


def cluster_points(points: Sequence[Point], gap: float = CLUSTER_GAP) -> List[Cluster]:
    """Single-link clustering.  The point count per scan is small, so the quadratic search stays cheap."""
    labels = [-1] * len(points)
    groups: List[List[Point]] = []
    for seed in range(len(points)):
        if labels[seed] >= 0:
            continue
        group_id = len(groups)
        labels[seed] = group_id
        members, frontier = [points[seed]], [seed]
        while frontier:
            current = points[frontier.pop()]
            for k in range(len(points)):
                if labels[k] < 0 and math.dist(current, points[k]) <= gap:
                    labels[k] = group_id
                    members.append(points[k])
                    frontier.append(k)
        groups.append(members)
    clusters = [_make_cluster(g) for g in groups if len(g) >= MIN_CLUSTER_POINTS]
    return [c for c in clusters if c.width >= MIN_OBJECT_WIDTH]


def classify_width(width: float) -> str:
    if width >= FORKLIFT_MIN_WIDTH:
        return FORKLIFT
    if width <= WORKER_MAX_WIDTH:
        return WORKER
    return UNKNOWN


def detect(points: Sequence[Point], static_map: StaticMap, robot_xy: Point) -> List[Cluster]:
    """Clusters of everything that is not on the map and not the robot itself."""
    free = [p for p in points if math.dist(p, robot_xy) > SELF_RADIUS and not static_map.is_static(*p)]
    return cluster_points(free)


@dataclass
class Track:
    track_id: int
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    heading: float = 0.0
    width: float = 0.0
    obstacle_type: str = UNKNOWN
    confidence: float = CONFIDENCE_STEP
    hits: int = 1
    t_seen: float = 0.0
    t_update: float = 0.0
    age_since_seen: float = 0.0

    @property
    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)

    def predict(self, horizon: float) -> Point:
        return (self.x + self.vx * horizon, self.y + self.vy * horizon)


def _clamp_speed(vx: float, vy: float) -> Tuple[float, float]:
    speed = math.hypot(vx, vy)
    if speed <= MAX_SPEED:
        return vx, vy
    return vx * MAX_SPEED / speed, vy * MAX_SPEED / speed


class MultiTargetTracker:
    """Greedy nearest-neighbour association with one alpha-beta (constant velocity) filter per target."""

    def __init__(self) -> None:
        self.tracks: Dict[int, Track] = {}
        self._next_id = 1

    def _predict_all(self, now: float) -> None:
        for tr in self.tracks.values():
            dt = max(0.0, now - tr.t_update)
            tr.x, tr.y = tr.predict(dt)
            tr.t_update = now
            tr.age_since_seen = now - tr.t_seen

    def _associate(self, clusters: Sequence[Cluster]) -> List[Tuple[Track, Cluster]]:
        candidates = sorted(((math.hypot(tr.x - c.x, tr.y - c.y), tid, k) for tid, tr in self.tracks.items()
                             for k, c in enumerate(clusters)), key=lambda item: item[0])
        used_tracks, used_clusters, pairs = set(), set(), []
        for dist, tid, k in candidates:
            if dist > GATE or tid in used_tracks or k in used_clusters:
                continue
            used_tracks.add(tid)
            used_clusters.add(k)
            pairs.append((self.tracks[tid], clusters[k]))
        self._unmatched = [c for k, c in enumerate(clusters) if k not in used_clusters]
        return pairs

    @staticmethod
    def _correct(tr: Track, c: Cluster, dt: float, now: float) -> None:
        ex, ey = c.x - tr.x, c.y - tr.y
        tr.x += ALPHA * ex
        tr.y += ALPHA * ey
        if dt > 1e-3:
            tr.vx, tr.vy = _clamp_speed(tr.vx + BETA * ex / dt, tr.vy + BETA * ey / dt)
        if tr.speed > HEADING_MIN_SPEED:
            tr.heading = math.atan2(tr.vy, tr.vx)
        tr.width = max(tr.width * 0.9, c.width)
        measured = classify_width(c.width)
        if tr.obstacle_type != FORKLIFT and (measured == FORKLIFT or tr.hits < CONFIRM_HITS or measured == UNKNOWN):
            tr.obstacle_type = measured             # a forklift seen once stays a forklift when partly hidden
        tr.hits += 1
        tr.confidence = min(1.0, tr.confidence + CONFIDENCE_STEP)
        tr.t_seen = now
        tr.age_since_seen = 0.0

    def update(self, clusters: Sequence[Cluster], now: float) -> List[Track]:
        previous = {tid: tr.t_seen for tid, tr in self.tracks.items()}
        self._predict_all(now)
        pairs = self._associate(clusters)
        matched = set()
        for tr, c in pairs:
            self._correct(tr, c, now - previous[tr.track_id], now)
            matched.add(tr.track_id)
        for tid, tr in list(self.tracks.items()):
            if tid in matched:
                continue
            tr.confidence = max(0.0, tr.confidence - CONFIDENCE_STEP / 2.0)
            if tr.age_since_seen > MAX_COAST:
                del self.tracks[tid]
        for c in self._unmatched:
            self.tracks[self._next_id] = Track(self._next_id, c.x, c.y, width=c.width,
                                               obstacle_type=classify_width(c.width), t_seen=now, t_update=now)
            self._next_id += 1
        return self.confirmed()

    def confirmed(self) -> List[Track]:
        return [tr for tr in self.tracks.values() if tr.hits >= CONFIRM_HITS]

    def get(self, track_id: int) -> Optional[Track]:
        return self.tracks.get(track_id)
