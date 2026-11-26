"""LiDAR docking: find a flat target of known width and drive onto its centre line (pure python, no ROS).

``estimate_dock_target`` turns one scan into the centre and orientation of the target face in base_link.
``step`` is the controller: ALIGN -> APPROACH -> FINE -> VERIFY -> DOCKED, or BACKOUT and retry, or FAILED.
Every value used for the decision comes from the scan, so a dock can only succeed if the sensor confirms it.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import List, Optional, Sequence, Tuple

ALIGN, APPROACH, FINE, VERIFY, BACKOUT, DOCKED, FAILED = ("ALIGN", "APPROACH", "FINE", "VERIFY", "BACKOUT", "DOCKED",
                                                          "FAILED")
LIDAR_X = 0.25                  # nose LiDAR in front of base_link
GAP_SPLIT = 0.10                # neighbouring returns further apart than this belong to different objects
CORNER_SPLIT = 0.025            # a point this far off the chord is a corner
MIN_POINTS = 6
MAX_RMS = 0.02
WIDTH_TOLERANCE = 0.08
MAX_TARGET_RANGE = 2.5
MAX_TARGET_BEARING = 1.0        # rad; docking starts roughly facing the target
SQUARE_UP_SHARE = 0.5           # squares up to this share of the yaw tolerance, leaving margin for sensor noise
MIN_SQUARE_UP_RATE = 0.04       # rad/s
VERIFY_MARGIN = 0.8             # the measured error must beat the tolerance by this factor: the scan itself is noisy

Point = Tuple[float, float]


@dataclass(frozen=True)
class ScanView:
    ranges: Tuple[float, ...]
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float


@dataclass(frozen=True)
class DockTarget:
    x: float                    # centre of the face in base_link
    y: float
    nx: float                   # unit normal of the face, pointing at the robot
    ny: float
    width: float
    rms: float

    @property
    def yaw_error(self) -> float:
        """Rotation (rad, counter-clockwise) that points the robot straight at the face."""
        return math.atan2(-self.ny, -self.nx)


@dataclass(frozen=True)
class DockError:
    distance: float             # > 0: still too far from the dock pose
    lateral: float              # > 0: robot is left of the centre line
    yaw: float


def dock_error(target: DockTarget, standoff: float) -> DockError:
    distance = -(target.x * target.nx + target.y * target.ny) - standoff
    lateral = -(target.x * target.ny - target.y * target.nx)
    return DockError(distance, lateral, target.yaw_error)


# ------------------------------------------------------------------------------ estimator
def _scan_points(scan: ScanView) -> List[List[Point]]:
    """Valid returns in base_link, split wherever the scan jumps."""
    runs: List[List[Point]] = []
    run: List[Point] = []
    for i, r in enumerate(scan.ranges):
        if not (math.isfinite(r) and scan.range_min <= r <= min(scan.range_max, MAX_TARGET_RANGE)):
            run = []
            continue
        a = scan.angle_min + i * scan.angle_increment
        p = (LIDAR_X + r * math.cos(a), r * math.sin(a))
        if run and math.dist(run[-1], p) > GAP_SPLIT:
            run = []
        if not run:
            runs.append(run)
        run.append(p)
    return runs


def _split_corners(points: Sequence[Point]) -> List[Sequence[Point]]:
    if len(points) < MIN_POINTS:
        return []
    (ax, ay), (bx, by) = points[0], points[-1]
    length = math.hypot(bx - ax, by - ay) or 1e-9
    devs = [abs((bx - ax) * (ay - py) - (ax - px) * (by - ay)) / length for px, py in points]
    worst = max(range(len(devs)), key=devs.__getitem__)
    if devs[worst] <= CORNER_SPLIT:
        return [points]
    return _split_corners(points[:worst]) + _split_corners(points[worst + 1:])


def _fit_face(points: Sequence[Point]) -> Optional[DockTarget]:
    """Total least squares line through the points."""
    n = len(points)
    mx, my = sum(p[0] for p in points) / n, sum(p[1] for p in points) / n
    sxx = sum((p[0] - mx) ** 2 for p in points)
    syy = sum((p[1] - my) ** 2 for p in points)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in points)
    theta = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    dx, dy = math.cos(theta), math.sin(theta)
    nx, ny = -dy, dx
    if mx * nx + my * ny > 0.0:                     # the normal must look back at the robot
        nx, ny = -nx, -ny
    along = [(p[0] - mx) * dx + (p[1] - my) * dy for p in points]
    off = [(p[0] - mx) * nx + (p[1] - my) * ny for p in points]
    rms = math.sqrt(sum(v * v for v in off) / n)
    if rms > MAX_RMS:
        return None
    mid = (min(along) + max(along)) / 2.0
    return DockTarget(mx + mid * dx, my + mid * dy, nx, ny, max(along) - min(along), rms)


def estimate_dock_target(scan: ScanView, width: float, width_tolerance: float = WIDTH_TOLERANCE
                         ) -> Optional[DockTarget]:
    """The nearest flat face of this width ahead of the robot, or None when no such face is visible.
    Nearest, not best width: a stretch of the wall beside the target can happen to have the same width."""
    faces = [_fit_face(seg) for run in _scan_points(scan) for seg in _split_corners(run)]
    matching = [f for f in faces if f is not None and abs(f.width - width) <= width_tolerance
                and abs(math.atan2(f.y, f.x)) <= MAX_TARGET_BEARING]
    return min(matching, key=lambda f: math.hypot(f.x, f.y), default=None)


# ------------------------------------------------------------------------------ controller
@dataclass(frozen=True)
class DockConfig:
    width: float
    standoff: float             # base_link -> face at the dock pose
    approach_distance: float = 0.55
    fine_distance: float = 0.12
    approach_speed: float = 0.10
    fine_speed: float = 0.03
    backout_speed: float = 0.06
    max_angular: float = 0.5
    fine_angular: float = 0.2
    heading_gain: float = 2.5
    lateral_gain: float = 8.0
    align_tolerance: float = 0.05
    position_tolerance: float = 0.02
    yaw_tolerance: float = math.radians(2.0)
    max_entry_lateral: float = 0.03
    stop_margin: float = 0.005
    verify_samples: int = 5
    timeout: float = 60.0
    lost_timeout: float = 3.0
    max_retries: int = 2


@dataclass(frozen=True)
class DockResult:
    position_error: float
    yaw_error: float
    duration: float
    attempts: int


@dataclass(frozen=True)
class DockState:
    phase: str
    t_start: float
    attempts: int
    last_seen: float
    samples: Tuple[DockError, ...] = ()
    failure: str = ""
    result: Optional[DockResult] = None


@dataclass(frozen=True)
class DockCommand:
    linear: float = 0.0
    angular: float = 0.0


STOP = DockCommand()


def start(now: float) -> DockState:
    return DockState(ALIGN, now, 0, now)


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def _heading_error(cfg: DockConfig, err: DockError) -> float:
    """Heading error towards a line that converges on the centre line."""
    return err.yaw - math.atan(cfg.lateral_gain * err.lateral)


def _fail(state: DockState, why: str) -> Tuple[DockState, DockCommand]:
    return replace(state, phase=FAILED, failure=why), STOP


def _retry(cfg: DockConfig, state: DockState, why: str) -> Tuple[DockState, DockCommand]:
    if state.attempts >= cfg.max_retries:
        return _fail(state, why)
    return replace(state, phase=BACKOUT, attempts=state.attempts + 1, samples=()), STOP


def _verify(cfg: DockConfig, state: DockState, err: DockError, now: float) -> Tuple[DockState, DockCommand]:
    samples = state.samples + (err,)
    if len(samples) < cfg.verify_samples:
        return replace(state, samples=samples), STOP
    n = len(samples)
    distance, lateral = sum(s.distance for s in samples) / n, sum(s.lateral for s in samples) / n
    yaw = sum(s.yaw for s in samples) / n
    position = math.hypot(distance, lateral)
    if position > cfg.position_tolerance * VERIFY_MARGIN or abs(yaw) > cfg.yaw_tolerance * VERIFY_MARGIN:
        return _retry(cfg, replace(state, samples=()), "out of tolerance")
    result = DockResult(position, abs(yaw), now - state.t_start, state.attempts + 1)
    return replace(state, phase=DOCKED, samples=samples, result=result), STOP


def _drive(cfg: DockConfig, state: DockState, err: DockError) -> Tuple[DockState, DockCommand]:
    heading = _heading_error(cfg, err)
    if state.phase == ALIGN:
        if abs(heading) <= cfg.align_tolerance:
            return replace(state, phase=APPROACH), STOP
        return state, DockCommand(0.0, _clamp(cfg.heading_gain * heading, cfg.max_angular))
    if state.phase == APPROACH:
        if err.distance <= cfg.fine_distance:
            if abs(err.lateral) > cfg.max_entry_lateral:
                return _retry(cfg, state, "off the centre line")
            return replace(state, phase=FINE), STOP
        return state, DockCommand(cfg.approach_speed, _clamp(cfg.heading_gain * heading, cfg.max_angular))
    if err.distance <= cfg.stop_margin:                 # FINE: at the pose, square up on the spot before verifying
        if abs(err.yaw) > cfg.yaw_tolerance * SQUARE_UP_SHARE:
            turn = _clamp(cfg.heading_gain * err.yaw, cfg.fine_angular)
            return state, DockCommand(0.0, math.copysign(max(abs(turn), MIN_SQUARE_UP_RATE), err.yaw))
        return replace(state, phase=VERIFY, samples=()), STOP
    return state, DockCommand(cfg.fine_speed, _clamp(cfg.heading_gain * heading, cfg.fine_angular))


def step(cfg: DockConfig, state: DockState, target: Optional[DockTarget], now: float
         ) -> Tuple[DockState, DockCommand]:
    """One control cycle: returns the next state and the velocity to command."""
    if state.phase in (DOCKED, FAILED):
        return state, STOP
    if now - state.t_start > cfg.timeout:
        return _fail(state, "timeout")
    if target is None:
        if now - state.last_seen > cfg.lost_timeout:
            return _fail(state, "target lost")
        speed = -cfg.backout_speed if state.phase == BACKOUT else 0.0
        return state, DockCommand(speed, 0.0)
    state = replace(state, last_seen=now)
    err = dock_error(target, cfg.standoff)
    if state.phase == VERIFY:
        return _verify(cfg, state, err, now)
    if state.phase == BACKOUT:
        if err.distance >= cfg.approach_distance * 0.8:
            return replace(state, phase=ALIGN), STOP
        return state, DockCommand(-cfg.backout_speed, 0.0)
    return _drive(cfg, state, err)
