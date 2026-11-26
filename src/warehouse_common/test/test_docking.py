"""LiDAR dock-target estimation and the closed-loop docking controller, driven by a ray-cast scan of a charger."""
import math
import random

import pytest

from warehouse_common import docking as D
from warehouse_common import layout as L

ANGLE_MIN, SAMPLES = -1.5359, 177
ANGLE_INC = 2.0 * 1.5359 / (SAMPLES - 1)
LIDAR_X = 0.25
FACE_DEPTH = 0.25


def block_segments(width):
    """Charger block on a wall: its front face lies on y=0 and it looks towards +y."""
    hw = width / 2.0
    return [((-hw, 0.0), (hw, 0.0)), ((-hw, 0.0), (-hw, -FACE_DEPTH)), ((hw, 0.0), (hw, -FACE_DEPTH)),
            ((-6.0, -FACE_DEPTH), (6.0, -FACE_DEPTH))]


def ray_hit(ox, oy, dx, dy, seg):
    (ax, ay), (bx, by) = seg
    ex, ey = bx - ax, by - ay
    denom = dx * ey - dy * ex
    if abs(denom) < 1e-12:
        return None
    t = ((ax - ox) * ey - (ay - oy) * ex) / denom
    u = ((ax - ox) * dy - (ay - oy) * dx) / denom
    return t if t > 0.0 and 0.0 <= u <= 1.0 else None


def scan_from(x, y, yaw, width, rng=None, noise=0.0):
    ox, oy = x + LIDAR_X * math.cos(yaw), y + LIDAR_X * math.sin(yaw)
    ranges = []
    for i in range(SAMPLES):
        a = yaw + ANGLE_MIN + i * ANGLE_INC
        hits = [h for h in (ray_hit(ox, oy, math.cos(a), math.sin(a), s) for s in block_segments(width)) if h]
        r = min(hits) if hits else float("inf")
        if rng is not None and math.isfinite(r):
            r = round((r + rng.gauss(0.0, noise)) / 0.01) * 0.01           # sensor noise + 1 cm resolution
        ranges.append(r if 0.12 <= r <= 6.0 else float("inf"))
    return D.ScanView(tuple(ranges), ANGLE_MIN, ANGLE_INC, 0.12, 6.0)


def estimate(x, y, yaw, width, rng=None, noise=0.0):
    return D.estimate_dock_target(scan_from(x, y, yaw, width, rng, noise), width)


def run_dock(x, y, yaw, cfg, seed=1, hide_after=None, dt=0.1, limit=120.0):
    rng = random.Random(seed)
    state, now = D.start(0.0), 0.0
    while state.phase not in (D.DOCKED, D.FAILED) and now < limit:
        target = estimate(x, y, yaw, cfg.width, rng, 0.004)
        if hide_after is not None and now >= hide_after:
            target = None
        state, cmd = D.step(cfg, state, target, now)
        assert abs(cmd.linear) <= cfg.approach_speed + 1e-9 and abs(cmd.angular) <= cfg.max_angular + 1e-9
        yaw += cmd.angular * dt
        x += cmd.linear * math.cos(yaw) * dt
        y += cmd.linear * math.sin(yaw) * dt
        now += dt
    return state, (x, y, yaw), now


FACING = -math.pi / 2.0                     # looking at the face from +y


# ------------------------------------------------------------------------------ estimator
def test_finds_the_face_centre_straight_ahead():
    t = estimate(0.0, 1.0, FACING, L.CHARGER_WIDTH)
    assert t.x == pytest.approx(1.0, abs=0.01) and t.y == pytest.approx(0.0, abs=0.01)
    assert t.yaw_error == pytest.approx(0.0, abs=0.01)
    assert t.width == pytest.approx(L.CHARGER_WIDTH, abs=0.04)


@pytest.mark.parametrize("x,y,yaw_off", [(0.15, 0.9, 0.1), (-0.2, 1.1, -0.2), (0.05, 0.6, 0.25)])
def test_estimates_lateral_offset_and_heading(x, y, yaw_off):
    t = estimate(x, y, FACING + yaw_off, L.CHARGER_WIDTH)
    err = D.dock_error(t, L.CHARGER_STANDOFF)
    assert err.distance == pytest.approx(y - L.CHARGER_STANDOFF, abs=0.015)
    assert err.lateral == pytest.approx(x, abs=0.015)                 # looking towards -y, +x is on the robot's left...
    assert err.yaw == pytest.approx(-yaw_off, abs=0.015)


def test_ignores_a_face_of_the_wrong_width():
    assert estimate(0.0, 1.0, FACING, L.CHARGER_WIDTH) is not None
    assert D.estimate_dock_target(scan_from(0.0, 1.0, FACING, L.CHARGER_WIDTH), L.TABLE_WIDTH) is None


def test_returns_none_when_nothing_is_visible():
    empty = D.ScanView(tuple([float("inf")] * SAMPLES), ANGLE_MIN, ANGLE_INC, 0.12, 6.0)
    assert D.estimate_dock_target(empty, L.CHARGER_WIDTH) is None


def test_works_for_a_packing_table_front():
    t = estimate(0.03, L.STAND_OFF + 0.08, FACING, L.TABLE_WIDTH)
    assert t is not None and t.width == pytest.approx(L.TABLE_WIDTH, abs=0.06)


# ------------------------------------------------------------------------------ controller
def charger_cfg(**kw):
    return D.DockConfig(width=L.CHARGER_WIDTH, standoff=L.CHARGER_STANDOFF, **kw)


@pytest.mark.parametrize("x,y,yaw_off,seed", [(0.0, 0.95, 0.0, 1), (0.12, 0.95, 0.15, 2), (-0.15, 1.0, -0.2, 3),
                                              (0.08, 0.85, -0.25, 4), (-0.05, 1.05, 0.3, 5)])
def test_docks_within_two_centimetres_and_two_degrees(x, y, yaw_off, seed):
    state, (fx, fy, fyaw), _ = run_dock(x, y, FACING + yaw_off, charger_cfg(), seed)
    assert state.phase == D.DOCKED, state.failure
    assert math.hypot(fx, fy - L.CHARGER_STANDOFF) <= 0.02
    assert abs(L.wrap_angle(fyaw - FACING)) <= math.radians(2.0)
    assert state.result.position_error <= 0.02 and state.result.yaw_error <= math.radians(2.0)
    assert state.result.duration > 0.0


def test_commands_zero_velocity_once_docked():
    cfg = charger_cfg()
    state, pose, now = run_dock(0.05, 0.95, FACING, cfg)
    _, cmd = D.step(cfg, state, estimate(*pose, cfg.width), now)
    assert (cmd.linear, cmd.angular) == (0.0, 0.0)


def test_times_out_instead_of_trying_forever():
    state, _, now = run_dock(0.0, 0.95, FACING, charger_cfg(timeout=2.0))
    assert state.phase == D.FAILED and state.failure == "timeout" and now <= 2.5


def test_fails_when_the_target_disappears():
    state, _, _ = run_dock(0.0, 0.95, FACING, charger_cfg(), hide_after=1.0)
    assert state.phase == D.FAILED and state.failure == "target lost"


def test_failed_verification_backs_out_and_retries():
    cfg = charger_cfg()
    off = D.DockTarget(cfg.standoff + 0.0, 0.08, 1.0, 0.0, cfg.width, 0.0)      # 8 cm to the side at the dock line
    state = D.DockState(D.VERIFY, 0.0, 0, 0.0)
    for i in range(cfg.verify_samples):
        state, _ = D.step(cfg, state, off, 0.1 * i)
    assert state.phase == D.BACKOUT and state.attempts == 1
    _, cmd = D.step(cfg, state, off, 1.0)
    assert cmd.linear < 0.0


def test_gives_up_after_the_allowed_retries():
    cfg = charger_cfg(max_retries=0)
    off = D.DockTarget(cfg.standoff, 0.08, 1.0, 0.0, cfg.width, 0.0)
    state = D.DockState(D.VERIFY, 0.0, 0, 0.0)
    for i in range(cfg.verify_samples):
        state, _ = D.step(cfg, state, off, 0.1 * i)
    assert state.phase == D.FAILED and state.failure == "out of tolerance"
