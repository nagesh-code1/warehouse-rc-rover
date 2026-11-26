"""Fine alignment controller for the skid-steer rover (warehouse_common.align)."""
import math

import pytest

from warehouse_common import align as A

TARGET = (2.0, 1.0, math.pi / 2)        # facing +y, like a pick pose in an aisle


def simulate(pose, target=TARGET, steps=600, dt=0.1, turn_deadband=0.0, turn_scale=1.0):
    """Unicycle with an optional skid-steer flavour: turns slower than this deadband do nothing, the rest are scaled."""
    x, y, yaw = pose
    for _ in range(steps):
        c = A.command((x, y, yaw), target)
        if c.done:
            return (x, y, yaw), True
        w = 0.0 if abs(c.w) < turn_deadband else c.w * turn_scale
        x += c.v * math.cos(yaw) * dt
        y += c.v * math.sin(yaw) * dt
        yaw = A.wrap(yaw + w * dt)
    return (x, y, yaw), False


def test_errors_are_expressed_in_the_target_frame():
    depth, lateral, yerr = A.errors((2.0, 0.9, math.pi / 2), TARGET)
    assert depth == pytest.approx(0.1) and lateral == pytest.approx(0.0, abs=1e-9) and yerr == pytest.approx(0.0)
    depth, lateral, _ = A.errors((2.03, 1.0, math.pi / 2), TARGET)
    assert depth == pytest.approx(0.0, abs=1e-9) and lateral == pytest.approx(0.03)


def test_small_sideways_offset_is_left_to_the_arm_instead_of_turning_round():
    # the old controller turned ~90 deg to face a point 2 cm to the side; this one does not
    c = A.command((2.02, 1.0, math.pi / 2), TARGET)
    assert c.done


@pytest.mark.parametrize("start", [
    (2.02, 0.93, math.pi / 2 + 0.4),     # short, skewed
    (2.0, 1.08, math.pi / 2 - 0.3),      # overshot, must back up
    (1.96, 0.95, math.pi / 2 + 1.2),     # badly turned (seen live: 0.8 .. 2.8 rad)
    (2.0, 1.0, -math.pi / 2),            # facing the wrong way entirely
])
def test_converges_even_on_a_base_that_cannot_do_slow_turns(start):
    final, ok = simulate(start, turn_deadband=0.2, turn_scale=0.6)   # skid-steer: stalls below 0.2 rad/s
    assert ok
    depth, lateral, yerr = A.errors(final, TARGET)
    assert abs(depth) <= A.AlignConfig().depth_tol and abs(lateral) <= A.AlignConfig().lateral_tol
    assert abs(yerr) <= A.AlignConfig().yaw_tol


def test_large_sideways_offset_is_corrected_by_driving_there():
    final, ok = simulate((2.15, 1.0, math.pi / 2), turn_deadband=0.2, turn_scale=0.6)
    assert ok
    assert abs(A.errors(final, TARGET)[1]) <= A.AlignConfig().lateral_tol


def test_every_turn_command_is_fast_enough_for_skid_steer():
    for yerr in (0.04, 0.1, 0.5, 2.0):
        c = A.command((2.0, 1.0, math.pi / 2 - yerr), TARGET)
        assert abs(c.w) >= A.AlignConfig().min_turn
