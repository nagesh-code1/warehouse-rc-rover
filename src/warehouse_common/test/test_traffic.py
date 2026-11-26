"""Tests of the managed cross-aisle, the reservation rules behind it and the carry pose."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(__file__))

from fleet_sim import ROBOT_RADIUS, FleetSim  # noqa: E402
from warehouse_common import kinematics as K  # noqa: E402
from warehouse_common import layout as L  # noqa: E402
from warehouse_common import reservation as R  # noqa: E402
from warehouse_common import routes as RT  # noqa: E402


def make_rm(**kw):
    return R.ReservationManager(list(L.ZONES) + list(L.CROSS_CELLS) + list(L.STATIONS), transit=L.CROSS_CELLS, **kw)


# ------------------------------------------------------------------------------ geometry
def test_cells_cover_the_cross_aisle_without_gaps():
    cells = list(L.CROSS_CELLS.values())
    assert cells[0].x0 == L.X_MIN and cells[-1].x1 == L.X_MAX
    for a, b in zip(cells, cells[1:]):
        assert a.x1 == b.x0


@pytest.mark.parametrize("x", L.CROSS_COLUMNS)
def test_robot_on_a_column_needs_only_that_cell(x):
    assert len(RT.cells_for_span(x, x)) == 1


def test_bays_and_drop_poses_are_clear_of_the_corridor_lane():
    poses = [L.bay_pose(r) for r in L.ROBOT_IDS] + [L.station_drop_pose(s) for s in L.STATIONS]
    for _, y, _ in poses:
        assert RT.clear_of_corridor(y)
        assert abs(y - L.CORRIDOR_Y) > 2 * ROBOT_RADIUS


def test_lane_clears_the_crate_stacks():
    crates = [o for o in L.OBSTACLES if o.name.startswith("crate")]
    for c in crates:
        assert L.CORRIDOR_Y + ROBOT_RADIUS < c.y - c.sy / 2


def test_route_from_an_aisle_uses_the_aisle_centre_line():
    pick = L.item_pick_pose("item_01")
    drop = L.station_drop_pose("PK3")
    route = RT.waypoints(pick[:2], drop)
    aisle_x = L.AISLE_X[L.ITEMS["item_01"].aisle]
    assert route[0][:2] == (aisle_x, L.CORRIDOR_Y)
    assert route[1][:2] == (drop[0], L.CORRIDOR_Y)
    assert route[-1] == drop


def test_route_cells_span_every_column_between_the_ends():
    cells = RT.route_cells(L.bay_pose("robot1")[:2], L.station_drop_pose("PK3")[:2])
    assert cells == ["XS0", "XS1", "XS2", "XS3", "XS4", "XS5"]


# ------------------------------------------------------------------------------ reservation rules
def test_disjoint_routes_may_run_side_by_side_but_overlapping_ones_wait():
    rm = make_rm()
    assert rm.request("r1", ["XS0", "XS1"], 1, "a", 0)[0] == R.GRANTED
    assert rm.request("r2", ["XS3", "XS4"], 1, "b", 0)[0] == R.GRANTED
    assert rm.request("r3", ["XS1", "XS2"], 1, "c", 0)[0] == R.QUEUED
    assert rm.owner["XS2"] is None


def test_robot_in_a_pocket_may_queue_for_corridor_cells():
    rm = make_rm()
    rm.request("r1", ["XS1"], 1, "a", 0)
    rm.request("r2", ["A1-S"], 1, "b", 0)
    assert rm.request("r2", ["XS1", "XS2"], 1, "b", 1)[0] == R.QUEUED
    rm.release("r1", None, 2)
    assert set(rm.held_by("r2")) == {"A1-S", "XS1", "XS2"}


def test_robot_in_a_pocket_may_not_queue_for_another_pocket():
    rm = make_rm()
    rm.request("r1", ["A1-S"], 1, "a", 0)
    assert rm.request("r1", ["PK1", "XS1"], 1, "a", 1)[:1] == (R.DENIED,)


def test_robot_owning_corridor_cells_may_not_queue_for_more():
    rm = make_rm()
    rm.request("r1", ["XS1"], 1, "a", 0)
    assert rm.request("r1", ["XS2"], 1, "a", 1)[2] == "hold_and_wait"


def test_try_only_never_queues_and_grants_all_or_nothing():
    rm = make_rm()
    rm.request("r1", ["PK1"], 1, "a", 0)
    rm.request("r2", ["A1-S"], 1, "b", 0)
    assert rm.request("r2", ["PK1", "XS1"], 1, "b", 1, try_only=True) == (R.DENIED, 0, "busy")
    assert rm.queue == [] and rm.owner["XS1"] is None
    assert rm.request("r2", ["PK2", "XS1"], 1, "b", 2, try_only=True)[0] == R.GRANTED
    assert set(rm.held_by("r2")) == {"A1-S", "PK2", "XS1"}


def test_try_only_does_not_overtake_a_queued_robot():
    rm = make_rm()
    rm.request("r1", ["XS1"], 1, "a", 0)
    rm.request("r2", ["XS1", "XS2"], 1, "b", 0)
    assert rm.request("r3", ["XS2"], 1, "c", 1, try_only=True)[0] == R.DENIED


def test_evacuation_beats_the_robot_waiting_for_that_pocket():
    """r2 waits for the aisle r1 stands in and for the corridor r1 needs: without evacuation priority both wait forever."""
    rm = make_rm()
    rm.request("blocker", ["XS1"], 1, "x", 0)
    rm.request("r1", ["A1-S"], 500, "a", 0)
    assert rm.request("r2", ["A1-S", "XS1"], 1, "b", 1)[0] == R.QUEUED      # the more urgent order
    assert rm.request("r1", ["XS1"], 500, "a", 2)[0] == R.QUEUED
    rm.release("blocker", None, 3)
    assert rm.owner["XS1"] == "r1"
    rm.release("r1", None, 4)
    assert set(rm.held_by("r2")) == {"A1-S", "XS1"}


# ------------------------------------------------------------------------------ whole fleet protocol
@pytest.mark.parametrize("seed", [1, 2, 3, 4, 5])
def test_fleet_never_touches_and_never_deadlocks(seed):
    res = FleetSim(seed).run(minutes=30)
    assert res.violations == []
    assert res.min_separation >= 2 * ROBOT_RADIUS, f"robots came within {res.min_separation:.2f} m"
    assert res.max_stall < 150.0, f"a robot stood still for {res.max_stall:.0f} s"
    assert min(res.per_robot) > 0, res.per_robot


def test_nearest_free_station_reaches_one_order_per_minute_without_contact():
    results = [FleetSim(seed, flexible_station=True).run(minutes=30) for seed in range(1, 9)]
    assert sum(r.per_minute for r in results) / len(results) >= 1.0
    assert min(r.min_separation for r in results) >= 2 * ROBOT_RADIUS
    assert all(r.violations == [] for r in results)


def test_stations_are_offered_nearest_first():
    assert RT.stations_by_distance((-3.75, -5.25))[0] == "PK1"
    assert RT.stations_by_distance((3.75, -5.25))[0] == "PK3"


def test_direct_routes_deliver_more_than_bay_detours():
    direct = FleetSim(7).run(minutes=30)
    detour = FleetSim(7, bay_detours=True).run(minutes=30)
    assert direct.delivered > detour.delivered


# ------------------------------------------------------------------------------ basket and arm
def test_basket_poses_are_reachable_behind_the_turret():
    for point in (K.BASKET_POINT, K.BASKET_ABOVE_POINT):
        q = K.inverse(point, q1_hint=K.BASKET_YAW)
        assert q is not None
        assert abs(q[0] - math.pi) < 1e-6                     # turret turned round, not a folded-over reach
        assert max(abs(a - b) for a, b in zip(K.forward(q), point)) < 1e-6


def test_straight_descent_into_the_basket_stays_solvable():
    top, bottom = K.BASKET_CLEAR_POINT[2], K.BASKET_POINT[2] - 0.01        # incl. guarded-descent overtravel
    for i in range(21):
        z = bottom + (top - bottom) * i / 20
        assert K.inverse((K.BASKET_X, 0.0, z), q1_hint=K.BASKET_YAW) is not None


def test_every_position_a_loose_item_can_slide_to_is_reachable_for_the_regrasp():
    lo, hi = K.BASKET_ITEM_X_RANGE
    for i in range(11):
        x = lo + (hi - lo) * i / 10
        for gx in (x, x - 0.006):                              # incl. the 6 mm grasp bias
            for z in (K.BASKET_POINT[2], K.BASKET_ABOVE_POINT[2], K.BASKET_CLEAR_POINT[2]):
                assert K.inverse((gx, 0.0, z), q1_hint=K.BASKET_YAW) is not None, (gx, z)


def test_item_is_released_just_above_the_basket_floor_and_lifted_clear_of_the_walls():
    assert 0.0 < K.BASKET_POINT[2] - K.ITEM_HALF_HEIGHT - K.BASKET_FLOOR_Z <= 0.005
    assert K.BASKET_ABOVE_POINT[2] - K.ITEM_HALF_HEIGHT > K.BASKET_WALL_TOP_Z


def test_basket_is_inside_the_robot_radius():
    assert math.hypot(abs(K.BASKET_X) + 0.03, 0.03) < ROBOT_RADIUS


def test_turret_swing_keeps_the_hand_inside_the_robot_radius():
    for i in range(13):
        q1 = K.BASKET_YAW * i / 12
        for (x, y, z) in K.link_points(K.tuck(q1)):
            assert math.hypot(x, y) + 0.03 < ROBOT_RADIUS     # 3 cm = half an item / finger
            assert z > K.BASKET_WALL_TOP_Z


def test_ik_turret_branch_follows_the_hint():
    q_front = K.inverse((0.3, 0.0, 0.45))
    q_back = K.inverse((-0.13, 0.0, 0.30), q1_hint=K.BASKET_YAW)
    assert q_front is not None and abs(q_front[0]) < 1e-9
    assert q_back is not None and abs(q_back[0] - math.pi) < 1e-9


def test_sag_correction_raises_the_target_and_is_limited():
    assert K.sag_corrected((0.5, 0.0, 0.44), (0.4, 0.0, 0.44), (0.4, 0.0, 0.43))[2] == pytest.approx(0.45)
    assert K.sag_corrected((0.5, 0.0, 0.44), (0.4, 0.0, 0.44), (0.4, 0.0, 0.20))[2] == pytest.approx(0.47)
