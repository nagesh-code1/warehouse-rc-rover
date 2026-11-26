"""Weighted, battery-aware allocation and the extra order fields."""
import pytest

from warehouse_common import battery as B
from warehouse_common import layout as L
from warehouse_common import orders as O
from warehouse_common import scheduler as S

FULL_WH = B.BatteryParams().capacity_wh


def robot(rid="robot1", xy=None, **kw):
    x, y = xy or L.bay_pose(rid)[:2]
    return S.RobotView(rid, x, y, battery_wh=kw.pop("battery_wh", FULL_WH), **kw)


def order(oid="o1", item="item_03", station="PK2", deadline=400.0, **kw):
    return S.OrderView(oid, item, station, 0.0, deadline, **kw)


def plan(orders, robots, congestion=None):
    return S.DeadlineAwareScheduler().plan(orders, robots, 0.0, congestion)


def test_robot_without_enough_energy_is_rejected():
    res = plan([order()], [robot("robot1", battery_wh=0.12 * FULL_WH)])
    assert res == []


def test_order_goes_to_the_robot_that_can_finish_it():
    near_but_empty = robot("robot1", L.station_drop_pose("PK2")[:2], battery_wh=0.12 * FULL_WH)
    far_but_full = robot("robot3")
    assert plan([order()], [near_but_empty, far_but_full])[0].robot_id == "robot3"


def test_energy_is_committed_across_orders_of_one_planning_round():
    need = B.required_energy_wh(B.BatteryParams(), 20.0)
    res = plan([order("a"), order("b", "item_05")], [robot(battery_wh=need * 1.05, max_queue=2)])
    assert len(res) == 1


@pytest.mark.parametrize("flag", [{"charging": True}, {"needs_charge": True}])
def test_charging_robots_get_no_work(flag):
    assert plan([order()], [robot(**flag)]) == []


def test_robot_with_more_charge_wins_when_everything_else_is_equal():
    weak, strong = robot("robot1", (0.0, -5.25), battery_wh=0.45 * FULL_WH), robot("robot2", (0.0, -5.25))
    assert plan([order()], [weak, strong])[0].robot_id == "robot2"


def test_nearest_robot_is_not_always_chosen_when_it_is_busy():
    near_busy = robot("robot1", L.item_pick_pose("item_03")[:2], queue=["x"], busy_until=300.0)
    far_free = robot("robot3")
    assert plan([order()], [near_busy, far_free])[0].robot_id == "robot3"


def test_robot_near_moving_obstacles_is_avoided():
    calm, crowded = robot("robot1", (0.0, -5.25)), robot("robot2", (0.0, -5.25), obstacle_congestion=1.0)
    assert plan([order()], [crowded, calm])[0].robot_id == "robot1"


def test_congested_aisle_makes_the_order_more_expensive():
    base = plan([order()], [robot()])[0]
    busy = plan([order()], [robot()], {L.ITEMS["item_03"].aisle: 60.0})[0]
    assert busy.cost > base.cost and busy.est_finish > base.est_finish


def test_urgent_priority_is_planned_before_equal_slack():
    one_slot = [robot(max_queue=1)]
    res = plan([order("normal"), order("rush", "item_05", priority=2)], one_slot)
    assert [a.order_id for a in res] == ["rush"]


def test_robot_without_battery_data_is_still_planned():
    assert plan([order()], [S.RobotView("robot1", 0.0, -5.25)])[0].robot_id == "robot1"


def test_nearest_idle_baseline_still_works():
    res = S.NearestIdleScheduler().plan([order()], [robot()], 0.0)
    assert res[0].robot_id == "robot1"


def test_orders_carry_pickup_pose_priority_and_no_eta_yet():
    f = O.OrderFactory(seed=4)
    seen = set()
    for i in range(80):
        o = f.new_order(float(i))
        assert (o.pickup_x, o.pickup_y) == L.item_pick_pose(o.item_id)[:2]
        assert o.estimated_completion == 0.0
        seen.add(o.priority)
    assert seen == {O.PRIORITY_NORMAL, O.PRIORITY_HIGH, O.PRIORITY_URGENT}


def test_urgent_orders_get_tighter_deadlines():
    f = O.OrderFactory(seed=2, slack_min=200.0, slack_max=200.0)
    slack = {}
    for _ in range(60):
        o = f.new_order(0.0)
        slack[o.priority] = o.deadline
    assert slack[O.PRIORITY_URGENT] < slack[O.PRIORITY_HIGH] < slack[O.PRIORITY_NORMAL]
