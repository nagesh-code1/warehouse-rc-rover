"""The demo checklist and the stress-test verdicts must only ever pass on evidence."""
import stress_test as ST
from warehouse_bringup import demo_steps as D
from warehouse_common import layout as L


# ------------------------------------------------------------------------------ timeline
def test_timeline_is_ordered_and_uses_real_items_and_stations():
    times = [a.at for a in D.TIMELINE]
    assert times == sorted(times)
    for action in D.TIMELINE:
        if action.kind == D.ORDERS:
            items, station = action.payload
            assert all(i in L.ITEMS for i in items) and station in L.STATIONS


def test_first_wave_sends_the_robots_into_three_different_aisles():
    first = [a.payload[0][0] for a in D.TIMELINE if a.kind == D.ORDERS and a.at < 10.0]
    assert len({L.ITEMS[i].aisle for i in first}) == 3


def test_no_item_is_ordered_twice():
    items = [i for a in D.TIMELINE if a.kind == D.ORDERS for i in a.payload[0]]
    assert len(items) == len(set(items))


def test_actor_routes_stay_inside_the_warehouse():
    for a in D.TIMELINE:
        if a.kind == D.ACTOR:
            for key in ("from", "to", "at"):
                if key in a.payload[0]:
                    x, y = a.payload[0][key]
                    assert L.X_MIN < x < L.X_MAX and L.Y_MIN < y < L.Y_MAX


def test_scripted_worker_stays_out_of_the_charger_approach():
    for a in D.TIMELINE:
        if a.kind == D.ACTOR and "to" in a.payload[0]:
            for charger in L.CHARGERS.values():
                x, y = a.payload[0]["to"]
                assert abs(x - charger.approach[0]) + abs(y - charger.approach[1]) > 0.35


# ------------------------------------------------------------------------------ checklist
def test_checklist_starts_empty():
    c = D.DemoChecklist()
    assert c.observed == {} and not c.complete
    assert all(line.startswith("[ -- ]") for line in c.report_lines()[:-1])


def test_resume_does_not_count_without_a_prior_slowdown():
    c = D.DemoChecklist()
    c.on_event(1.0, "safety", "robot1", "robot1 resumed navigation")
    assert 7 not in c.observed


def test_failed_docking_is_not_a_docking():
    c = D.DemoChecklist()
    c.on_event(1.0, "battery", "robot2", "robot2 battery low")
    c.on_event(2.0, "charging", "robot2", "robot2 requested charger")
    c.on_event(3.0, "docking", "robot2", "docking success check failed")
    assert 12 not in c.observed


def _dock(c):
    c.on_event(1.0, "battery", "robot2", "robot2 battery low")
    c.on_event(2.0, "charging", "robot2", "robot2 requested charger")
    c.on_event(3.0, "docking", "robot2", "robot2 docking successful")


def test_battery_step_needs_a_real_rise_after_docking():
    c = D.DemoChecklist()
    _dock(c)
    c.on_status(4.0, "robot2", "CHARGING", "", 20.0, "")
    c.on_status(5.0, "robot2", "CHARGING", "", 20.5, "")
    assert 13 not in c.observed
    c.on_status(6.0, "robot2", "CHARGING", "", 21.5, "")
    assert 13 in c.observed


def test_robot_rejoins_the_fleet_only_after_charging():
    c = D.DemoChecklist()
    _dock(c)
    c.on_status(4.0, "robot2", "CHARGING", "ORD-1", 20.0, "")
    c.on_status(5.0, "robot2", "CHARGING", "ORD-1", 40.0, "")
    assert 14 not in c.observed
    c.on_status(6.0, "robot2", "NAVIGATING_TO_SHELF", "ORD-2", 60.0, "")
    assert 14 in c.observed


def test_sensor_verdicts_tick_the_worker_steps_in_order():
    c = D.DemoChecklist()
    c.on_status(1.0, "robot1", "NAVIGATING_TO_SHELF", "O", 90.0, "", "CLEAR", "", False)
    assert not {5, 6, 7} & set(c.observed)
    c.on_status(2.0, "robot1", "NAVIGATING_TO_SHELF", "O", 90.0, "", "CAUTION", "worker", False)
    assert {5, 6} <= set(c.observed) and 7 not in c.observed
    c.on_status(3.0, "robot1", "NAVIGATING_TO_SHELF", "O", 90.0, "", "CLEAR", "", False)
    assert 7 in c.observed


def test_unclassified_obstacle_is_not_reported_as_a_worker():
    c = D.DemoChecklist()
    c.on_status(1.0, "robot1", "NAVIGATING_TO_SHELF", "O", 90.0, "", "STOP", "unknown", False)
    assert 5 not in c.observed and 8 not in c.observed


def test_scoring_event_names_are_understood():
    c = D.DemoChecklist()
    c.on_event(1.0, "battery_low", "robot2", "robot2 at 29%")
    c.on_event(2.0, "charger_requested", "robot2", "CHARGE_1")
    c.on_event(3.0, "dock_failed", "robot2", "timeout")
    assert 12 not in c.observed
    c.on_event(4.0, "dock_succeeded", "robot2", "pos_cm=1.0 yaw_deg=2.0 time_s=10.0")
    assert {10, 11, 12} <= set(c.observed)


def test_different_tasks_need_three_distinct_orders():
    c = D.DemoChecklist()
    for r in ("robot1", "robot2", "robot3"):
        c.on_status(1.0, r, "ASSIGNED", "ORD-1", 90.0, "")
    assert 2 not in c.observed
    c.on_status(2.0, "robot2", "ASSIGNED", "ORD-2", 90.0, "")
    c.on_status(2.0, "robot3", "ASSIGNED", "ORD-3", 90.0, "")
    assert 2 in c.observed


# ------------------------------------------------------------------------------ stress-test verdicts
def _state(sim_time, completed=0, robots=(), events=(), **metrics):
    base = dict(completed=completed, collisions=0, near_misses=0, pickup_failures=0, delivery_failures=0,
                tasks_completed=[])
    return {"sim": {"sim_time": sim_time}, "robots": list(robots), "events": list(events),
            "metrics": {**base, **metrics}}


def _results(collector):
    return {c.name: c.result for c in ST.evaluate(collector)}


def test_no_data_never_passes():
    results = _results(ST.Collector())
    assert ST.PASS not in results.values()


def test_a_collision_with_a_worker_fails_the_human_target():
    c = ST.Collector()
    c.feed(_state(0.0, events=[{"seq": 1, "category": "collision", "detail": "robot1 collided with other 'worker_1'"}],
                  ))
    assert _results(c)["robot-human collisions"] == ST.FAIL


def test_pick_success_counts_successful_picks_against_failures():
    c = ST.Collector()
    c.feed(_state(0.0, robots=[{"id": "robot1", "state": "PICKING"}]))
    c.feed(_state(60.0, robots=[{"id": "robot1", "state": "NAVIGATING_TO_PACKING"}], pickup_failures=1))
    assert c.picks_ok == 1
    assert _results(c)["pick success"] == ST.FAIL


def test_small_battery_rise_is_not_a_recharge():
    c = ST.Collector()
    c.feed(_state(0.0, robots=[{"id": "robot1", "state": "CHARGING", "battery": 20.0}]))
    c.feed(_state(9.0, robots=[{"id": "robot1", "state": "IDLE", "battery": 22.0}]))
    assert c.recharges == 0


def test_orders_after_recharge_are_counted():
    c = ST.Collector()
    c.feed(_state(0.0, completed=3, robots=[{"id": "robot1", "state": "CHARGING", "battery": 20.0}]))
    c.feed(_state(60.0, completed=3, robots=[{"id": "robot1", "state": "IDLE", "battery": 80.0}]))
    c.feed(_state(120.0, completed=5, robots=[{"id": "robot1", "state": "IDLE", "battery": 79.0}]))
    assert c.recharges == 1
    assert _results(c)["orders continue after charging"] == ST.PASS


def test_one_robot_doing_all_the_work_fails_the_balance_target():
    c = ST.Collector()
    c.feed(_state(0.0, completed=9))
    c.metrics["tasks_completed"] = [9, 0, 0]
    assert _results(c)["workload shared"] == ST.FAIL


def test_missed_events_are_reported():
    c = ST.Collector()
    c.feed(_state(0.0, events=[{"seq": 1, "category": "sim"}, {"seq": 200, "category": "sim"}]))
    assert _results(c)["event feed complete"] == ST.FAIL
