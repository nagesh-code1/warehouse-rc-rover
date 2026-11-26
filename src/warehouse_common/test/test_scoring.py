"""Tests of the hackathon score aggregation: every value comes from recorded events and robot status."""
import math

import pytest

from warehouse_common import scoring as SC


def agg_with(*categories):
    agg = SC.ScoreAggregator()
    for c in categories:
        agg.add_event(c)
    return agg


# ------------------------------------------------------------------------------ nothing measured
def test_unmeasured_values_are_minus_one_not_zero():
    f = SC.ScoreAggregator().fields()
    for name in ("docking_position_error_cm", "docking_angle_error_deg", "docking_time_s", "charging_idle_time_s",
                 "energy_used_wh", "energy_recovered_wh", "min_human_distance", "min_forklift_distance",
                 "min_robot_distance", "on_time_percent"):
        assert f[name] == SC.UNMEASURED, name


def test_counters_start_at_zero():
    f = SC.ScoreAggregator().fields()
    for name in ("docking_attempts", "docking_successes", "docking_failures", "battery_safe_tasks",
                 "battery_depletions", "tasks_interrupted", "human_violations", "forklift_violations",
                 "human_near_misses", "forklift_near_misses", "obstacle_waits", "dynamic_replans",
                 "emergency_stops", "reservation_conflicts", "intersection_waits", "alternative_routes"):
        assert f[name] == 0, name


# ------------------------------------------------------------------------------ docking
def test_parse_dock_detail():
    s = SC.parse_dock_detail("robot2 docked at CHARGE_1 pos_cm=1.8 yaw_deg=0.9 time_s=14.5")
    assert (s.position_cm, s.angle_deg, s.time_s) == (1.8, 0.9, 14.5)


@pytest.mark.parametrize("detail", ["", "docked", "pos_cm=abc yaw_deg=1 time_s=2", "pos_cm=1 yaw_deg=2",
                                    "pos_cm=nan yaw_deg=1 time_s=2", "pos_cm=-1 yaw_deg=1 time_s=2"])
def test_malformed_dock_detail_gives_no_sample(detail):
    assert SC.parse_dock_detail(detail) is None


def test_docking_accuracy_is_the_mean_of_successful_docks():
    agg = agg_with("dock_started", "dock_started", "dock_started", "dock_failed")
    agg.add_event("dock_succeeded", "pos_cm=1.0 yaw_deg=2.0 time_s=10.0")
    agg.add_event("dock_succeeded", "pos_cm=3.0 yaw_deg=4.0 time_s=20.0")
    f = agg.fields()
    assert (f["docking_attempts"], f["docking_successes"], f["docking_failures"]) == (3, 2, 1)
    assert f["docking_position_error_cm"] == pytest.approx(2.0)
    assert f["docking_angle_error_deg"] == pytest.approx(3.0)
    assert f["docking_time_s"] == pytest.approx(15.0)


def test_success_with_unreadable_detail_counts_but_invents_no_accuracy():
    agg = SC.ScoreAggregator()
    agg.add_event("dock_succeeded", "docked")
    f = agg.fields()
    assert f["docking_successes"] == 1 and f["docking_position_error_cm"] == SC.UNMEASURED


# ------------------------------------------------------------------------------ events
@pytest.mark.parametrize("category,field", [
    ("battery_depleted", "battery_depletions"), ("task_interrupted", "tasks_interrupted"),
    ("human_violation", "human_violations"), ("forklift_violation", "forklift_violations"),
    ("near_miss_human", "human_near_misses"), ("near_miss_forklift", "forklift_near_misses"),
    ("obstacle_wait", "obstacle_waits"), ("dynamic_replan", "dynamic_replans"),
    ("intersection_wait", "intersection_waits"), ("battery_safe_task", "battery_safe_tasks"),
])
def test_each_event_feeds_its_counter(category, field):
    assert agg_with(category, category).fields()[field] == 2


def test_reservation_conflicts_ignore_expired_requests():
    agg = SC.ScoreAggregator()
    agg.add_event("wait", "waiting for A1-S (held by robot2)")
    agg.add_event("wait", "request for A1-S expired (no refresh)")
    assert agg.fields()["reservation_conflicts"] == 1


def test_alternative_routes_count_station_switches_and_order_swaps():
    agg = SC.ScoreAggregator()
    agg.add_event("recovery", "robot1 waited 31s for PK1; switching to free station PK2")
    agg.add_event("recovery", "robot1 waited 46s for aisle; swapped ORD-1 with ORD-2")
    agg.add_event("recovery", "robot1 navigation recovery #1")
    assert agg.fields()["alternative_routes"] == 2


def test_emergency_stop_is_counted_when_engaged_but_not_when_released():
    agg = SC.ScoreAggregator()
    agg.add_event("sim", "EMERGENCY STOP engaged")
    agg.add_event("sim", "emergency stop released")
    assert agg.fields()["emergency_stops"] == 1


# ------------------------------------------------------------------------------ robot status
def test_energy_is_summed_over_the_latest_status_of_each_robot():
    agg = SC.ScoreAggregator()
    agg.observe_status("robot1", energy_used_wh=1.0, energy_recovered_wh=0.5, battery_safe_tasks=1)
    agg.observe_status("robot1", energy_used_wh=2.0, energy_recovered_wh=0.5, battery_safe_tasks=2)
    agg.observe_status("robot2", energy_used_wh=3.0, energy_recovered_wh=1.0, battery_safe_tasks=4)
    f = agg.fields()
    assert f["energy_used_wh"] == pytest.approx(5.0)
    assert f["energy_recovered_wh"] == pytest.approx(1.5)
    assert f["battery_safe_tasks"] == 6


def test_charging_idle_time_integrates_charging_and_charger_queue_only():
    agg = SC.ScoreAggregator()
    agg.observe_status("robot1", charging=True, dt=2.0)
    agg.observe_status("robot2", state="WAITING_FOR_CHARGER", dt=3.0)
    agg.observe_status("robot3", waiting_for="charger CHARGE_1 (#2)", dt=1.0)
    agg.observe_status("robot3", state="NAVIGATING_TO_SHELF", dt=50.0)
    assert agg.fields()["charging_idle_time_s"] == pytest.approx(6.0)


def test_idle_time_is_zero_not_unmeasured_once_a_robot_reported():
    agg = SC.ScoreAggregator()
    agg.observe_status("robot1", state="IDLE", dt=1.0)
    assert agg.fields()["charging_idle_time_s"] == 0.0


# ------------------------------------------------------------------------------ safety distances
def test_minimum_distances_keep_the_smallest_value_seen():
    agg = SC.ScoreAggregator()
    agg.observe_safety({"min_human": 1.4, "min_forklift": 2.0, "min_robot": 1.2})
    agg.observe_safety({"min_human": 0.9, "min_forklift": 2.5, "min_robot": 1.5})
    f = agg.fields()
    assert (f["min_human_distance"], f["min_forklift_distance"], f["min_robot_distance"]) == (0.9, 2.0, 1.2)


@pytest.mark.parametrize("bad", [-1, -0.5, None, "near", True, math.nan, math.inf])
def test_invalid_distances_are_ignored(bad):
    agg = SC.ScoreAggregator()
    agg.observe_safety({"min_human": bad})
    assert agg.fields()["min_human_distance"] == SC.UNMEASURED


# ------------------------------------------------------------------------------ orders and scoreboard
def test_on_time_percent():
    assert SC.on_time_percent(completed=4, late=1) == pytest.approx(75.0)
    assert SC.on_time_percent(completed=0, late=0) == SC.UNMEASURED


def test_scoreboard_shows_a_dash_for_unmeasured_values():
    rows = dict(SC.scoreboard_rows({**SC.ScoreAggregator().fields(), "orders_per_minute": 1.25,
                                    "orders_completed": 5, "orders_late": 1, "collisions": 0, "near_misses": 2}))
    assert rows["Orders/min"] == "1.25"
    assert rows["Completed orders"] == "5"
    assert rows["Docking accuracy (cm)"] == "-"
    assert rows["Minimum human distance (m)"] == "-"
    assert rows["Near misses"] == "2"


def test_scoreboard_near_misses_add_robot_human_and_forklift():
    fields = {**agg_with("near_miss_human", "near_miss_forklift").fields(), "near_misses": 3}
    assert dict(SC.scoreboard_rows(fields))["Near misses"] == "5"
