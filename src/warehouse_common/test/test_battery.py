"""Battery model: drain, charge, thresholds, energy estimates and the finish-or-charge decision."""
import pytest

from warehouse_common import battery as B


def full(**kw):
    return B.BatteryModel.full(B.BatteryParams(**kw))


def at(percent, **kw):
    return B.BatteryModel.at_percent(B.BatteryParams(**kw), percent)


def test_step_returns_a_new_model_and_leaves_the_original_alone():
    m = full()
    n = m.step(10.0, B.MOVING, 0.3)
    assert n is not m and m.percent == 100.0 and n.percent < 100.0


@pytest.mark.parametrize("activity,speed", [(B.IDLE, 0.0), (B.WAITING, 0.0), (B.MOVING, 0.4), (B.MANIPULATING, 0.0)])
def test_every_working_activity_drains(activity, speed):
    n = full().step(60.0, activity, speed)
    assert n.percent < 100.0 and n.energy_used_wh > 0.0 and n.power_w > 0.0


def test_faster_driving_costs_more_power_and_work_costs_more_than_idling():
    p = B.BatteryParams()
    assert B.power_for(p, B.MOVING, 0.5) > B.power_for(p, B.MOVING, 0.1) > B.power_for(p, B.IDLE, 0.0)
    assert B.power_for(p, B.MANIPULATING, 0.0) > B.power_for(p, B.WAITING, 0.0) > B.power_for(p, B.IDLE, 0.0)


def test_charging_raises_the_charge_and_counts_recovered_energy():
    n = at(40.0).step(60.0, B.CHARGING, 0.0)
    assert n.percent > 40.0 and n.energy_recovered_wh > 0.0 and n.power_w < 0.0


def test_charge_and_drain_are_clamped():
    assert at(99.9).step(3600.0, B.CHARGING, 0.0).percent == 100.0
    empty = at(0.5).step(3600.0, B.MOVING, 0.4)
    assert empty.percent == 0.0 and empty.level == B.DEPLETED


@pytest.mark.parametrize("percent,level", [(100, B.NORMAL), (30.1, B.NORMAL), (30, B.LOW), (20.1, B.LOW), (20, B.URGENT),
                                           (10.1, B.URGENT), (10, B.CRITICAL), (0.1, B.CRITICAL), (0, B.DEPLETED)])
def test_level_thresholds(percent, level):
    assert at(percent).level == level


def test_time_estimates_follow_the_present_draw():
    m = at(50.0).step(10.0, B.MOVING, 0.33)
    assert m.time_to_empty_s == pytest.approx(m.energy_wh / m.power_w * 3600.0, rel=1e-6)
    c = at(50.0).step(10.0, B.CHARGING, 0.0)
    assert c.time_to_full_s == pytest.approx((c.params.capacity_wh - c.energy_wh) / c.params.charge_w * 3600.0, rel=1e-6)


def test_default_battery_needs_charging_after_twelve_to_fifteen_minutes_of_work():
    m, t = full(), 0.0
    cycle = [(B.MOVING, 0.33, 50.0), (B.MANIPULATING, 0.0, 35.0), (B.WAITING, 0.0, 15.0)]
    while m.level in (B.NORMAL, B.LOW):
        for activity, speed, secs in cycle:
            m = m.step(secs, activity, speed)
            t += secs
    assert 12.0 * 60.0 <= t <= 15.0 * 60.0 + 100.0


def test_order_energy_grows_with_distance_and_includes_manipulation():
    p = B.BatteryParams()
    assert B.energy_for_task(p, 20.0) > B.energy_for_task(p, 5.0) > B.energy_for_task(p, 0.0) > 0.0


def test_order_is_rejected_when_energy_can_not_cover_it_plus_reserve():
    p = B.BatteryParams()
    need = B.required_energy_wh(p, 15.0, to_charger_m=4.0)
    assert need > B.energy_for_task(p, 15.0) + p.reserve_fraction * p.capacity_wh - 1e-9
    assert B.can_complete(B.BatteryModel.at_percent(p, 100.0), 15.0, 4.0)
    assert not B.can_complete(B.BatteryModel.at_percent(p, 12.0), 15.0, 4.0)


def test_low_battery_charges_only_when_idle_and_urgent_always():
    assert not B.needs_charge(at(60.0), idle=True)
    assert not B.needs_charge(at(25.0), idle=False)
    assert B.needs_charge(at(25.0), idle=True)
    assert B.needs_charge(at(15.0), idle=False)


def test_enough_energy_finishes_the_order():
    d = B.decide_continuation(at(80.0), remaining_wh=2.0, to_charger_wh=0.5, slack_s=100.0, has_item=False)
    assert d.action == B.CONTINUE


def test_insufficient_energy_interrupts_an_order_without_an_item():
    d = B.decide_continuation(at(14.0), remaining_wh=2.0, to_charger_wh=0.5, slack_s=500.0, has_item=False)
    assert d.action == B.INTERRUPT


def test_item_in_hand_is_always_delivered_first():
    d = B.decide_continuation(at(6.0), remaining_wh=2.0, to_charger_wh=0.5, slack_s=500.0, has_item=True)
    assert d.action == B.CONTINUE


def test_tight_deadline_may_spend_part_of_the_reserve_but_not_all_of_it():
    p = B.BatteryParams()
    reserve = p.reserve_fraction * p.capacity_wh
    m = B.BatteryModel.at_percent(p, 40.0)
    spend_most = m.energy_wh - 0.5 - 0.7 * reserve
    tight = B.decide_continuation(m, spend_most, 0.5, slack_s=10.0, has_item=False)
    relaxed = B.decide_continuation(m, spend_most, 0.5, slack_s=9000.0, has_item=False)
    too_much = B.decide_continuation(m, m.energy_wh, 0.5, slack_s=10.0, has_item=False)
    assert (tight.action, relaxed.action, too_much.action) == (B.CONTINUE, B.INTERRUPT, B.INTERRUPT)


@pytest.mark.parametrize("bad", [{"capacity_wh": 0.0}, {"charge_w": -1.0}, {"reserve_fraction": 1.5}])
def test_invalid_parameters_are_refused(bad):
    with pytest.raises(ValueError):
        B.BatteryParams(**bad)


def test_unknown_activity_is_refused():
    with pytest.raises(ValueError):
        full().step(1.0, "DANCING", 0.0)
