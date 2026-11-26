"""Safety zones, collision prediction, yielding and the replanning trigger."""
import math

import pytest

from warehouse_common import layout as L
from warehouse_common import safety as S
from warehouse_common import tracking as T


def track(x, y, kind=T.WORKER, vx=0.0, vy=0.0, tid=1):
    return T.Track(tid, x, y, vx=vx, vy=vy, obstacle_type=kind, hits=5, confidence=1.0)


ROBOT = S.RobotMotion(0.0, -5.25, 0.0, 0.3)     # facing east at 0.3 m/s
CFG = S.SafetyConfig()


def zone_of(tracks, robot=ROBOT, current=S.CLEAR):
    return S.evaluate(tracks, robot, CFG, current).zone


@pytest.mark.parametrize("dist,expected", [(4.0, S.CLEAR), (2.2, S.WARNING), (1.3, S.CAUTION), (0.8, S.STOP)])
def test_worker_zones_by_distance(dist, expected):
    assert zone_of([track(dist, -5.25)]) == expected


def test_speed_scale_falls_with_every_zone():
    scales = [S.evaluate(t, ROBOT, CFG, S.CLEAR).speed_scale for t in
              ([], [track(2.2, -5.25)], [track(1.3, -5.25)], [track(0.8, -5.25)])]
    assert scales == sorted(scales, reverse=True) and scales[0] == 1.0 and scales[-1] == 0.0


def test_forklift_has_larger_zones_than_a_worker():
    assert zone_of([track(1.3, -5.25, T.FORKLIFT)]) == S.STOP
    assert zone_of([track(3.0, -5.25, T.FORKLIFT)]) == S.WARNING
    assert zone_of([track(3.0, -5.25, T.WORKER)]) == S.CLEAR


def test_nearest_obstacle_decides():
    d = S.evaluate([track(3.0, -5.25, tid=1), track(0.8, -5.25, tid=2)], ROBOT, CFG, S.CLEAR)
    assert d.zone == S.STOP and d.nearest_id == 2 and d.nearest_distance == pytest.approx(0.8)


def test_obstacle_behind_a_departing_robot_does_not_stop_it():
    assert zone_of([track(-0.8, -5.25, vx=0.0)]) == S.WARNING


def test_obstacle_chasing_the_robot_from_behind_stops_it():
    assert zone_of([track(-0.8, -5.25, vx=1.0)]) == S.STOP


def test_stationary_unknown_object_never_freezes_the_robot():
    assert zone_of([track(0.6, -5.25, T.UNKNOWN)]) == S.CAUTION
    assert zone_of([track(0.40, -5.25, T.UNKNOWN)]) == S.STOP


def test_time_to_collision_for_a_head_on_worker():
    ttc = S.time_to_collision(track(3.0, -5.25, vx=-0.7), ROBOT, CFG)
    assert ttc == pytest.approx((3.0 - S.collision_radius(T.WORKER, CFG)) / 1.0, abs=0.05)


def test_no_collision_predicted_for_a_passing_or_receding_worker():
    assert S.time_to_collision(track(3.0, -2.0, vx=-0.7), ROBOT, CFG) is None
    assert S.time_to_collision(track(3.0, -5.25, vx=1.0), ROBOT, CFG) is None


def test_short_time_to_collision_escalates_beyond_the_distance_zone():
    fast = track(2.2, -5.25, vx=-1.4)
    assert zone_of([track(2.2, -5.25)]) == S.WARNING
    assert zone_of([fast]) == S.STOP


def test_hysteresis_keeps_the_zone_near_the_boundary():
    edge = CFG.worker.caution + CFG.hysteresis / 2.0
    assert zone_of([track(edge, -5.25)], current=S.WARNING) == S.WARNING
    assert zone_of([track(edge, -5.25)], current=S.CAUTION) == S.CAUTION
    assert zone_of([track(edge + CFG.hysteresis, -5.25)], current=S.CAUTION) == S.WARNING


def test_filter_escalates_at_once_and_relaxes_after_a_hold():
    f = S.ZoneFilter(hold=1.0)
    assert f.update(S.STOP, 0.0) == S.STOP
    assert f.update(S.CLEAR, 0.5) == S.STOP
    assert f.update(S.CLEAR, 1.4) == S.STOP
    assert f.update(S.CLEAR, 1.6) == S.CLEAR


def test_filter_restarts_the_hold_when_the_obstacle_returns():
    f = S.ZoneFilter(hold=1.0)
    f.update(S.STOP, 0.0)
    f.update(S.CLEAR, 0.8)
    f.update(S.STOP, 0.9)
    assert f.update(S.CLEAR, 1.5) == S.STOP


# ------------------------------------------------------------------------------ path + replanning
PATH = [(0.2 * i, -5.25) for i in range(20)]


def test_obstacle_on_the_path_blocks_it():
    assert S.path_blocked([track(2.0, -5.25)], ROBOT, PATH, CFG) == 1


def test_obstacle_beside_the_path_does_not_block_it():
    assert S.path_blocked([track(2.0, -3.9)], ROBOT, PATH, CFG) is None


def test_worker_about_to_step_onto_the_path_blocks_it():
    assert S.path_blocked([track(1.5, -6.2, vy=0.6)], ROBOT, PATH, CFG) == 1


def test_worker_leaving_the_path_soon_does_not_count_when_already_clear():
    assert S.path_blocked([track(1.5, -6.3, vy=-0.6)], ROBOT, PATH, CFG) is None


def test_replan_only_after_a_persistent_block_and_with_a_cooldown():
    m = S.ReplanMonitor(wait_before_replan=6.0, cooldown=10.0)
    assert not m.update(True, 0.0)
    assert not m.update(True, 5.0)
    assert m.update(True, 6.5)
    assert not m.update(True, 8.0)
    assert m.update(True, 17.0)


def test_temporary_block_never_triggers_a_replan():
    m = S.ReplanMonitor(wait_before_replan=6.0, cooldown=10.0)
    m.update(True, 0.0)
    m.update(False, 4.0)
    assert not m.update(True, 7.0)


# ------------------------------------------------------------------------------ intersections
@pytest.mark.parametrize("aisle_x", L.AISLE_X.values())
def test_aisle_mouths_are_intersections(aisle_x):
    assert S.at_intersection(aisle_x, L.SHELF_Y0 - 0.3)


def test_open_floor_is_not_an_intersection():
    assert not S.at_intersection(0.0, 0.0)
    assert not S.at_intersection(0.0, -6.8)


def test_robot_yields_at_an_intersection_to_a_worker_approaching_it():
    robot = S.RobotMotion(-1.25, L.SHELF_Y0 - 0.3, -math.pi / 2, 0.2)
    assert S.must_yield_at_intersection([track(-1.25, -5.0, vy=0.5)], robot, CFG)
    assert not S.must_yield_at_intersection([track(3.0, -5.0)], robot, CFG)


# ------------------------------------------------------------------------------ hold instead of failing navigation
@pytest.mark.parametrize("zone", [S.STOP, S.CAUTION])
def test_robot_holds_while_the_safety_supervisor_stops_or_slows_it(zone):
    assert S.hold_for_obstacle(zone, False, "", -1.0)


def test_robot_holds_while_a_tracked_obstacle_blocks_the_path():
    assert S.hold_for_obstacle(S.CLEAR, True, T.UNKNOWN, 2.0)


def test_robot_holds_for_a_forklift_filling_the_corridor_even_outside_its_stop_zone():
    # the forklift parks 1.15 m in front of robot1's bay on its loading stops (actors.ACTORS["forklift_1"])
    assert S.hold_for_obstacle(S.WARNING, False, T.FORKLIFT, 3.0)
    assert S.hold_for_obstacle(S.CLEAR, False, T.WORKER, 1.8)


def test_robot_does_not_hold_when_the_way_is_clear():
    assert not S.hold_for_obstacle(S.CLEAR, False, "", -1.0)             # nothing tracked
    assert not S.hold_for_obstacle(S.CLEAR, False, T.FORKLIFT, 6.0)       # far away
    assert not S.hold_for_obstacle(S.WARNING, False, T.UNKNOWN, 1.2)      # a parked box is the costmap's job
    assert not S.hold_for_obstacle(S.CLEAR, False, T.WORKER, math.inf)
