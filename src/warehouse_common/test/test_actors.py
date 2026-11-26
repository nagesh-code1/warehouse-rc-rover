"""Workers and the forklift: routes on free floor, behaviour model, evaluation distances, world models."""
import math
import os
import sys

import pytest

from warehouse_common import actors as A
from warehouse_common import layout as L

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "warehouse_simulation"))


def blocked(x, y, half_x, half_y):
    for (x0, y0, x1, y1) in L.zone_footprint_rects():
        if x + half_x > x0 and x - half_x < x1 and y + half_y > y0 and y - half_y < y1:
            return True
    return False


def samples(route, step=0.05):
    for a, b in zip(route, route[1:]):
        n = max(1, int(math.dist(a[:2], b[:2]) / step))
        for i in range(n + 1):
            yield (a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n)


def simulate(behaviour, spec, seconds, dt=0.1, robot=None):
    x, y, yaw = spec.start
    t, trace = 0.0, []
    while t < seconds:
        cmd = behaviour.step(t, x, y, yaw, [robot] if robot else [])
        wx, wy = A.body_to_world(cmd.vx, cmd.vy, yaw)
        x, y, yaw = x + wx * dt, y + wy * dt, yaw + cmd.wz * dt
        trace.append((t, x, y, cmd))
        t += dt
    return trace


def test_fleet_of_actors_has_two_workers_and_one_forklift():
    kinds = [s.kind for s in A.ACTORS.values()]
    assert kinds.count(A.WORKER) == 2 and kinds.count(A.FORKLIFT) == 1


@pytest.mark.parametrize("name", sorted(A.ACTORS))
def test_routes_stay_on_free_floor(name):
    spec = A.ACTORS[name]
    half_x, half_y = (spec.radius, spec.radius) if spec.rotates else (spec.half_length, spec.half_width)
    for x, y in samples(spec.route):
        assert not blocked(x, y, half_x, half_y), f"{name} hits something at ({x:.2f}, {y:.2f})"


def test_a_worker_crosses_the_corridor_lane():
    ys = [p[1] for p in A.ACTORS["worker_1"].route]
    assert min(ys) < L.CORRIDOR_Y < max(ys)


def test_a_worker_uses_the_north_cross_aisle():
    assert any(p[1] > L.SHELF_Y1 for p in A.ACTORS["worker_2"].route)


def test_forklift_is_much_larger_than_a_worker():
    assert A.ACTORS["forklift_1"].half_length * 2 == pytest.approx(1.8)
    assert A.ACTORS["forklift_1"].half_width * 2 == pytest.approx(1.0)
    assert A.ACTORS["worker_1"].radius * 2 == pytest.approx(0.5)


def test_forklift_stays_out_of_the_robot_pockets():
    spec = A.ACTORS["forklift_1"]
    south_edge = min(p[1] for p in spec.route) - spec.half_width
    drop_top = max(L.station_drop_pose(s)[1] for s in L.STATIONS) + 0.34
    assert south_edge > drop_top


@pytest.mark.parametrize("name", sorted(A.ACTORS))
def test_actor_really_moves_along_its_route(name):
    spec = A.ACTORS[name]
    trace = simulate(A.ActorBehaviour(spec, seed=3), spec, 120.0)
    assert max(math.dist(spec.start[:2], (x, y)) for _, x, y, _ in trace) > 1.5


@pytest.mark.parametrize("name", sorted(A.ACTORS))
def test_actor_speed_stays_within_its_limit(name):
    spec = A.ACTORS[name]
    for _, _, _, cmd in simulate(A.ActorBehaviour(spec, seed=5), spec, 90.0):
        assert math.hypot(cmd.vx, cmd.vy) <= spec.speed_max + 1e-6


def test_same_seed_repeats_and_another_seed_differs():
    spec = A.ACTORS["worker_1"]
    path = lambda seed: [(round(x, 3), round(y, 3)) for _, x, y, _ in simulate(A.ActorBehaviour(spec, seed=seed), spec, 80.0)]  # noqa: E731
    assert path(11) == path(11)
    assert path(11) != path(12)


def test_zero_randomness_ignores_the_seed():
    spec = A.ACTORS["worker_1"]
    path = lambda seed: [(round(x, 3), round(y, 3)) for _, x, y, _ in simulate(A.ActorBehaviour(spec, seed=seed, randomness=0.0), spec, 80.0)]  # noqa: E731
    assert path(1) == path(2)


def test_scripted_hold_delays_a_crossing_until_its_time():
    spec = A.ACTORS["worker_1"]
    b = A.ActorBehaviour(spec, randomness=0.0, script=[A.ScriptedHold(0, 20.0)])
    trace = simulate(b, spec, 30.0)
    before = [math.dist(spec.start[:2], (x, y)) for t, x, y, _ in trace if t < 19.5]
    assert max(before) < 0.05
    assert math.dist(spec.start[:2], trace[-1][1:3]) > 1.0


def test_actor_stops_for_a_robot_right_in_front_of_it():
    spec = A.ACTORS["worker_1"]
    ahead = (spec.start[0], spec.start[1] - 0.7)
    b = A.ActorBehaviour(spec, randomness=0.0)
    b.index = 1                                     # walking from the first waypoint towards the second
    cmd = b.step(0.0, spec.start[0], spec.start[1], -math.pi / 2, [ahead])
    assert (cmd.vx, cmd.vy) == (0.0, 0.0) and cmd.status == A.YIELDING


def test_actor_turns_back_instead_of_waiting_forever():
    spec = A.ACTORS["forklift_1"]
    start = (1.0, spec.start[1])
    robot = (start[0] + 1.5, start[1])
    b = A.ActorBehaviour(spec, randomness=0.0)
    b.index, b.direction = 2, 1
    assert b.step(0.0, *start, 0.0, [robot]).status == A.YIELDING
    cmd = b.step(spec.yield_timeout + 1.0, *start, 0.0, [robot])
    cmd = b.step(spec.yield_timeout + 1.1, *start, 0.0, [robot])
    assert cmd.vx < 0.0 and cmd.status == A.MOVING


def test_body_and_world_velocity_conversions_are_inverse():
    assert A.body_to_world(*A.world_to_body(0.3, -0.2, 1.1), 1.1) == pytest.approx((0.3, -0.2))


def test_gap_to_a_worker_is_measured_between_the_bodies():
    assert A.footprint_gap((1.0, 0.0), A.ACTORS["worker_1"], (0.0, 0.0, 0.0)) == pytest.approx(1.0 - 0.34 - 0.25)


def test_gap_to_the_forklift_uses_its_rectangle():
    spec = A.ACTORS["forklift_1"]
    assert A.footprint_gap((2.0, 0.0), spec, (0.0, 0.0, 0.0)) == pytest.approx(2.0 - 0.9 - 0.34)
    assert A.footprint_gap((0.0, 2.0), spec, (0.0, 0.0, 0.0)) == pytest.approx(2.0 - 0.5 - 0.34)


def test_gap_is_zero_when_bodies_overlap():
    assert A.footprint_gap((0.1, 0.0), A.ACTORS["forklift_1"], (0.0, 0.0, 0.0)) == 0.0


def test_world_contains_physics_driven_actors_and_the_charger():
    from warehouse_simulation import world_builder as W
    sdf = W.build_world_sdf()
    for name, spec in A.ACTORS.items():
        assert f'<model name="{name}">' in sdf
        assert f"<topic>/model/{name}/cmd_vel</topic>" in sdf
    assert sdf.count("gz::sim::systems::VelocityControl") == len(A.ACTORS)
    for cid in L.CHARGERS:
        assert f'<model name="charger_{cid}">' in sdf


def test_bridge_moves_actors_only_through_velocity_commands():
    from warehouse_simulation import bridge_config as B
    entries = B.actor_bridge_entries()
    to_gazebo = [e for e in entries if e["direction"] == "ROS_TO_GZ"]
    assert len(to_gazebo) == len(A.ACTORS)
    assert all(e["ros_type_name"] == "geometry_msgs/msg/Twist" for e in to_gazebo)

