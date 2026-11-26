"""LiDAR obstacle pipeline: static-map removal, clustering, classification, tracking."""
import math
import os

import pytest

from warehouse_common import layout as L
from warehouse_common import tracking as T


def arc_points(cx, cy, radius, sensor=(0.0, -5.25), n=9):
    """Points a LiDAR at ``sensor`` sees on the near side of a cylinder."""
    facing = math.atan2(sensor[1] - cy, sensor[0] - cx)
    return [(cx + radius * math.cos(facing + a), cy + radius * math.sin(facing + a))
            for a in (-1.2 + 2.4 * i / (n - 1) for i in range(n))]


def line_points(x0, y0, x1, y1, n=30):
    return [(x0 + (x1 - x0) * i / (n - 1), y0 + (y1 - y0) * i / (n - 1)) for i in range(n)]


# ------------------------------------------------------------------------------ scan conversion
def test_scan_to_map_places_a_return_in_the_world_frame():
    pts = T.scan_to_points([2.0], angle_min=0.0, angle_increment=0.1, range_min=0.12, range_max=6.0,
                           sensor_pose=(1.0, 1.0, math.pi / 2))
    assert pts[0] == pytest.approx((1.0, 3.0))


def test_scan_to_map_drops_invalid_and_far_returns():
    ranges = [float("nan"), float("inf"), 0.05, 5.9, 2.0]
    pts = T.scan_to_points(ranges, 0.0, 0.1, 0.12, 6.0, (0.0, 0.0, 0.0), max_range=5.0)
    assert len(pts) == 1


# ------------------------------------------------------------------------------ static map
def test_static_map_removes_shelves_and_walls_but_keeps_free_floor():
    grid = T.StaticMap(L.zone_footprint_rects())
    assert grid.is_static(0.0, 0.0)                 # shelf block B2
    assert grid.is_static(L.X_MAX + 0.02, -5.0)     # wall
    assert grid.is_static(100.0, 100.0)             # outside the building
    assert not grid.is_static(0.0, L.CORRIDOR_Y)    # corridor lane


# ------------------------------------------------------------------------------ clustering + classification
def test_worker_is_detected_from_a_narrow_cluster():
    clusters = T.cluster_points(arc_points(1.5, -5.25, 0.17))
    assert len(clusters) == 1
    assert T.classify_width(clusters[0].width) == T.WORKER


def test_forklift_is_detected_from_a_wide_cluster():
    clusters = T.cluster_points(line_points(-0.9, -4.95, 0.9, -4.95))
    assert len(clusters) == 1
    assert T.classify_width(clusters[0].width) == T.FORKLIFT


def test_other_robot_width_is_reported_as_unknown():
    clusters = T.cluster_points(line_points(1.0, -5.47, 1.0, -5.03, n=12))
    assert T.classify_width(clusters[0].width) == T.UNKNOWN


def test_two_separate_objects_stay_two_clusters():
    pts = arc_points(1.0, -5.25, 0.17) + arc_points(2.5, -5.25, 0.17)
    assert len(T.cluster_points(pts)) == 2


def test_single_noise_return_is_ignored():
    assert T.cluster_points([(1.0, 1.0)]) == []


def test_detect_filters_static_points_and_the_robots_own_body():
    grid = T.StaticMap(L.zone_footprint_rects())
    pts = arc_points(1.5, -5.25, 0.17) + line_points(-0.3, -3.5, 0.3, -3.5) + arc_points(0.1, -5.25, 0.05)
    clusters = T.detect(pts, grid, robot_xy=(0.0, -5.25))
    assert len(clusters) == 1 and clusters[0].x == pytest.approx(1.5, abs=0.2)


# ------------------------------------------------------------------------------ tracker
def run_track(path, dt=0.2, width=0.3):
    tracker = T.MultiTargetTracker()
    t = 0.0
    for x, y in path:
        tracker.update([T.Cluster(x, y, width, 6)], t)
        t += dt
    return tracker, t


def test_track_is_confirmed_only_after_repeated_detections():
    tracker = T.MultiTargetTracker()
    tracker.update([T.Cluster(1.0, 1.0, 0.3, 6)], 0.0)
    assert tracker.confirmed() == []
    tracker.update([T.Cluster(1.0, 1.0, 0.3, 6)], 0.2)
    tracker.update([T.Cluster(1.0, 1.0, 0.3, 6)], 0.4)
    assert len(tracker.confirmed()) == 1


def test_constant_velocity_is_estimated():
    tracker, _ = run_track([(0.2 * i, 1.0) for i in range(25)])      # 1 m/s east
    tr = tracker.confirmed()[0]
    assert tr.vx == pytest.approx(1.0, abs=0.1) and tr.vy == pytest.approx(0.0, abs=0.1)
    assert tr.heading == pytest.approx(0.0, abs=0.15)
    assert tr.obstacle_type == T.WORKER


def test_identity_is_kept_while_two_targets_move():
    tracker = T.MultiTargetTracker()
    for i in range(15):
        tracker.update([T.Cluster(0.1 * i, 0.0, 0.3, 6), T.Cluster(0.1 * i, 3.0, 0.3, 6)], 0.2 * i)
    tracks = tracker.confirmed()
    assert len(tracks) == 2 and len({t.track_id for t in tracks}) == 2


def test_track_coasts_through_a_short_occlusion_then_is_deleted():
    tracker, t = run_track([(0.2 * i, 1.0) for i in range(15)])
    x_before = tracker.confirmed()[0].x
    tracker.update([], t + 0.4)
    coasting = tracker.confirmed()[0]
    assert coasting.x > x_before and coasting.age_since_seen == pytest.approx(0.6, abs=0.25)
    assert coasting.confidence < 1.0
    tracker.update([], t + T.MAX_COAST + 1.0)
    assert tracker.confirmed() == []


def test_forklift_type_survives_a_partial_view():
    tracker = T.MultiTargetTracker()
    for i in range(6):
        tracker.update([T.Cluster(0.0, 0.0, 1.5, 20)], 0.2 * i)
    for i in range(6, 12):
        tracker.update([T.Cluster(0.0, 0.0, 0.6, 10)], 0.2 * i)
    assert tracker.confirmed()[0].obstacle_type == T.FORKLIFT


def test_robot_side_perception_never_reads_simulator_ground_truth():
    root = os.path.join(os.path.dirname(__file__), "..", "..", "warehouse_navigation", "warehouse_navigation")
    for name in ("obstacle_tracker.py", "cmd_vel_gate.py"):
        with open(os.path.join(root, name), encoding="utf-8") as f:
            source = f.read()
        for forbidden in ("/warehouse/ground_truth", "gt_pose", "/warehouse/actors", "safety_eval"):
            assert forbidden not in source, (name, forbidden)


def test_predict_uses_constant_velocity():
    tracker, _ = run_track([(0.2 * i, 1.0) for i in range(20)])
    tr = tracker.confirmed()[0]
    px, py = tr.predict(2.0)
    assert px == pytest.approx(tr.x + 2.0 * tr.vx) and py == pytest.approx(tr.y + 2.0 * tr.vy)
