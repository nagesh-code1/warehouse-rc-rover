"""AprilTag vision geometry (warehouse_common.vision)."""
import math

import pytest

from warehouse_common import layout as L
from warehouse_common import vision as V


def test_tag_ids_map_to_the_twelve_items():
    assert V.item_for_tag(1) == "item_01" and V.item_for_tag(12) == "item_12"
    assert V.item_for_tag(0) is None and V.item_for_tag(13) is None
    assert set(V.item_for_tag(i) for i in range(1, 13)) == set(L.ITEMS)


def test_optical_axis_points_forward_from_the_camera():
    assert V.optical_to_camera_link((0.0, 0.0, 1.0)) == (1.0, 0.0, 0.0)
    assert V.optical_to_camera_link((1.0, 0.0, 0.0)) == (0.0, -1.0, 0.0)     # image right = robot right
    assert V.optical_to_camera_link((0.0, 1.0, 0.0)) == (0.0, 0.0, -1.0)     # image down = down


def test_optical_axis_follows_the_camera_mounting():
    d = 0.4
    x, y, z = V.tag_to_base((0.0, 0.0, d))
    h = d * math.cos(V.CAMERA_PITCH)
    assert x == pytest.approx(V.CAMERA_XYZ[0] + h * math.cos(V.CAMERA_YAW))
    assert y == pytest.approx(V.CAMERA_XYZ[1] + h * math.sin(V.CAMERA_YAW))
    assert z == pytest.approx(V.CAMERA_XYZ[2] - d * math.sin(V.CAMERA_PITCH))


def test_shelf_item_at_the_pick_pose_is_inside_the_camera_view():
    # item centre at the nominal pick reach (0.51 m) and shelf height; its label 3.2 cm closer to the robot
    label = (0.51 - V.TAG_TO_ITEM_CENTRE, 0.0, L.ITEM_Z)
    rx, ry, rz = (a - b for a, b in zip(label, V.CAMERA_XYZ))
    azimuth = math.atan2(ry, rx) - V.CAMERA_YAW
    elevation = math.atan2(rz, math.hypot(rx, ry)) + V.CAMERA_PITCH
    assert abs(azimuth) < 1.152 / 2
    assert abs(elevation) < math.atan(math.tan(1.152 / 2) * 480 / 640)


def test_item_centre_is_behind_the_label_along_the_line_of_sight():
    c = V.item_centre_from_tag((0.478, 0.0, 0.44))
    assert c[0] == pytest.approx(0.478 + V.TAG_TO_ITEM_CENTRE) and c[1] == pytest.approx(0.0)


def test_fuse_needs_enough_recent_samples():
    s = [(10.0 + 0.1 * i, (0.5, 0.0, 0.44)) for i in range(V.MIN_SAMPLES - 1)]
    now = s[-1][0]
    assert V.fuse(s, now=now) is None                                    # one too few
    s.append((now, (0.51, 0.01, 0.44)))
    assert V.fuse(s, now=now) == pytest.approx((0.5, 0.0, 0.44))        # median
    assert V.fuse(s, now=now + 10.0) is None                             # all stale


def test_fuse_rejects_samples_that_disagree():
    s = [(1.0 + 0.1 * i, (0.5, 0.0, 0.44)) for i in range(V.MIN_SAMPLES)] + [(1.9, (0.7, 0.2, 0.44))]
    assert V.fuse(s, now=1.9) is None


def test_fuse_ignores_one_outlier_among_many_good_samples():
    good = [(1.0 + 0.1 * i, (0.5, 0.0, 0.44)) for i in range(V.MIN_SAMPLES)]
    assert V.fuse(good + [(1.9, (0.53, 0.0, 0.44))], now=1.9) == pytest.approx((0.5, 0.0, 0.44))
