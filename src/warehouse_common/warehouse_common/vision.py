"""AprilTag vision geometry (pure python, no ROS): Pi Camera 3 on the arm mast -> item positions in base_link.

Every item carries an AprilTag tag36h11 label, tag id N = item_NN (scripts/make_apriltags.py, world_builder._tag_label).
"""
from __future__ import annotations

import math
from typing import Optional, Tuple

TAG_FAMILY = "tag36h11"
TAG_SIZE = 0.04                      # m, side of the black square (label 5 cm incl. white quiet zone)
CAMERA_XYZ = (0.18, 0.14, 0.47)      # camera_link in base_link (keep in sync with the xacro)
CAMERA_PITCH = 0.05                  # rad about y; positive = tilted down
CAMERA_YAW = -0.25                   # rad about z; turned towards the robot's centre line
TAG_TO_ITEM_CENTRE = 0.032           # m from the label surface to the item axis (half item width + label gap)

Vec = Tuple[float, float, float]


def item_for_tag(tag_id: int) -> Optional[str]:
    return f"item_{tag_id:02d}" if 1 <= tag_id <= 12 else None


def optical_to_camera_link(p: Vec) -> Vec:
    """Optical frame (x right, y down, z forward) -> ROS camera_link frame (x forward, y left, z up)."""
    x, y, z = p
    return (z, -x, -y)


def camera_link_to_base(p: Vec, xyz: Vec = CAMERA_XYZ, pitch: float = CAMERA_PITCH, yaw: float = CAMERA_YAW) -> Vec:
    """URDF rpy (0, pitch, yaw): rotate by pitch about y, then by yaw about z, then translate."""
    c, s = math.cos(pitch), math.sin(pitch)
    x, y, z = p
    x, z = c * x + s * z, -s * x + c * z
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (xyz[0] + cy * x - sy * y, xyz[1] + sy * x + cy * y, xyz[2] + z)


def tag_to_base(tvec_optical: Vec) -> Vec:
    """Tag centre seen by the camera (optical frame, metres) -> base_link."""
    return camera_link_to_base(optical_to_camera_link(tvec_optical))


def item_centre_from_tag(tag_base: Vec) -> Vec:
    """The label sits on the item side that faces the robot (the shelf faces the robot square on at a pick pose),
    so the item axis is TAG_TO_ITEM_CENTRE further along the robot's x axis."""
    return (tag_base[0] + TAG_TO_ITEM_CENTRE, tag_base[1], tag_base[2])


MIN_SAMPLES = 8                      # detections needed before the arm trusts the camera
SAMPLE_WINDOW = 2.0                  # s; only detections this recent count
MAX_SPREAD = 0.02                    # m; samples further apart than this mean the view is unstable


def fuse(samples, now: float, window: float = SAMPLE_WINDOW):
    """Median of the recent (t, (x, y, z)) samples, or None when there are too few or they disagree."""
    recent = [p for t, p in samples if now - t <= window]
    if len(recent) < MIN_SAMPLES:
        return None
    med = tuple(sorted(c)[len(c) // 2] for c in zip(*recent))
    if max(math.dist(p, med) for p in recent) > MAX_SPREAD * 3:
        return None
    return med
