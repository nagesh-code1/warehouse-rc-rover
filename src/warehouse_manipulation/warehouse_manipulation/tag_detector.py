#!/usr/bin/env python3
"""AprilTag (tag36h11) detector for the robot's Raspberry Pi Camera 3 (one instance per robot, in its namespace).

    camera/image_raw + camera/camera_info  ->  tag_detections (EntityPoses: item ids, item centres in base_link)

Works the same on the real robot: run the Pi camera with ``camera_ros`` remapped to camera/image_raw and
camera/camera_info (see docs/PI_CAMERA.md). Detection is OpenCV's aruco module (DICT_APRILTAG_36h11); the 3D position
comes from the tag corners, the camera intrinsics and warehouse_common.vision.TAG_SIZE.

Parameter ``save_dir`` (optional): also write every processed frame, annotated, as <sim time ms>.jpg (demo videos).
"""
import os

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from warehouse_common import vision as V
from warehouse_robot_interfaces.msg import EntityPoses

DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
PARAMS = (cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, "DetectorParameters_create")
          else cv2.aruco.DetectorParameters())


class TagDetector(Node):
    def __init__(self) -> None:
        super().__init__("tag_detector")
        self.robot = self.get_namespace().strip("/") or "robot1"
        self.save_dir = str(self.declare_parameter("save_dir", "").value)
        if self.save_dir:
            os.makedirs(self.save_dir, exist_ok=True)
        self.K = None
        self.D = None
        self.frames = self.detections = 0
        self.pub = self.create_publisher(EntityPoses, "tag_detections", 10)
        self.create_subscription(CameraInfo, "camera/camera_info", self.on_info, 10)
        self.create_subscription(Image, "camera/image_raw", self.on_image, qos_profile_sensor_data)
        self.create_timer(10.0, self.report)
        self.get_logger().info(f"tag_detector for {self.robot} ready ({V.TAG_FAMILY}, tag {V.TAG_SIZE * 100:.0f} cm)")

    def on_info(self, msg: CameraInfo) -> None:
        if msg.k[0] > 0:
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.D = np.array(msg.d if len(msg.d) else [0.0] * 5, dtype=np.float64)

    def report(self) -> None:
        self.get_logger().info(f"[{self.robot}] {self.frames} frames, {self.detections} tag detections")

    def on_image(self, msg: Image) -> None:
        if self.K is None or msg.encoding not in ("rgb8", "bgr8"):
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else img.copy()
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, DICT, parameters=PARAMS)
        self.frames += 1
        out = EntityPoses()
        out.stamp = msg.header.stamp
        if ids is not None:
            rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(corners, V.TAG_SIZE, self.K, self.D)
            for tag_id, c, t in zip(ids.ravel(), corners, tvecs.reshape(-1, 3)):
                item = V.item_for_tag(int(tag_id))
                if item is None:
                    continue
                centre = V.item_centre_from_tag(V.tag_to_base(tuple(float(v) for v in t)))
                p = Pose()
                p.position.x, p.position.y, p.position.z = centre
                p.orientation.w = 1.0
                out.names.append(item)
                out.poses.append(p)
                self.detections += 1
                if self.save_dir:
                    self.annotate(bgr, c, item, float(np.linalg.norm(t)))
        self.pub.publish(out)
        if self.save_dir:
            cv2.putText(bgr, f"Pi Camera 3 - AprilTag {V.TAG_FAMILY} - {len(out.names)} detected", (10, 24),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
            ms = msg.header.stamp.sec * 1000 + msg.header.stamp.nanosec // 1_000_000
            cv2.imwrite(os.path.join(self.save_dir, f"{ms:010d}.jpg"), bgr, [cv2.IMWRITE_JPEG_QUALITY, 85])

    @staticmethod
    def annotate(bgr, corner, item: str, dist: float) -> None:
        pts = corner.reshape(-1, 2).astype(int)
        cv2.polylines(bgr, [pts], True, (0, 255, 0), 3)
        x, y = pts[:, 0].min(), pts[:, 1].min() - 10
        cv2.putText(bgr, f"{item}  {dist:.2f} m", (int(x), int(max(20, y))), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (0, 255, 0), 2, cv2.LINE_AA)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TagDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
