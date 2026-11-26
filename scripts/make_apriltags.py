#!/usr/bin/env python3
"""Generate the AprilTag (tag36h11) textures for the warehouse items: tag id N = item_NN.

Each PNG is the 8x8-module tag (6x6 data + black border) inside a 1-module white quiet zone (10x10 modules). On the 5 cm
label plate in the world that makes the black square 4 cm wide = warehouse_common.vision.TAG_SIZE.

    python3 scripts/make_apriltags.py      (needs OpenCV with the aruco module)
"""
import os
import sys

import cv2
import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
OUT = os.path.join(ROOT, "src", "warehouse_simulation", "textures")
MODULE_PX = 40


def main() -> int:
    os.makedirs(OUT, exist_ok=True)
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    draw = cv2.aruco.drawMarker if hasattr(cv2.aruco, "drawMarker") else cv2.aruco.generateImageMarker
    for tag_id in range(1, 13):
        tag = draw(d, tag_id, 8 * MODULE_PX)
        img = np.full((10 * MODULE_PX, 10 * MODULE_PX), 255, np.uint8)
        img[MODULE_PX:9 * MODULE_PX, MODULE_PX:9 * MODULE_PX] = tag
        cv2.imwrite(os.path.join(OUT, f"tag36h11_{tag_id:02d}.png"), cv2.cvtColor(img, cv2.COLOR_GRAY2BGR))
    print(f"12 tags written to {OUT}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
