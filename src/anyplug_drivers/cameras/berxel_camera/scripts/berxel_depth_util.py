"""Depth unit conversion for berxel_camera_ros2 /camera_berxel/depth/depth_raw.

The ROS driver (convertDepthToCv16UC) publishes MONO16 after raw>>4 (12I_4D)
or raw>>3 (13I_3D). Per Berxel SDK docs, those shifted values are depth in mm
(integer part). Point-cloud code uses raw/16000 or raw/8000 on unshifted raw.
"""

from __future__ import annotations

from sensor_msgs.msg import Image

# Default for iHawk via berxel_camera_ros2 topic.
DEPTH_UNIT_ROS_MM = "ros_mm"
DEPTH_UNIT_RAW8000 = "raw8000"
DEPTH_UNIT_RAW16000 = "raw16000"


def depth_image_to_mm(image: Image, depth_unit: str = DEPTH_UNIT_ROS_MM) -> "numpy.ndarray":
    import numpy as np

    if image.encoding not in ("16UC1", "mono16", "MONO16"):
        raise ValueError(f"Unsupported depth encoding: {image.encoding}")

    pixel = np.frombuffer(image.data, dtype=np.uint16).reshape(image.height, image.width)
    if depth_unit == DEPTH_UNIT_ROS_MM:
        # Published value is already millimeters (integer part after driver shift).
        return pixel.astype(np.float64)
    if depth_unit == DEPTH_UNIT_RAW8000:
        # Legacy mistaken formula; kept for debugging only.
        return pixel.astype(np.float64) * 16.0 / 8000.0 * 1000.0
    if depth_unit == DEPTH_UNIT_RAW16000:
        return pixel.astype(np.float64) * 16.0 / 16000.0 * 1000.0
    raise ValueError(f"Unknown depth_unit: {depth_unit}")
