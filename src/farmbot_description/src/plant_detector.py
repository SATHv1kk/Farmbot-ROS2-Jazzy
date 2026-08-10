#!/usr/bin/env python3
# Copyright 2026 Sathvik
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Basic HSV-threshold plant/vegetation detector.

Subscribes to the downward-facing camera on z_axis_link
(/farmbot/camera/image_raw, bridged from Gazebo Sim's native camera
sensor via ros_gz_bridge), segments green vegetation via an HSV colour
threshold, and
publishes:
  /farmbot/plant_detector/coverage  (std_msgs/Float32, 0-100% green)
  /farmbot/plant_detector/debug_image (sensor_msgs/Image, annotated)

This is a deliberately simple classical-CV baseline -- a starting
point for real plant/weed detection, not a trained model. It exists to
give the camera sensor something concrete to demonstrate end-to-end:
image in, an agronomically meaningful signal out.
"""

import cv2

from cv_bridge import CvBridge

import numpy as np

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image

from std_msgs.msg import Float32

# Loose HSV range for healthy green vegetation under typical lighting.
_GREEN_LOWER = np.array([35, 40, 40])
_GREEN_UPPER = np.array([85, 255, 255])


class PlantDetector(Node):
    """Segment green vegetation in the gantry's downward camera feed."""

    def __init__(self) -> None:
        """Set up the image subscriber and coverage/debug publishers."""
        super().__init__('plant_detector')
        self._bridge = CvBridge()

        self._coverage_pub = self.create_publisher(
            Float32, '/farmbot/plant_detector/coverage', 10)
        self._debug_pub = self.create_publisher(
            Image, '/farmbot/plant_detector/debug_image', 10)

        self.create_subscription(
            Image, '/farmbot/camera/image_raw', self._image_cb, 10)

        self.get_logger().info(
            'Plant detector ready, listening on /farmbot/camera/image_raw')

    def _image_cb(self, msg: Image) -> None:
        frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, _GREEN_LOWER, _GREEN_UPPER)

        coverage = 100.0 * cv2.countNonZero(mask) / mask.size
        self._coverage_pub.publish(Float32(data=float(coverage)))

        debug = frame.copy()
        debug[mask > 0] = (0, 255, 0)
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            if cv2.contourArea(contour) < 50:
                continue
            x, y, w, h = cv2.boundingRect(contour)
            cv2.rectangle(debug, (x, y), (x + w, y + h), (0, 0, 255), 2)

        debug_msg = self._bridge.cv2_to_imgmsg(debug, encoding='bgr8')
        debug_msg.header = msg.header
        self._debug_pub.publish(debug_msg)


def main(args=None) -> None:
    """Entry point: spin the plant detector node."""
    rclpy.init(args=args)
    node = PlantDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
