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
Bridge from teleop_keyboard.py's per-axis topics to ros2_control.

teleop_keyboard.py and the RViz-only fallback publisher both speak
plain Float64 on:
  /x_axis_joint/position
  /y_axis_joint/position
  /z_axis_joint/position

The x/y/z_axis_position_controller controllers loaded by gz_sim.launch.py
are position_controllers/JointGroupPositionController instances, each
commanding exactly one joint, and each expects a
std_msgs/Float64MultiArray on its own `<controller_name>/commands` topic.
This node re-publishes one as the other so teleop can drive the real,
physics-simulated joints in Gazebo without any changes to teleop_keyboard.py.
"""

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64, Float64MultiArray


_AXES = ('x', 'y', 'z')


class TeleopPositionBridge(Node):
    """Relay per-axis Float64 position commands to ros2_control commands."""

    def __init__(self) -> None:
        """Set up one subscriber and one publisher per gantry axis."""
        super().__init__('teleop_position_bridge')

        self._pubs = {}
        for axis in _AXES:
            self._pubs[axis] = self.create_publisher(
                Float64MultiArray,
                f'/{axis}_axis_position_controller/commands', 10)
            self.create_subscription(
                Float64, f'/{axis}_axis_joint/position',
                self._make_callback(axis), 10)

        self.get_logger().info(
            'Teleop position bridge ready: forwarding x/y/z_axis_joint '
            'position commands to the ros2_control position controllers.'
        )

    def _make_callback(self, axis: str):
        def _cb(msg: Float64) -> None:
            out = Float64MultiArray()
            out.data = [msg.data]
            self._pubs[axis].publish(out)
        return _cb


def main(args=None) -> None:
    """Entry point: spin the teleop position bridge node."""
    rclpy.init(args=args)
    node = TeleopPositionBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
