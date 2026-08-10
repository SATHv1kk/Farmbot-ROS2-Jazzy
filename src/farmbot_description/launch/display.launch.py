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
Launch RViz2 + robot_state_publisher + joint source + logger.

By default the joint source is the interactive joint_state_publisher_gui
slider panel. Pass `use_gui:=false` to launch the package's own
joint_state_publisher_node.py instead, which listens on the per-axis
position topics published by teleop_keyboard.py -- use that combination
when you want keyboard teleop to actually move the model.

Both of those are *standalone* modes: this file brings up its own
robot_state_publisher, world->base_link static transform, and joint
source, because nothing else is running.

To watch a live Gazebo session instead, pass `viewer_only:=true`
alongside `use_sim_time:=true`. gz_sim.launch.py already provides all
three of those, and starting a second copy of each is actively harmful:
two robot_state_publishers publishing the same /tf tree, two static
world->base_link transforms, and -- worst -- joint_state_publisher_node.py
publishing the *commanded* position onto /joint_states while
joint_state_broadcaster publishes the *physically simulated* one. RViz
then interleaves two disagreeing sources and logs a continuous stream of
"Detected jump back in time. Resetting RViz."
"""
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import (
    AndSubstitution, LaunchConfiguration, NotSubstitution)

from launch_ros.actions import Node


def generate_launch_description():
    """Build the RViz visualisation launch description."""
    pkg_share = get_package_share_directory('farmbot_description')
    urdf_file = os.path.join(pkg_share, 'farmbot_genesis.urdf')
    rviz_config = os.path.join(pkg_share, 'config', 'farmbot.rviz')

    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read()

    use_gui_arg = DeclareLaunchArgument(
        'use_gui',
        default_value='true',
        description=(
            'true: joint_state_publisher_gui sliders. '
            'false: joint_state_publisher_node.py, driven by '
            'teleop_keyboard.py.'
        ),
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Set to true when running alongside Gazebo /clock',
    )
    viewer_only_arg = DeclareLaunchArgument(
        'viewer_only',
        default_value='false',
        description=(
            'true: RViz + motion logger only, for attaching to an already-'
            'running gz_sim.launch.py (which supplies robot_state_publisher, '
            'the world->base_link transform, and /joint_states). Pair with '
            'use_sim_time:=true.'
        ),
    )
    use_gui = LaunchConfiguration('use_gui')
    use_sim_time = LaunchConfiguration('use_sim_time')
    viewer_only = LaunchConfiguration('viewer_only')

    # Everything Gazebo would otherwise already be providing is gated on
    # viewer_only being false, so the two launch files never double up.
    standalone = UnlessCondition(viewer_only)

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        condition=standalone,
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': use_sim_time,
        }]
    )

    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        condition=IfCondition(
            AndSubstitution(use_gui, NotSubstitution(viewer_only))),
        parameters=[{'use_sim_time': use_sim_time}],
    )

    joint_state_publisher_fallback_node = Node(
        package='farmbot_description',
        executable='joint_state_publisher_node.py',
        condition=IfCondition(
            AndSubstitution(
                NotSubstitution(use_gui), NotSubstitution(viewer_only))),
        parameters=[{'use_sim_time': use_sim_time}],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # This node creates the "world" frame
    static_transform_publisher_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        condition=standalone,
        arguments=['--x', '0', '--y', '0', '--z', '0',
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'world', '--child-frame-id', 'base_link'],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # Motion logger (records joint states + TF to ~/farmbot_logs/)
    motion_logger_node = Node(
        package='farmbot_description',
        executable='motion_logger.py',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        use_gui_arg,
        use_sim_time_arg,
        viewer_only_arg,
        static_transform_publisher_node,
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        joint_state_publisher_fallback_node,
        rviz_node,
        motion_logger_node,
    ])
