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
Full move_group + RViz planning launch graph for the MoveIt demo.

Two modes:

  attach_to_sim:=false (default)
      Self-contained. Brings up its own ros2_control_node backed by
      mock_components/GenericSystem, robot_state_publisher, and
      world->base_link transform, so move_group can plan *and execute*
      with no simulator running at all.

  attach_to_sim:=true
      Attaches to an already-running physics simulation, started as
      `gz_sim.launch.py control_mode:=trajectory`. Only move_group and
      RViz start here; the controller manager, /joint_states, /tf and the
      world transform all come from Gazebo, and execution goes through
      gz_ros2_control to the physics engine rather than to mock hardware.
      Starting this file's own copies of those alongside Gazebo would
      mean two controller managers claiming the same joints and two
      robot_state_publishers on one /tf tree.
"""
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

import yaml


def load_yaml(path):
    """Return the parsed contents of a YAML file."""
    with open(path, 'r') as f:
        return yaml.safe_load(f)


def generate_launch_description():
    """Build the MoveIt planning-and-execution launch description."""
    description_pkg = get_package_share_directory('farmbot_description')
    moveit_config_pkg = get_package_share_directory(
        'farmbot_genesis_moveit_config')
    config_dir = os.path.join(moveit_config_pkg, 'config')
    ros2_control_yaml = os.path.join(
        description_pkg, 'config', 'ros2_control.yaml')

    urdf_path = os.path.join(description_pkg, 'farmbot_genesis.urdf')
    srdf_path = os.path.join(config_dir, 'farmbot_genesis.srdf')

    with open(urdf_path, 'r') as f:
        robot_description = f.read()
    with open(srdf_path, 'r') as f:
        robot_description_semantic = f.read()

    attach_to_sim = LaunchConfiguration('attach_to_sim')
    attach_to_sim_arg = DeclareLaunchArgument(
        'attach_to_sim',
        default_value='false',
        description=(
            'true: attach to a running `gz_sim.launch.py '
            'control_mode:=trajectory` and execute against live physics. '
            'false (default): self-contained mock-hardware execution.'
        ),
    )
    # Everything Gazebo already provides is gated off when attaching.
    standalone = UnlessCondition(attach_to_sim)

    # In standalone mode the hardware backing ros2_control is
    # mock_components/GenericSystem: it mirrors commanded position back
    # as state instantly, with no physics. That's enough to let MoveIt
    # actually execute (not just plan) a trajectory through the real
    # gantry_controller/FollowJointTrajectory action referenced in
    # controllers.yaml below. When attaching, this substitution only
    # affects the copy of the URDF move_group parses for kinematics and
    # collision -- move_group ignores <ros2_control> entirely, and the
    # interfaces actually driven belong to Gazebo's own controller
    # manager, created by gz_ros2_control with GazeboSimSystem.
    robot_description = robot_description.replace(
        '$(ros2_control_hardware_plugin)', 'mock_components/GenericSystem')

    robot_description_param = {
        'robot_description': robot_description,
        'robot_description_semantic': robot_description_semantic,
    }

    # MoveIt expects each config file under a specific parameter namespace.
    kinematics_params = {
        'robot_description_kinematics':
            load_yaml(os.path.join(config_dir, 'kinematics.yaml')),
    }
    joint_limits_params = {
        'robot_description_planning':
            load_yaml(os.path.join(config_dir, 'joint_limits.yaml')),
    }

    # Each pipeline's plugin and adapter chains live in its own YAML (the
    # layout moveit_configs_utils generates), so nothing is rewritten here.
    ompl_pipeline = load_yaml(
        os.path.join(config_dir, 'ompl_planning.yaml'))

    pilz_yaml = load_yaml(
        os.path.join(config_dir, 'pilz_industrial_motion_planner.yaml'))
    pilz_pipeline = pilz_yaml['pilz_industrial_motion_planner']

    planning_params = {
        'planning_pipelines': ['ompl', 'pilz_industrial_motion_planner'],
        'default_planning_pipeline': 'ompl',
        'ompl': ompl_pipeline,
        'pilz_industrial_motion_planner': pilz_pipeline,
    }

    controller_manager = (
        'moveit_simple_controller_manager/MoveItSimpleControllerManager')
    trajectory_execution = {
        'allowed_execution_duration_scaling': 1.2,
        'allowed_goal_duration_margin': 0.5,
        'allowed_start_tolerance': 0.01,
    }
    controllers_params = {
        'moveit_controller_manager': controller_manager,
        'moveit_simple_controller_manager':
            load_yaml(os.path.join(config_dir, 'controllers.yaml')),
        'trajectory_execution': trajectory_execution,
    }

    scene_monitor_params = {
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
        'publish_robot_description': True,
        'publish_robot_description_semantic': True,
    }

    # The SRDF virtual joint attaches base_link to the "world" frame,
    # so something has to publish that transform.
    static_transform_publisher_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        condition=standalone,
        arguments=['--x', '0', '--y', '0', '--z', '0',
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'world', '--child-frame-id', 'base_link'],
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        condition=standalone,
        parameters=[{'robot_description': robot_description}],
    )

    # Real /joint_states now comes from ros2_control's joint_state_broadcaster
    # below, reflecting whatever gantry_controller actually executed --
    # not a synthetic slider publisher, so RViz shows the true result of
    # MoveIt's plan-and-execute cycle.
    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        output='screen',
        condition=standalone,
        parameters=[
            robot_description_param,
            ros2_control_yaml,
        ],
    )

    # When attaching, gz_sim.launch.py control_mode:=trajectory has already
    # spawned both of these against Gazebo's controller manager.
    controller_spawners = [
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[name],
            output='screen',
            condition=standalone,
        )
        for name in ('joint_state_broadcaster', 'gantry_controller')
    ]

    # Attached to Gazebo, every timestamp move_group and RViz reason about
    # (/joint_states stamps, TF, trajectory time_from_start) is on the
    # simulation clock, so both have to follow it. Standalone mock hardware
    # runs on the wall clock, where this must stay false.
    sim_time_param = {'use_sim_time': attach_to_sim}

    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            robot_description_param,
            kinematics_params,
            joint_limits_params,
            planning_params,
            controllers_params,
            scene_monitor_params,
            sim_time_param,
        ],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[
            robot_description_param,
            kinematics_params,
            joint_limits_params,
            sim_time_param,
        ],
    )

    return LaunchDescription([
        attach_to_sim_arg,
        static_transform_publisher_node,
        robot_state_publisher_node,
        ros2_control_node,
        *controller_spawners,
        move_group_node,
        rviz_node,
    ])
