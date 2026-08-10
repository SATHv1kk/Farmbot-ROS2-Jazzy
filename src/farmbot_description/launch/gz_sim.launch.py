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
Launch Gazebo Sim (Harmonic) physics simulation + entity spawn + RViz2.

Renamed from gazebo.launch.py during the Gazebo Classic -> Gazebo Sim
migration (Ubuntu 22.04/ROS 2 Humble -> Ubuntu 24.04/ROS 2 Jazzy): the old
name described a specific simulator this file no longer launches.
"""
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import EqualsSubstitution, LaunchConfiguration

from launch_ros.actions import Node


def _anchor_base_link_to_world(urdf_text: str) -> str:
    """
    Add a <link name="world"/> and a fixed joint from it to base_link.

    Without this, base_link (the URDF root) has no parent joint at all,
    and Gazebo/SDF gives an unanchored root link a free 6-DOF body
    relative to the world -- gravity then applies to it like any other
    dynamic body. Confirmed directly: `gz model -m farmbot_genesis -p`,
    queried twice a few seconds apart during a live session, showed the
    whole model's world-frame pose actively drifting and tumbling
    (translation *and* rotation both changing), and every position
    command sent to x/y/z_axis_position_controller was completely
    unresponsive -- 0.0 measured joint movement over 35+ seconds of
    continuous commanding -- because the physics engine was spending its
    effort on an unconstrained falling/tumbling rigid body, not on
    driving the prismatic joints riding along with it. This is standard
    URDF-to-Gazebo boilerplate for a stationary-base robot (the MoveIt
    SRDF's own "virtual joint" already documents that base_link is bolted
    down and does not drive around -- that only matters for planning,
    though, and was never wired into what actually gets spawned into
    Gazebo). RViz's own display.launch.py needs no equivalent change: its
    world->base_link static_transform_publisher is a TF-only convention
    for visualisation, unrelated to Gazebo's physics/spawn step.
    """
    root = ET.fromstring(urdf_text)
    world_link = ET.SubElement(root, 'link', name='world')
    world_link.tail = '\n  '
    joint = ET.SubElement(
        root, 'joint', name='world_to_base_link', type='fixed')
    joint.tail = '\n  '
    ET.SubElement(joint, 'parent', link='world')
    ET.SubElement(joint, 'child', link='base_link')
    return ET.tostring(root, encoding='unicode')


def _simplify_visuals_to_collision_boxes(urdf_text: str) -> str:
    """
    Replace every link's detailed per-part <visual> meshes with one box.

    Except supporting_infrastructure: its collision box overlaps the
    moving axes (gantry wheels on tracks) and causes Gazebo to apply
    huge separation forces, producing jerky bumping. Remove its
    collision — it's bolted to the world anyway, no contact needed.

    Each part also has its own <link>, fixed-jointed to its axis link
    (so RViz applies that part's own material instead of just the
    first part added to the link -- see generate_urdf.py). Gazebo
    doesn't need per-part detail, only the one collapsed box already
    built above, so those part links (now visual-less) and the fixed
    joints connecting them are removed outright rather than merely
    emptied: gz_ros2_control re-passes the whole robot_description as a
    command-line-style parameter, whose string-length limit is exactly
    why the box collapse above exists in the first place -- leaving
    ~1100 empty <link>/<joint> pairs in place would defeat it.
    """
    # The only links generate_urdf.py creates for kinematics/frames rather
    # than as a fixed-jointed single-part visual (base_link/tool_link have
    # no collision either; camera_link's <gazebo><sensor> block needs its
    # link to exist even though it has no <collision> of its own).
    REAL_LINKS = {
        'base_link', 'supporting_infrastructure', 'x_axis_link',
        'y_axis_link', 'z_axis_link', 'tool_link', 'camera_link',
    }

    root = ET.fromstring(urdf_text)
    for link in root.findall('link'):
        link_name = link.get('name', '')
        for visual in link.findall('visual'):
            link.remove(visual)
        if link_name in ('supporting_infrastructure', 'x_axis_link'):
            for col in link.findall('collision'):
                link.remove(col)
            continue
        collision = link.find('collision')
        if collision is None:
            continue
        box = collision.find('geometry/box')
        if box is None:
            continue
        origin = collision.find('origin')
        visual = ET.SubElement(link, 'visual')
        if origin is not None:
            ET.SubElement(visual, 'origin', origin.attrib)
        geometry = ET.SubElement(visual, 'geometry')
        ET.SubElement(geometry, 'box', box.attrib)

    for link in root.findall('link'):
        if link.get('name', '') not in REAL_LINKS:
            root.remove(link)
    for joint in root.findall('joint'):
        if joint.find('child').get('link') not in REAL_LINKS:
            root.remove(joint)

    return ET.tostring(root, encoding='unicode')


def generate_launch_description():
    """Build the Gazebo Sim simulation launch description."""
    pkg_share = get_package_share_directory('farmbot_description')
    urdf_file = os.path.join(pkg_share, 'farmbot_genesis.urdf')
    world_file = os.path.join(pkg_share, 'worlds', 'farmbot_empty.world')

    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read()

    # gz_ros2_control's plugin does not resolve package:// or
    # $(find ...) itself -- it needs a literal filesystem path in the
    # spawned model's <parameters> tag.
    robot_desc = robot_desc.replace(
        '$(find farmbot_description)', pkg_share)

    # The URDF's <ros2_control><hardware><plugin> is a placeholder so the
    # same URDF can back either this file's real Gazebo-physics actuation
    # or moveit_planning_execution.launch.py's lightweight mock hardware.
    robot_desc = robot_desc.replace(
        '$(ros2_control_hardware_plugin)', 'gz_ros2_control/GazeboSimSystem')

    # Full CAD-detail visuals (hundreds of meshes per link) are too much
    # for Gazebo's own renderer on modest/integrated graphics -- crashes
    # or hangs under the load. Simplifying to one box per link (same
    # box already used for <collision>, see scripts/simplify_collisions.py)
    # keeps Gazebo's render light and stable. RViz's own dedicated
    # display.launch.py is untouched and always shows full mesh detail.
    robot_desc = _simplify_visuals_to_collision_boxes(robot_desc)
    robot_desc = _anchor_base_link_to_world(robot_desc)

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    world_arg = DeclareLaunchArgument(
        'world',
        default_value=world_file,
        description='Path to the Gazebo world file'
    )

    # Gazebo runs SERVER-ONLY by default (`-s`): no Gazebo window appears.
    # The physics, sensors and ros2_control all run exactly the same either
    # way -- only the renderer differs. Headless is the default because
    # Gazebo Sim's own renderer is the least reliable part of the stack on
    # integrated graphics under Wayland, and a crashed GUI takes the server
    # (and therefore the whole simulation) down with it.
    #
    # To watch the robot move, attach RViz instead -- it renders the full
    # CAD meshes and is the better view anyway:
    #     ros2 launch farmbot_description display.launch.py \
    #         viewer_only:=true use_sim_time:=true
    #
    # Or opt into Gazebo's own window with `gui:=true`.
    gui = LaunchConfiguration('gui')
    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='false',
        choices=['true', 'false'],
        description=(
            'false (default): headless server, no Gazebo window -- view in '
            'RViz via display.launch.py viewer_only:=true. true: also open '
            "Gazebo's own renderer (may be unstable on integrated GPUs)."
        ),
    )

    # Launch Gazebo Sim directly instead of including ros_gz_sim's own
    # gz_sim.launch.py (which builds an env dict that drops GZ_IP and can
    # produce an empty GZ_SIM_RESOURCE_PATH that breaks resource loading).
    gazebo_plugin_path = '/opt/ros/jazzy/opt/gz_sim_vendor/lib'
    gazebo_resource_path = ':'.join(filter(None, [
        os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
        os.environ.get('IGN_GAZEBO_RESOURCE_PATH', ''),
    ]))
    gazebo_env = {
        # /opt/ros/jazzy/lib is needed alongside the gz_sim_vendor path:
        # libgz_ros2_control-system.so (the plugin the URDF's <gazebo>
        # block loads) ships with ROS, not with Gazebo's own vendor tree.
        'GZ_SIM_SYSTEM_PLUGIN_PATH': ':'.join([
            gazebo_plugin_path,
            '/opt/ros/jazzy/lib',
            os.environ.get('LD_LIBRARY_PATH', ''),
        ]),
        'GZ_SIM_RESOURCE_PATH': gazebo_resource_path,
        'GZ_IP': '127.0.0.1',
        'GDK_BACKEND': 'x11',
        'QT_QPA_PLATFORM': 'xcb',
    }
    gazebo_base_cmd = ['gz', 'sim', LaunchConfiguration('world'), '-r',
                       '--force-version', '8']

    # Two processes rather than one with a conditional flag: `-s` has to be
    # present or absent in argv, and a LaunchConfiguration cannot conditionally
    # remove an element from a cmd list.
    gazebo_headless = ExecuteProcess(
        cmd=gazebo_base_cmd + ['-s'],
        name='gazebo',
        output='screen',
        condition=UnlessCondition(gui),
        additional_env=gazebo_env,
        shell=False,
    )
    gazebo_with_gui = ExecuteProcess(
        cmd=gazebo_base_cmd,
        name='gazebo',
        output='screen',
        condition=IfCondition(gui),
        additional_env=gazebo_env,
        shell=False,
    )

    # Bridges Gazebo's simulation clock to the ROS /clock topic. Without
    # it, nothing publishes /clock, so every node here running with
    # use_sim_time:=true (robot_state_publisher, joint_state_publisher,
    # rviz2) stalls waiting for a time source and /tf never gets
    # published -- the robot spawns but never animates. Also bridges the
    # URDF camera sensor's gz-transport topics (see the <topic>/
    # <camera_info_topic> tags added to farmbot_genesis.urdf) onto the
    # ROS topics plant_detector.py subscribes to.
    gz_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/farmbot/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/farmbot/camera/camera_info@sensor_msgs/msg/CameraInfo'
            '[gz.msgs.CameraInfo',
        ],
        output='screen',
        additional_env={
            'GZ_IP': '127.0.0.1',
        },
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': use_sim_time,
        }]
    )

    # Real /joint_states now comes from ros2_control's joint_state_broadcaster
    # (started below, after spawn_node), reading Gazebo's actual simulated
    # joint positions -- not a synthetic publisher. teleop_keyboard.py's
    # per-axis position topics reach the physics simulation via
    # teleop_position_bridge.py, which relays them to the position
    # controllers loaded alongside the broadcaster.
    teleop_bridge_node = Node(
        package='farmbot_description',
        executable='teleop_position_bridge.py',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
        }]
    )

    spawn_node = Node(
        package='ros_gz_sim',
        executable='create',
        parameters=[{
            'name': 'farmbot_genesis',
            'topic': '/robot_description',
            'x': 0.0,
            'y': 0.0,
            'z': 0.0,
            'R': 0.0,
            'P': 0.0,
            'Y': 0.0,
        }],
        output='screen'
    )

    # Segments the downward camera feed (from the sensor plugin on
    # camera_link, spawned as part of the URDF) for green vegetation.
    plant_detector_node = Node(
        package='farmbot_description',
        executable='plant_detector.py',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # farmbot.rviz uses "world" as the Fixed Frame; the URDF's own root is
    # base_link, so without this RViz reports "Fixed Frame [world] does
    # not exist" and nothing renders.
    static_transform_publisher_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--x', '0', '--y', '0', '--z', '0',
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'world', '--child-frame-id', 'base_link'],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # Which controllers get spawned depends on how the gantry is going to
    # be driven. They are mutually exclusive, not merely a preference:
    # gantry_controller and the three per-axis position controllers all
    # claim the *position command interface* of the same three joints, and
    # ros2_control's resource manager permits exactly one active claim per
    # interface -- spawning both sets leaves the second set stuck in
    # 'inactive' with a resource-conflict error.
    #
    #   teleop     (default) -- three JointGroupPositionControllers, driven
    #                           by teleop_keyboard.py via
    #                           teleop_position_bridge.py.
    #   trajectory           -- gantry_controller, the
    #                           JointTrajectoryController exposing the
    #                           FollowJointTrajectory action that MoveIt's
    #                           config/controllers.yaml expects. Use this
    #                           to plan and execute against live physics:
    #                             ros2 launch farmbot_description \
    #                                 gz_sim.launch.py control_mode:=trajectory
    #                             ros2 launch farmbot_genesis_moveit_config \
    #                                 moveit_planning_execution.launch.py \
    #                                 attach_to_sim:=true
    control_mode = LaunchConfiguration('control_mode')
    control_mode_arg = DeclareLaunchArgument(
        'control_mode',
        default_value='teleop',
        choices=['teleop', 'trajectory'],
        description=(
            'teleop: three per-axis position controllers for keyboard '
            'jogging. trajectory: gantry_controller, for MoveIt '
            'plan-and-execute against the physics simulation.'
        ),
    )

    def _spawner(name, mode=None):
        # The controller_manager these talk to is created by the
        # gz_ros2_control plugin only once the entity is actually spawned,
        # so these are deferred rather than started up front.
        return TimerAction(
            period=5.0,
            actions=[
                Node(
                    package='controller_manager',
                    executable='spawner',
                    arguments=[name],
                    output='screen',
                    condition=(
                        None if mode is None
                        else IfCondition(
                            EqualsSubstitution(control_mode, mode))
                    ),
                )
            ],
        )

    controller_spawners_with_delay = [
        _spawner('joint_state_broadcaster'),
        _spawner('x_axis_position_controller', 'teleop'),
        _spawner('y_axis_position_controller', 'teleop'),
        _spawner('z_axis_position_controller', 'teleop'),
        _spawner('gantry_controller', 'trajectory'),
    ]

    return LaunchDescription([
        world_arg,
        control_mode_arg,
        gui_arg,
        gazebo_headless,
        gazebo_with_gui,
        gz_bridge_node,
        static_transform_publisher_node,
        robot_state_publisher_node,
        teleop_bridge_node,
        plant_detector_node,
        spawn_node,
        *controller_spawners_with_delay,
    ])
