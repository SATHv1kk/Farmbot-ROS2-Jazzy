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
#
# One-command reproducible build for the FarmBot Genesis ROS 2 workspace.
# Fixes the two environment issues most likely to bite a fresh clone:
#   - the workspace path itself must not contain spaces (resource_retriever
#     hands mesh file:// URIs straight to libcurl, which rejects unencoded
#     spaces) -- WORKDIR here is guaranteed space-free regardless of where
#     the repo was cloned/mounted from on the host.
#   - every package this project's launch files depend on is installed
#     up front, rather than discovered one missing apt package at a time.
#
# Jazzy (not Humble) because this targets Ubuntu 24.04 -- Jazzy is the LTS
# ROS 2 distro built against Noble's Python 3.12, same as Humble/Jammy's
# Python 3.10 pairing. Jazzy also dropped Gazebo Classic in favor of
# Gazebo Sim ("Harmonic"): ros-jazzy-gazebo-* packages don't exist, so the
# simulation stack below is ros_gz_sim/ros_gz_bridge/gz_ros2_control
# instead of gazebo_ros/gazebo_ros2_control/gazebo_plugins.
FROM osrf/ros:jazzy-desktop-full

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-urdf \
    ros-jazzy-xacro \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-rviz2 \
    ros-jazzy-tf2-ros \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-ros-gz-sim \
    ros-jazzy-ros-gz-bridge \
    ros-jazzy-gz-ros2-control \
    ros-jazzy-moveit \
    ros-jazzy-cv-bridge \
    ros-jazzy-ament-cmake \
    ros-jazzy-ament-cmake-pytest \
    ros-jazzy-ament-lint-common \
    python3-opencv \
    python3-matplotlib \
    python3-pytest \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /root/farmbot_ws
COPY src ./src

RUN source /opt/ros/jazzy/setup.bash \
    && colcon build --symlink-install

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "farmbot_description", "display.launch.py"]
