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
Unit tests for gz_sim.launch.py's world-to-base_link anchoring.

base_link (the URDF root) has no parent joint of its own -- without an
explicit anchor, Gazebo/SDF gives an unanchored root link a free 6-DOF
body relative to the world, and gravity applies to it like any other
dynamic body. Confirmed directly against a live session: `gz model -m
farmbot_genesis -p`, queried twice a few seconds apart, showed the whole
model's world-frame pose actively drifting and tumbling (translation and
rotation both changing), and every position command sent to the
x/y/z_axis_position_controllers was completely unresponsive -- 0.0
measured joint movement over 35+ seconds of continuous commanding --
because the physics engine was spending its effort on an unconstrained
falling/tumbling rigid body, not on driving the prismatic joints riding
along with it. These pin _anchor_base_link_to_world()'s XML output so a
future regression can't silently drop the anchor again.
"""
import importlib.util
import os
import xml.etree.ElementTree as ET

SCRIPT_PATH = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    'launch', 'gz_sim.launch.py')


def _load_gz_sim_launch():
    spec = importlib.util.spec_from_file_location(
        'gz_sim_launch', SCRIPT_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


gz_sim_launch = _load_gz_sim_launch()
_anchor_base_link_to_world = gz_sim_launch._anchor_base_link_to_world

MINIMAL_URDF = (
    '<robot name="farmbot_genesis">'
    '<link name="base_link" />'
    '<link name="x_axis_link" />'
    '<joint name="x_axis_joint" type="prismatic">'
    '<parent link="base_link" /><child link="x_axis_link" />'
    '<axis xyz="0 1 0" />'
    '</joint>'
    '</robot>'
)


def test_adds_world_link_and_fixed_joint():
    """A world link and a fixed world->base_link joint must be added."""
    result = _anchor_base_link_to_world(MINIMAL_URDF)
    root = ET.fromstring(result)

    world_links = [
        link for link in root.findall('link')
        if link.get('name') == 'world'
    ]
    assert len(world_links) == 1

    anchor_joints = [
        joint for joint in root.findall('joint')
        if joint.find('child') is not None
        and joint.find('child').get('link') == 'base_link'
    ]
    assert len(anchor_joints) == 1
    anchor = anchor_joints[0]
    assert anchor.get('type') == 'fixed'
    assert anchor.find('parent').get('link') == 'world'


def test_existing_links_and_joints_are_preserved():
    """The anchor must be additive, not replace any existing content."""
    result = _anchor_base_link_to_world(MINIMAL_URDF)
    root = ET.fromstring(result)

    link_names = {link.get('name') for link in root.findall('link')}
    assert link_names == {'world', 'base_link', 'x_axis_link'}

    joint_names = {joint.get('name') for joint in root.findall('joint')}
    assert joint_names == {'world_to_base_link', 'x_axis_joint'}

    # The original kinematic joint's own content (axis, parent/child)
    # must be untouched by adding the unrelated world anchor.
    x_axis_joint = next(
        j for j in root.findall('joint') if j.get('name') == 'x_axis_joint')
    assert x_axis_joint.find('axis').get('xyz') == '0 1 0'
    assert x_axis_joint.find('parent').get('link') == 'base_link'
    assert x_axis_joint.find('child').get('link') == 'x_axis_link'


def test_output_is_valid_parseable_xml():
    """The function's own string output must itself be valid XML."""
    result = _anchor_base_link_to_world(MINIMAL_URDF)
    # Raises if malformed; the assert below just confirms a robot root.
    root = ET.fromstring(result)
    assert root.tag == 'robot'
